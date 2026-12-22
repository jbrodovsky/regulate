//! INDI: measuring the dynamics instead of modelling them.
//!
//! An underwater vehicle turns against quadratic drag. Its model has the drag at half the real
//! value. Plain dynamic inversion cancels the modelled drag, so the part it missed stays and grows
//! with the square of the rate. INDI measures the angular acceleration, which has the real drag in
//! it already, and needs only the thrusters' effectiveness. The measurement is noisy, so it is
//! filtered, and the torque has to go through the same filter.
//!
//! Run it with `cargo run -p regulate-examples --example indi`.

use std::error::Error;

use nalgebra::{Matrix1, Vector1};
use rand::SeedableRng;
use rand::rngs::StdRng;
use rand_distr::{Distribution, Normal};
use regulate::compensator::LowPass;
use regulate::nonlinear::{Indi, IndiMeasurement};
use regulate::plants::Plant;
use regulate::{Controller, OutputLimits};
use regulate_examples::figure::{Color, Corner, Figure};
use regulate_examples::harness::{Options, Response, check, simulate};

/// The control period $\Delta t$, in seconds.
const TIME_STEP: f64 = 0.01;
/// Control periods simulated: 12 s.
const STEPS: u32 = 1_200;
/// The bandwidth of the outer rate loop $k$, in rad/s.
const BANDWIDTH: f64 = 2.0;
/// The cutoff of the acceleration filter $\omega_c$, in rad/s.
const CUTOFF: f64 = 20.0;
/// The standard deviation of the acceleration measurement, in rad/s².
const SENSOR_DEVIATION: f64 = 0.1;
/// The seed of the sensor noise.
const SEED: u64 = 42;

/// A vehicle yawing in water: $\dot{r} = -c r \lvert r \rvert + g u$.
#[derive(Debug, Clone, Copy)]
struct YawingVehicle {
    /// The drag coefficient $c$ over the inertia, in 1/rad.
    drag: f64,
    /// The angular acceleration per unit of thruster torque $g$, in 1/(kg·m²).
    effectiveness: f64,
}

impl Plant<f64> for YawingVehicle {
    type State = [f64; 1];
    type Input = f64;
    type Output = f64;

    fn derivative(&self, state: &[f64; 1], torque: &f64) -> [f64; 1] {
        let [rate] = *state;
        [-self.drag * rate * rate.abs() + self.effectiveness * torque]
    }

    fn output(&self, state: &[f64; 1]) -> f64 {
        let [rate] = *state;
        rate
    }
}

/// The real vehicle.
const VEHICLE: YawingVehicle = YawingVehicle {
    drag: 2.0,
    effectiveness: 0.5,
};
/// The controller's model, with half the drag.
const MODEL: YawingVehicle = YawingVehicle {
    drag: 1.0,
    effectiveness: 0.5,
};

/// The yaw rate setpoint, a staircase of 0.5 rad/s every 3 s.
fn staircase(time: f64) -> f64 {
    0.5 * (1.0 + (time / 3.0).floor()).min(4.0)
}

/// Flies INDI on a noisy acceleration, with the torque filtered the same way or not at all.
fn fly_indi(limits: OutputLimits<f64>, filter_torque: bool) -> Result<Response, Box<dyn Error>> {
    let noise = Normal::new(0.0, SENSOR_DEVIATION)?;
    let mut generator = StdRng::seed_from_u64(SEED);
    // --8<-- [start:indi]
    // INDI: only the effectiveness g comes from the model.
    let mut indi = Indi::new(Matrix1::new(MODEL.effectiveness), [limits])?;
    let mut acceleration_filter = LowPass::new(CUTOFF)?;
    let mut torque_filter = acceleration_filter; // the same filter, so both are equally late
    let mut torque = 0.0;
    let response = simulate(&VEHICLE, [0.0], TIME_STEP, STEPS, |time, state| {
        let [rate] = state;
        let desired_acceleration = BANDWIDTH * (staircase(time) - rate);
        // What a sensor would give: the real acceleration, with the last torque still applied.
        let [acceleration] = VEHICLE.derivative(&state, &torque);
        let measured = acceleration + noise.sample(&mut generator);
        let filtered_torque = torque_filter.update(torque, TIME_STEP)?;
        let measurement = IndiMeasurement {
            acceleration: Vector1::new(acceleration_filter.update(measured, TIME_STEP)?),
            actuator: Vector1::new(if filter_torque { filtered_torque } else { torque }),
        };
        torque = indi
            .update(&Vector1::new(desired_acceleration), &measurement, TIME_STEP)?
            .x;
        Ok(torque)
    })?;
    // --8<-- [end:indi]
    Ok(response)
}

fn main() -> Result<(), Box<dyn Error>> {
    let options = Options::from_env()?;
    let limits = OutputLimits::symmetric(20.0)?;

    // --8<-- [start:inversion]
    // Plain inversion, u = (ν - f(r)) / g, on the wrong model.
    let inversion = simulate(&VEHICLE, [0.0], TIME_STEP, STEPS, |time, state| {
        let [rate] = state;
        let desired_acceleration = BANDWIDTH * (staircase(time) - rate);
        let [modelled_drag] = MODEL.derivative(&state, &0.0);
        Ok(limits.clamp((desired_acceleration - modelled_drag) / MODEL.effectiveness))
    })?;
    // --8<-- [end:inversion]

    let incremental = fly_indi(limits, true)?;
    let mismatched = fly_indi(limits, false)?;

    // The mean rate over the last 0.2 s of a 3 s step, which averages out the noise.
    let settled = |response: &Response, end: f64| {
        let (sum, count) = response
            .output_points()
            .filter(|&(time, _)| time >= end - 0.2 && time < end)
            .fold((0.0, 0.0), |(sum, count), (_, rate)| (sum + rate, count + 1.0));
        sum / count
    };
    println!("{:>10} {:>18} {:>10}", "setpoint", "plain inversion", "INDI");
    for end in [3.0, 6.0, 9.0, 12.0] {
        println!(
            "{:>10.1} {:>18.3} {:>10.3}",
            staircase(end - 1.0),
            settled(&inversion, end),
            settled(&incremental, end)
        );
        check(
            (settled(&incremental, end) - staircase(end - 1.0)).abs() < 0.02,
            "INDI should settle on every setpoint",
        )?;
    }

    // The largest torque in the first step, which needs BANDWIDTH * 0.5 / g = 2 N·m at once.
    let first_peak = |response: &Response| {
        response
            .command_points()
            .take_while(|&(time, _)| time < 1.0)
            .fold(0.0, |peak: f64, (_, torque)| peak.max(torque))
    };
    println!(
        "first torque peak, both filtered:          {:.2} N·m",
        first_peak(&incremental)
    );
    println!(
        "first torque peak, only the acceleration: {:.2} N·m",
        first_peak(&mismatched)
    );

    let setpoint = inversion.output_points().map(|(time, _)| (time, staircase(time)));
    options.save(
        "indi",
        &Figure::new("time (s)", "yaw rate (rad/s)")
            .line("setpoint", Color::Black, setpoint)
            .line("plain inversion", Color::Orange, inversion.output_points())
            .line("INDI", Color::Blue, incremental.output_points())
            .legend(Corner::LowerRight)
            .panel("torque (N·m)")
            .line("", Color::Orange, inversion.command_points())
            .line("", Color::Blue, incremental.command_points()),
    )?;
    check(
        settled(&inversion, 12.0) < 1.7,
        "inversion should miss the last setpoint by more than 15%",
    )?;
    check(
        first_peak(&incremental) < 2.2,
        "with matched filters, the torque should not overshoot",
    )?;
    check(
        first_peak(&mismatched) > 1.3 * first_peak(&incremental),
        "filtering only the acceleration should make the torque overshoot",
    )
}
