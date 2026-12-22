//! INDI: measuring the dynamics instead of modelling them.
//!
//! An underwater vehicle turns against quadratic drag. Its model has the drag at half the real
//! value. Plain dynamic inversion cancels the modelled drag, so the part it missed stays and grows
//! with the square of the rate. INDI measures the angular acceleration, which has the real drag in
//! it already, and needs only the thrusters' effectiveness.
//!
//! Run it with `cargo run -p regulate-examples --example indi`.

use std::error::Error;

use nalgebra::{Matrix1, Vector1};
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

    // --8<-- [start:indi]
    // INDI: only the effectiveness g comes from the model.
    let mut indi = Indi::new(Matrix1::new(MODEL.effectiveness), [limits])?;
    let mut torque = 0.0;
    let incremental = simulate(&VEHICLE, [0.0], TIME_STEP, STEPS, |time, state| {
        let [rate] = state;
        let desired_acceleration = BANDWIDTH * (staircase(time) - rate);
        // What a gyro would give: the real acceleration, with the last torque still applied.
        let [acceleration] = VEHICLE.derivative(&state, &torque);
        let measurement = IndiMeasurement {
            acceleration: Vector1::new(acceleration),
            actuator: Vector1::new(torque),
        };
        torque = indi
            .update(&Vector1::new(desired_acceleration), &measurement, TIME_STEP)?
            .x;
        Ok(torque)
    })?;
    // --8<-- [end:indi]

    // The rate at the end of each 3 s step.
    let settled = |response: &Response, end: f64| {
        response
            .output_points()
            .take_while(|&(time, _)| time < end)
            .last()
            .map_or(f64::NAN, |(_, rate)| rate)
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
            (settled(&incremental, end) - staircase(end - 1.0)).abs() < 5e-3,
            "INDI should settle on every setpoint",
        )?;
    }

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
    )
}
