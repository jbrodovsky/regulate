//! Pitch-rate control across the airspeed range, with a gain schedule and a structural notch.
//!
//! An aircraft accelerates from 40 to 100 m/s while its pitch rate follows a square wave. Three
//! controllers fly it ([`FlexiblePitchAxis`]): gains fixed at the slow end, scheduled gains, and
//! scheduled gains with a notch on the fuselage's bending mode.
//!
//! Run it with `cargo run -p regulate-examples --example aircraft_schedule`.

use std::error::Error;

use regulate::compensator::Notch;
use regulate::loops::Schedule;
use regulate::pid::{Gains, Pid};
use regulate::plants::Plant;
use regulate::{ControlError, Controller, OutputLimits};
use regulate_examples::aircraft::{Aerodynamics, FlexiblePitchAxis};
use regulate_examples::figure::{Color, Corner, Figure};
use regulate_examples::harness::{Options, check};
use regulate_examples::hold;

/// The control period $\Delta t$, in seconds.
const TIME_STEP: f64 = 5e-3;
/// Control periods simulated: 20 s.
const STEPS: u32 = 4_000;
/// The airspeeds at the start and the end, in m/s.
const AIRSPEEDS: (f64, f64) = (40.0, 100.0);
/// The pitch rate commanded, in rad/s; its sign alternates every 2 s.
const PITCH_RATE: f64 = 0.1;
/// The crossover frequency of the pitch-rate loop, in rad/s.
const CROSSOVER: f64 = 6.0;

// --8<-- [start:design]
/// PI gains for one airspeed.
///
/// Above the short period the elevator drives the pitch rate as an integrator,
/// $\dot{q} \approx v^2 M_\delta \delta$, so $k_p = \omega_c / (v^2 M_\delta)$ puts the crossover at
/// $\omega_c$, and $k_i = k_p \omega_c / 1.5$ puts the integral action below it.
fn design(airspeed: f64) -> Result<Gains<f64>, ControlError> {
    let proportional = CROSSOVER / Aerodynamics::AIRFRAME.elevator_effectiveness(airspeed);
    Gains::parallel(proportional, proportional * CROSSOVER / 1.5, 0.0)
}
// --8<-- [end:design]

/// The pitch-rate command, a square wave.
fn setpoint(time: f64) -> f64 {
    if (time / 4.0).fract() < 0.5 {
        PITCH_RATE
    } else {
        -PITCH_RATE
    }
}

/// The true pitch rate and the elevator command over a flight.
#[derive(Debug, Default)]
struct Flight {
    /// The true pitch rate $q$, in rad/s.
    pitch_rate: Vec<(f64, f64)>,
    /// The elevator command, in degrees.
    elevator: Vec<(f64, f64)>,
}

impl Flight {
    /// The root-mean-square error over the last 4 s, in rad/s.
    fn late_error(&self) -> f64 {
        let squares: Vec<f64> = self
            .pitch_rate
            .iter()
            .filter(|&&(time, _)| (16.0..20.0).contains(&time))
            .map(|&(time, rate)| (rate - setpoint(time)).powi(2))
            .collect();
        (squares.iter().sum::<f64>() / 800.0).sqrt()
    }
}

/// Flies the acceleration with the given gains, with or without the notch.
fn fly(
    gains_at: impl Fn(f64) -> Result<Gains<f64>, ControlError>,
    mut notch: Option<Notch<f64>>,
) -> Result<Flight, ControlError> {
    let (slow, fast) = AIRSPEEDS;
    let axis = FlexiblePitchAxis {
        acceleration: (fast - slow) / 20.0,
    };
    let mut controller = Pid::new(gains_at(slow)?, OutputLimits::symmetric(0.35)?);
    let mut state = [0.0, 0.0, 0.0, 0.0, 0.0, slow];
    let mut flight = Flight::default();
    for step in 0..=STEPS {
        let time = f64::from(step) * TIME_STEP;
        // --8<-- [start:loop]
        let [_, pitch_rate, _, _, _, airspeed] = state;
        let gyro = axis.output(&state);
        let measured = match &mut notch {
            Some(notch) => notch.update(gyro, TIME_STEP)?,
            None => gyro,
        };
        controller.set_gains(gains_at(airspeed)?);
        let elevator = controller.update(&setpoint(time), &measured, TIME_STEP)?;
        // --8<-- [end:loop]
        flight.pitch_rate.push((time, pitch_rate));
        flight.elevator.push((time, elevator.to_degrees()));
        state = hold(&axis, &state, &elevator, TIME_STEP, 4);
    }
    Ok(flight)
}

fn main() -> Result<(), Box<dyn Error>> {
    let options = Options::from_env()?;
    let (slow, _) = AIRSPEEDS;
    // --8<-- [start:schedule]
    let schedule = Schedule::new(
        [40.0, 55.0, 75.0, 100.0],
        [design(40.0)?, design(55.0)?, design(75.0)?, design(100.0)?],
    )?;
    let notch = Notch::new(FlexiblePitchAxis::BENDING_FREQUENCY, 0.5, 0.02)?;
    let complete = fly(|airspeed| schedule.evaluate(airspeed), Some(notch))?;
    // --8<-- [end:schedule]
    let fixed_gains = fly(|_| design(slow), Some(notch))?;
    let without_notch = fly(|airspeed| schedule.evaluate(airspeed), None)?;

    println!("RMS pitch-rate error near 100 m/s, for a {PITCH_RATE} rad/s square wave");
    println!("schedule and notch:      {:.4} rad/s", complete.late_error());
    println!("notch, gains for 40 m/s: {:.4} rad/s", fixed_gains.late_error());
    println!("schedule, no notch:      {:.4} rad/s", without_notch.late_error());

    let degrees = |points: &[(f64, f64)]| {
        points
            .iter()
            .map(|&(time, rate)| (time, rate.to_degrees()))
            .collect::<Vec<_>>()
    };
    let command: Vec<_> = complete
        .pitch_rate
        .iter()
        .map(|&(time, _)| (time, setpoint(time).to_degrees()))
        .collect();
    for (name, other, label) in [
        ("aircraft_schedule", &fixed_gains, "gains for 40 m/s"),
        ("aircraft_notch", &without_notch, "no notch"),
    ] {
        options.save(
            name,
            &Figure::new("time (s)", "pitch rate (deg/s)")
                .line(label, Color::Orange, degrees(&other.pitch_rate))
                .line("command", Color::Black, command.iter().copied())
                .line("schedule and notch", Color::Blue, degrees(&complete.pitch_rate))
                .y_range(-14.0..18.0)
                .legend(Corner::UpperLeft)
                .panel("elevator (deg)")
                .line("", Color::Orange, other.elevator.iter().copied())
                .line("", Color::Blue, complete.elevator.iter().copied()),
        )?;
    }

    check(
        complete.late_error() < 0.5 * fixed_gains.late_error(),
        "the schedule should halve the error at high speed",
    )?;
    check(
        complete.late_error() < 0.7 * without_notch.late_error(),
        "the notch should keep the bending mode out of the loop",
    )
}
