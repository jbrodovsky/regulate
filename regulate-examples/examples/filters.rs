//! Filters around a loop: a velocity from a noisy position sensor, and a setpoint that ramps.
//!
//! A 1 kg mass on a frictionless track moves 1 m under PD control, with only its position measured.
//!
//! 1. Differencing the position gives a velocity so noisy that the force is mostly noise.
//!    [`FilteredDerivative`] gives a usable one.
//! 2. A step in the setpoint asks for the largest force at once. [`RateLimiter`] turns it into a
//!    ramp, which needs a fraction of the force.
//!
//! Run it with `cargo run -p regulate-examples --example filters`.

use std::error::Error;

use rand::SeedableRng;
use rand::rngs::StdRng;
use rand_distr::{Distribution, Normal};
use regulate::compensator::FilteredDerivative;
use regulate::limits::RateLimiter;
use regulate::plants::DoubleIntegrator;
use regulate::{ControlError, OutputLimits};
use regulate_examples::figure::{Color, Corner, Figure};
use regulate_examples::harness::{Options, Response, check, simulate};

/// The control period $\Delta t$, in seconds.
const TIME_STEP: f64 = 2e-3;
/// Control periods simulated: 6 s.
const STEPS: u32 = 3_000;
/// The gains $k_p$ and $k_d$: critically damped at 2 rad/s.
const PROPORTIONAL: f64 = 4.0;
const DERIVATIVE: f64 = 4.0;
/// The derivative filter's cutoff $\omega_c$, in rad/s: far above the loop's 2 rad/s.
const CUTOFF: f64 = 50.0;
/// The fastest the setpoint may move, in m/s.
const SETPOINT_RATE: f64 = 0.5;
/// The standard deviation of the position sensor, in metres.
const SENSOR_DEVIATION: f64 = 1e-3;
/// The seed of the sensor noise.
const SEED: u64 = 42;

/// Flies the PD loop on the noisy position, given a setpoint and a way to get the velocity.
fn respond(
    mut setpoint: impl FnMut() -> Result<f64, ControlError>,
    mut velocity: impl FnMut(f64) -> Result<f64, ControlError>,
) -> Result<Response, Box<dyn Error>> {
    let force = OutputLimits::symmetric(20.0)?;
    let noise = Normal::new(0.0, SENSOR_DEVIATION)?;
    let mut generator = StdRng::seed_from_u64(SEED);
    Ok(simulate(
        &DoubleIntegrator,
        [0.0; 2],
        TIME_STEP,
        STEPS,
        |_, [position, _]| {
            let measured = position + noise.sample(&mut generator);
            let error = setpoint()? - measured;
            Ok(force.clamp(PROPORTIONAL * error - DERIVATIVE * velocity(measured)?))
        },
    )?)
}

/// The standard deviation of the force over the last 2 s, when the mass is at rest.
fn force_noise(response: &Response) -> f64 {
    let forces: Vec<f64> = response
        .command_points()
        .filter(|&(time, _)| time >= 4.0)
        .map(|(_, force)| force)
        .collect();
    let count = forces.iter().map(|_| 1.0).sum::<f64>();
    let mean = forces.iter().sum::<f64>() / count;
    (forces.iter().map(|force| (force - mean).powi(2)).sum::<f64>() / count).sqrt()
}

fn main() -> Result<(), Box<dyn Error>> {
    let options = Options::from_env()?;
    let duration = f64::from(STEPS) * TIME_STEP;
    let step = || Ok(1.0);

    let mut previous = 0.0;
    let difference = respond(step, |position| {
        let velocity = (position - previous) / TIME_STEP;
        previous = position;
        Ok(velocity)
    })?;

    // --8<-- [start:derivative]
    let mut derivative = FilteredDerivative::new(CUTOFF)?;
    let filtered = respond(step, |position| derivative.update(position, TIME_STEP))?;
    // --8<-- [end:derivative]

    // --8<-- [start:ramp]
    let mut ramp = RateLimiter::new(SETPOINT_RATE)?;
    let mut derivative = FilteredDerivative::new(CUTOFF)?;
    let ramped = respond(
        || ramp.update(1.0, TIME_STEP),
        |position| derivative.update(position, TIME_STEP),
    )?;
    // --8<-- [end:ramp]

    println!(
        "{:<34} {:>12} {:>14} {:>14}",
        "", "peak force", "force noise", "final error"
    );
    for (label, response) in [
        ("difference, step", &difference),
        ("filtered derivative, step", &filtered),
        ("filtered derivative, ramp", &ramped),
    ] {
        println!(
            "{label:<34} {:>10.2} N {:>12.3} N {:>12.4} m",
            response.peak_command(),
            force_noise(response),
            response.worst_error(5.0, |_| 1.0)
        );
    }

    options.save(
        "filters_derivative",
        &Figure::new("time (s)", "position (m)")
            .line("setpoint", Color::Black, [(0.0, 1.0), (duration, 1.0)])
            .line("difference", Color::Orange, difference.output_points())
            .line("filtered derivative", Color::Blue, filtered.output_points())
            .legend(Corner::LowerRight)
            .panel("force (N)")
            .line("", Color::Orange, difference.command_points())
            .line("", Color::Blue, filtered.command_points()),
    )?;
    let ramp_points = [(0.0, 0.0), (1.0 / SETPOINT_RATE, 1.0), (duration, 1.0)];
    options.save(
        "filters_ramp",
        &Figure::new("time (s)", "position (m)")
            .line("ramped setpoint", Color::Black, ramp_points)
            .line("step", Color::Orange, filtered.output_points())
            .line("ramp", Color::Blue, ramped.output_points())
            .legend(Corner::LowerRight)
            .panel("force (N)")
            .line("", Color::Orange, filtered.command_points())
            .line("", Color::Blue, ramped.command_points()),
    )?;

    check(
        force_noise(&difference) > 10.0 * force_noise(&filtered),
        "the filter should cut the force noise by more than ten",
    )?;
    check(
        ramped.peak_command() < 0.5 * filtered.peak_command(),
        "the ramp should need less than half the force",
    )?;
    check(
        ramped.worst_error(5.0, |_| 1.0) < 0.01,
        "the ramped loop should settle on the setpoint",
    )
}
