//! Pole placement: choosing how fast and how well damped a loop is, and what that costs.
//!
//! A 1 kg cart ([`DoubleIntegrator`]) moves 1 m. The poles are specified in continuous time by
//! their natural frequency and damping, mapped to discrete time and placed exactly. Doubling the
//! frequency halves the settling time and takes four times the force.
//!
//! Run it with `cargo run -p regulate-examples --example pole_placement`.

use std::error::Error;

use nalgebra::{Complex, Matrix1, Matrix2, Vector2};
use regulate::linear::{ContinuousStateSpace, DiscreteStateSpace, StateFeedback, ackermann_gain};
use regulate::plants::DoubleIntegrator;
use regulate::{ControlError, Controller, OutputLimits};
use regulate_examples::figure::{Color, Corner, Figure};
use regulate_examples::harness::{Options, Response, check, print_metrics, print_metrics_header, simulate};

/// The control period $\Delta t$, in seconds.
const TIME_STEP: f64 = 0.01;
/// Control periods simulated: 8 s.
const STEPS: u32 = 800;
/// The damping ratio $\zeta$ of every design.
const DAMPING: f64 = 0.7;

// --8<-- [start:poles]
/// The discrete pole pair of a second-order mode, $z = e^{s \Delta t}$ with
/// $s = -\zeta \omega_n \pm j \omega_n \sqrt{1 - \zeta^2}$.
fn pole_pair(natural_frequency: f64, damping: f64) -> [Complex<f64>; 2] {
    let decay = -damping * natural_frequency;
    let oscillation = natural_frequency * (1.0 - damping * damping).sqrt();
    let pole = Complex::new(decay * TIME_STEP, oscillation * TIME_STEP).exp();
    [pole, pole.conj()]
}
// --8<-- [end:poles]

/// The cart as a discrete model: position and velocity, driven by a force.
fn cart() -> Result<DiscreteStateSpace<f64, 2, 1, 1>, ControlError> {
    ContinuousStateSpace::new(
        Matrix2::new(0.0, 1.0, 0.0, 0.0),
        Vector2::new(0.0, 1.0),
        Vector2::new(1.0, 0.0).transpose(),
        Matrix1::new(0.0),
    )?
    .discretize(TIME_STEP)
}

/// Moves the cart 1 m with its closed-loop poles at the given frequency.
fn step_response(natural_frequency: f64) -> Result<Response, ControlError> {
    let plant = cart()?;
    // --8<-- [start:design]
    let gain = ackermann_gain(plant.a(), plant.b(), &pole_pair(natural_frequency, DAMPING))?;
    let mut controller = StateFeedback::new(gain, [OutputLimits::symmetric(50.0)?])?;
    let target = Vector2::new(1.0, 0.0); // 1 m along, at rest
    simulate(&DoubleIntegrator, [0.0; 2], TIME_STEP, STEPS, |_, state| {
        let command = controller.update(&target, &Vector2::from(state), TIME_STEP)?;
        Ok(command.x)
    })
    // --8<-- [end:design]
}

fn main() -> Result<(), Box<dyn Error>> {
    let options = Options::from_env()?;
    let slow = step_response(1.0)?;
    let medium = step_response(2.0)?;
    let fast = step_response(4.0)?;

    print_metrics_header();
    for (label, response) in [("1 rad/s", &slow), ("2 rad/s", &medium), ("4 rad/s", &fast)] {
        print_metrics(label, &response.metrics(1.0)?);
        println!("  peak force {:.2} N", response.peak_command());
    }

    options.save(
        "pole_placement",
        &Figure::new("time (s)", "position (m)")
            .line("setpoint", Color::Black, [(0.0, 1.0), (8.0, 1.0)])
            .line("1 rad/s", Color::Green, slow.output_points())
            .line("2 rad/s", Color::Blue, medium.output_points())
            .line("4 rad/s", Color::Orange, fast.output_points())
            .legend(Corner::LowerRight)
            .panel("force (N)")
            .line("", Color::Green, slow.command_points())
            .line("", Color::Blue, medium.command_points())
            .line("", Color::Orange, fast.command_points()),
    )?;

    // A second-order step overshoots by exp(-π ζ / √(1 - ζ²)), at any frequency.
    let design_overshoot = (-std::f64::consts::PI * DAMPING / (1.0 - DAMPING * DAMPING).sqrt()).exp();
    println!("designed overshoot: {:.1} %", 1e2 * design_overshoot);
    for response in [&slow, &medium, &fast] {
        check(
            (response.metrics(1.0)?.overshoot - design_overshoot).abs() < 0.01,
            "the overshoot should match the design to one point",
        )?;
    }
    Ok(())
}
