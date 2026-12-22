//! LQR: trading speed against effort with two weights.
//!
//! A 1 kg cart ([`DoubleIntegrator`]) moves 1 m under three LQR designs that differ only in the
//! price $R$ of force. The design never mentions poles: it finds them, always well damped.
//!
//! Run it with `cargo run -p regulate-examples --example lqr`.

use std::error::Error;

use nalgebra::{Matrix1, Matrix2, Vector2};
use regulate::linear::{ContinuousStateSpace, StateFeedback, lqr_gain};
use regulate::plants::DoubleIntegrator;
use regulate::{ControlError, Controller, OutputLimits};
use regulate_examples::figure::{Color, Corner, Figure};
use regulate_examples::harness::{Options, Response, check, print_metrics, print_metrics_header, simulate};

/// The control period $\Delta t$, in seconds.
const TIME_STEP: f64 = 0.01;
/// Control periods simulated: 16 s.
const STEPS: u32 = 1_600;

/// Moves the cart 1 m with the LQR gain for an input weight $R = 1 / u_{\max}^2$.
fn step_response(acceptable_force: f64) -> Result<Response, ControlError> {
    // --8<-- [start:model]
    // A 1 kg cart: x = [position, velocity], u = force.
    let model = ContinuousStateSpace::new(
        Matrix2::new(0.0, 1.0, 0.0, 0.0),
        Vector2::new(0.0, 1.0),
        Vector2::new(1.0, 0.0).transpose(),
        Matrix1::new(0.0),
    )?;
    let plant = model.discretize(TIME_STEP)?;
    // --8<-- [end:model]
    // --8<-- [start:design]
    // Bryson's rule: each weight is one over the square of the largest acceptable value.
    let (acceptable_error, acceptable_speed) = (1.0_f64, 2.0_f64); // m, m/s
    let state_cost = Matrix2::new(acceptable_error.powi(-2), 0.0, 0.0, acceptable_speed.powi(-2));
    let input_cost = Matrix1::new(acceptable_force.powi(-2));
    let gain = lqr_gain(plant.a(), plant.b(), &state_cost, &input_cost)?;

    let mut controller = StateFeedback::new(gain, [OutputLimits::symmetric(20.0)?])?;
    let target = Vector2::new(1.0, 0.0); // 1 m along, at rest
    simulate(&DoubleIntegrator, [0.0; 2], TIME_STEP, STEPS, |_, state| {
        let command = controller.update(&target, &Vector2::from(state), TIME_STEP)?;
        Ok(command.x)
    })
    // --8<-- [end:design]
}

fn main() -> Result<(), Box<dyn Error>> {
    let options = Options::from_env()?;
    let cheap = step_response(10.0)?;
    let medium = step_response(1.0)?;
    let expensive = step_response(0.2)?;

    print_metrics_header();
    for (label, response) in [
        ("10 N acceptable", &cheap),
        ("1 N acceptable", &medium),
        ("0.2 N acceptable", &expensive),
    ] {
        print_metrics(label, &response.metrics(1.0)?);
        println!("  peak force {:.2} N", response.peak_command());
    }

    options.save(
        "lqr",
        &Figure::new("time (s)", "position (m)")
            .line("setpoint", Color::Black, [(0.0, 1.0), (16.0, 1.0)])
            .line("10 N acceptable", Color::Orange, cheap.output_points())
            .line("1 N acceptable", Color::Blue, medium.output_points())
            .line("0.2 N acceptable", Color::Green, expensive.output_points())
            .legend(Corner::LowerRight)
            .panel("force (N)")
            .line("", Color::Orange, cheap.command_points())
            .line("", Color::Blue, medium.command_points())
            .line("", Color::Green, expensive.command_points()),
    )?;

    check(
        cheap.metrics(1.0)?.rise_time < medium.metrics(1.0)?.rise_time
            && medium.metrics(1.0)?.rise_time < expensive.metrics(1.0)?.rise_time,
        "the cheaper the force, the faster the response should be",
    )?;
    for response in [&cheap, &medium, &expensive] {
        check(
            response.metrics(1.0)?.overshoot < 0.06,
            "every LQR design should be well damped",
        )?;
        check(
            response.metrics(1.0)?.steady_state_error.abs() < 0.01,
            "the cart should arrive",
        )?;
    }
    Ok(())
}
