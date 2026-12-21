//! Sliding mode control: ignoring a disturbance, and what the boundary layer is for.
//!
//! A 1 kg cart moves 1 m against an unknown force of up to 0.8 N. The controller knows only that
//! the force is smaller than its switching gain. A thin boundary layer holds the error tighter but
//! makes the command chatter; a wider one gives a smooth command and a small, bounded error.
//!
//! Run it with `cargo run -p regulate-examples --example sliding_mode`.

use std::error::Error;

use regulate::nonlinear::{PhaseState, SlidingMode, SlidingModeConfig};
use regulate::{ControlError, Controller, OutputLimits};
use regulate_examples::figure::{Color, Corner, Figure};
use regulate_examples::harness::{Options, Response, check};

/// The control period $\Delta t$, in seconds.
const TIME_STEP: f64 = 5e-3;
/// Control periods simulated: 20 s.
const STEPS: u32 = 4_000;
/// The surface slope $\lambda$, in 1/s.
const SURFACE_SLOPE: f64 = 1.0;

/// The unknown force on the cart, in N.
fn disturbance(time: f64) -> f64 {
    0.3 + 0.5 * (1.5 * time).sin()
}

/// Moves the cart 1 m with the given boundary layer.
fn step_response(boundary_layer: f64) -> Result<Response, ControlError> {
    // --8<-- [start:design]
    let config = SlidingModeConfig {
        surface_slope: SURFACE_SLOPE, // the error decays as e^(-t) on the surface
        switching_gain: 2.0,          // more than the 0.8 N the disturbance can reach
        boundary_layer,
    };
    let mut controller = SlidingMode::new(config, OutputLimits::symmetric(5.0)?)?;
    let target = PhaseState { value: 1.0, rate: 0.0 };
    // --8<-- [end:design]
    let mut cart = PhaseState { value: 0.0, rate: 0.0 };
    let mut response = Response::default();
    for step in 0..=STEPS {
        let time = f64::from(step) * TIME_STEP;
        let force = controller.update(&target, &cart, TIME_STEP)?;
        response.record(time, cart.value, force);
        // The cart weighs 1 kg, so the total force is its acceleration.
        let acceleration = force + disturbance(time);
        cart.value += cart.rate * TIME_STEP + 0.5 * acceleration * TIME_STEP * TIME_STEP;
        cart.rate += acceleration * TIME_STEP;
    }
    Ok(response)
}

/// The mean change of the command from one period to the next over the last 5 s, in N.
fn chatter(response: &Response) -> f64 {
    let late: Vec<f64> = response
        .command_points()
        .filter(|&(time, _)| time > 15.0)
        .map(|(_, force)| force)
        .collect();
    let travel: f64 = late
        .iter()
        .zip(late.iter().skip(1))
        .map(|(before, after)| (after - before).abs())
        .sum();
    travel / 1_000.0
}

fn main() -> Result<(), Box<dyn Error>> {
    let options = Options::from_env()?;
    let (thin_layer, wide_layer) = (1e-3, 0.02);
    let thin = step_response(thin_layer)?;
    let wide = step_response(wide_layer)?;

    println!(
        "{:<22} {:>12} {:>14} {:>18}",
        "boundary layer", "bound", "worst error", "change per period"
    );
    for (layer, response) in [(thin_layer, &thin), (wide_layer, &wide)] {
        println!(
            "{layer:<22} {:>9.2} mm {:>11.3} mm {:>16.4} N",
            1e3 * layer / SURFACE_SLOPE,
            1e3 * response.worst_error(12.0, |_| 1.0),
            chatter(response),
        );
    }

    let millimetres = |response: &Response| -> Vec<(f64, f64)> {
        response
            .output_points()
            .filter(|&(time, _)| time >= 12.0)
            .map(|(time, position)| (time, 1e3 * (position - 1.0)))
            .collect()
    };
    let late_forces = |response: &Response| -> Vec<(f64, f64)> {
        response.command_points().filter(|&(time, _)| time >= 12.0).collect()
    };
    let early = |points: &mut dyn Iterator<Item = (f64, f64)>| -> Vec<(f64, f64)> {
        points.take_while(|&(time, _)| time <= 8.0).collect()
    };
    options.save(
        "sliding_mode",
        &Figure::new("time (s)", "position (m)")
            .line("setpoint", Color::Black, [(0.0, 1.0), (8.0, 1.0)])
            .line("ϕ = 0.001 m/s", Color::Orange, early(&mut thin.output_points()))
            .line("ϕ = 0.02 m/s", Color::Blue, early(&mut wide.output_points()))
            .legend(Corner::LowerRight)
            .panel("force (N)")
            .line("", Color::Orange, early(&mut thin.command_points()))
            .line("", Color::Blue, early(&mut wide.command_points())),
    )?;
    options.save(
        "sliding_mode_layer",
        &Figure::new("time (s)", "position error (mm)")
            .line("ϕ = 0.001 m/s", Color::Orange, millimetres(&thin))
            .line("ϕ = 0.02 m/s", Color::Blue, millimetres(&wide))
            .limit("bound for ϕ = 0.02", 1e3 * wide_layer / SURFACE_SLOPE)
            .limit("", -1e3 * wide_layer / SURFACE_SLOPE)
            .y_range(-30.0..30.0)
            .legend(Corner::UpperRight)
            .panel("force (N)")
            .line("", Color::Orange, late_forces(&thin))
            .line("", Color::Blue, late_forces(&wide)),
    )?;

    check(
        wide.worst_error(12.0, |_| 1.0) < wide_layer / SURFACE_SLOPE,
        "the error should stay inside its bound",
    )?;
    check(
        chatter(&wide) < 0.05 * chatter(&thin),
        "the wide layer should remove the chatter",
    )
}
