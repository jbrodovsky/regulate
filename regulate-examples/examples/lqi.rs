//! LQI: integral action for state feedback.
//!
//! A 1 kg cart moves 1 m while a constant 0.5 N pushes back, as on a slope the model does not know
//! about. LQR stops where its spring-like gain balances the slope. LQI, designed on the same model,
//! integrates the remaining error away.
//!
//! Run it with `cargo run -p regulate-examples --example lqi`.

use std::error::Error;

use nalgebra::{Matrix1, Matrix2, Vector1, Vector2};
use regulate::linear::{ContinuousStateSpace, Lqi, StateFeedback, lqr_gain};
use regulate::plants::Plant;
use regulate::{Controller, OutputLimits};
use regulate_examples::figure::{Color, Corner, Figure};
use regulate_examples::harness::{Options, check, print_metrics, print_metrics_header, simulate};

/// The control period $\Delta t$, in seconds.
const TIME_STEP: f64 = 0.01;
/// Control periods simulated: 12 s.
const STEPS: u32 = 1_200;
/// The unmodelled force $d$, in N.
const DISTURBANCE: f64 = -0.5;

/// A 1 kg cart with a constant disturbance force: $\ddot{y} = u + d$.
#[derive(Debug, Clone, Copy)]
struct CartOnSlope;

impl Plant<f64> for CartOnSlope {
    type State = [f64; 2];
    type Input = f64;
    type Output = f64;

    fn derivative(&self, state: &[f64; 2], force: &f64) -> [f64; 2] {
        let [_, velocity] = *state;
        [velocity, force + DISTURBANCE]
    }

    fn output(&self, state: &[f64; 2]) -> f64 {
        let [position, _] = *state;
        position
    }
}

fn main() -> Result<(), Box<dyn Error>> {
    let options = Options::from_env()?;
    // The model has no slope in it.
    let model = ContinuousStateSpace::new(
        Matrix2::new(0.0, 1.0, 0.0, 0.0),
        Vector2::new(0.0, 1.0),
        Vector2::new(1.0, 0.0).transpose(),
        Matrix1::new(0.0),
    )?;
    let plant = model.discretize(TIME_STEP)?;
    let limits = [OutputLimits::symmetric(20.0)?];
    let state_cost = Matrix2::new(1.0, 0.0, 0.0, 0.25);
    let input_cost = Matrix1::new(0.1);

    let gain = lqr_gain(plant.a(), plant.b(), &state_cost, &input_cost)?;
    let mut lqr = StateFeedback::new(gain, limits)?;
    let with_lqr = simulate(&CartOnSlope, [0.0; 2], TIME_STEP, STEPS, |_, state| {
        Ok(lqr.update(&Vector2::new(1.0, 0.0), &Vector2::from(state), TIME_STEP)?.x)
    })?;

    // --8<-- [start:design]
    // The same weights, and one on the integral of the position error.
    let integral_cost = Matrix1::new(1e-4);
    let mut lqi = Lqi::new(&plant, &state_cost, &integral_cost, &input_cost, limits)?;
    // The setpoint is the output y_r, not a state.
    let position_setpoint = Vector1::new(1.0);
    let with_lqi = simulate(&CartOnSlope, [0.0; 2], TIME_STEP, STEPS, |_, state| {
        Ok(lqi.update(&position_setpoint, &Vector2::from(state), TIME_STEP)?.x)
    })?;
    // --8<-- [end:design]

    print_metrics_header();
    print_metrics("LQR", &with_lqr.metrics(1.0)?);
    print_metrics("LQI", &with_lqi.metrics(1.0)?);
    println!(
        "LQR position gain: {:.3} N/m, so 0.5 N should cost {:.3} m",
        gain.x,
        -DISTURBANCE / gain.x
    );

    options.save(
        "lqi",
        &Figure::new("time (s)", "position (m)")
            .line("setpoint", Color::Black, [(0.0, 1.0), (12.0, 1.0)])
            .line("LQR", Color::Orange, with_lqr.output_points())
            .line("LQI", Color::Blue, with_lqi.output_points())
            .legend(Corner::LowerRight)
            .panel("force (N)")
            .line("", Color::Orange, with_lqr.command_points())
            .line("", Color::Blue, with_lqi.command_points()),
    )?;

    check(
        (with_lqr.metrics(1.0)?.steady_state_error + DISTURBANCE / gain.x).abs() < 1e-3,
        "LQR should settle d / k short",
    )?;
    check(
        with_lqi.metrics(1.0)?.steady_state_error.abs() < 5e-3,
        "LQI should remove the error",
    )
}
