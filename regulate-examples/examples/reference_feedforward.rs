//! Reference feedforward: the input that holds a setpoint.
//!
//! A 1 kg mass on a 4 N/m spring moves 1 m. Holding it there takes 4 N, which state feedback alone
//! never commands, so it stops short. Adding the holding force from the model fixes that. When the
//! real spring is 20% stiffer than the model, feedforward is off by the model's error, and LQI is
//! not.
//!
//! Run it with `cargo run -p regulate-examples --example reference_feedforward`.

use std::error::Error;

use nalgebra::{Matrix1, Matrix2, Vector1, Vector2};
use regulate::linear::{ContinuousStateSpace, Lqi, StateFeedback, lqr_gain};
use regulate::plants::MassSpringDamper;
use regulate::{Controller, OutputLimits};
use regulate_examples::figure::{Color, Corner, Figure};
use regulate_examples::harness::{Options, Response, check, print_metrics, print_metrics_header, simulate};

/// The control period $\Delta t$, in seconds.
const TIME_STEP: f64 = 0.01;
/// Control periods simulated: 5 s.
const STEPS: u32 = 500;
/// The mass, in kg, and the damping, in N s/m.
const MASS: f64 = 1.0;
const DAMPING: f64 = 0.5;
/// The spring's stiffness in the model, in N/m.
const STIFFNESS: f64 = 4.0;
/// The stiffness of the spring that is 20% stiffer than the model says, in N/m.
const REAL_STIFFNESS: f64 = 4.8;

fn main() -> Result<(), Box<dyn Error>> {
    let options = Options::from_env()?;
    let modelled = MassSpringDamper::new(MASS, DAMPING, STIFFNESS)?;
    let stiffer = MassSpringDamper::new(MASS, DAMPING, REAL_STIFFNESS)?;
    let model = ContinuousStateSpace::new(
        Matrix2::new(0.0, 1.0, -STIFFNESS / MASS, -DAMPING / MASS),
        Vector2::new(0.0, 1.0 / MASS),
        Vector2::new(1.0, 0.0).transpose(), // the output is the position
        Matrix1::new(0.0),
    )?;
    let plant = model.discretize(TIME_STEP)?;
    let limits = [OutputLimits::symmetric(20.0)?];
    let (state_cost, input_cost) = (Matrix2::new(100.0, 0.0, 0.0, 1.0), Matrix1::new(1.0));
    let gain = lqr_gain(plant.a(), plant.b(), &state_cost, &input_cost)?;

    let mut feedback = StateFeedback::new(gain, limits)?;
    let target = Vector2::new(1.0, 0.0);
    let without = simulate(&modelled, [0.0; 2], TIME_STEP, STEPS, |_, state| {
        Ok(feedback.update(&target, &Vector2::from(state), TIME_STEP)?.x)
    })?;

    // --8<-- [start:design]
    // Once: the state and the force that hold the mass at 1 m.
    let (setpoint, holding_force) = plant.reference_gains()?.equilibrium(&Vector1::new(1.0));

    let mut controller = StateFeedback::new(gain, limits)?;
    let mut with_feedforward = |spring: &MassSpringDamper<f64>| {
        simulate(spring, [0.0; 2], TIME_STEP, STEPS, |_, state| {
            let state = Vector2::from(state);
            let force = controller.update_with_feedforward(&setpoint, &state, &holding_force, TIME_STEP)?;
            Ok(force.x)
        })
    };
    // --8<-- [end:design]
    let exact = with_feedforward(&modelled)?;
    let mismatched = with_feedforward(&stiffer)?;

    let mut lqi = Lqi::new(&plant, &state_cost, &Matrix1::new(0.05), &input_cost, limits)?;
    let integral = simulate(&stiffer, [0.0; 2], TIME_STEP, STEPS, |_, state| {
        Ok(lqi.update(&Vector1::new(1.0), &Vector2::from(state), TIME_STEP)?.x)
    })?;

    println!("holding force: {:.3} N", holding_force.x);
    print_metrics_header();
    for (label, response) in [
        ("feedback only", &without),
        ("feedforward", &exact),
        ("feedforward, +20% k", &mismatched),
        ("LQI, +20% k", &integral),
    ] {
        print_metrics(label, &response.metrics(1.0)?);
    }

    let end = f64::from(STEPS) * TIME_STEP;
    options.save(
        "reference_feedforward",
        &Figure::new("time (s)", "position (m)")
            .line("setpoint", Color::Black, [(0.0, 1.0), (end, 1.0)])
            .line("feedback only", Color::Orange, without.output_points())
            .line("with feedforward", Color::Blue, exact.output_points())
            .legend(Corner::LowerRight)
            .panel("position, 20% stiffer spring (m)")
            .line("setpoint", Color::Black, [(0.0, 1.0), (end, 1.0)])
            .line("with feedforward", Color::Blue, mismatched.output_points())
            .line("LQI", Color::Green, integral.output_points())
            .legend(Corner::LowerRight),
    )?;

    let error = |response: &Response| response.metrics(1.0).map(|metrics| metrics.steady_state_error);
    check(
        (holding_force.x - STIFFNESS).abs() < 1e-9,
        "the spring needs 4 N at 1 m",
    )?;
    check(
        (error(&without)? - STIFFNESS / (STIFFNESS + gain.x)).abs() < 1e-3,
        "feedback alone should stop short by k / (k + K)",
    )?;
    check(error(&exact)?.abs() < 1e-3, "feedforward should remove the error")?;
    check(
        (0.05..0.1).contains(&error(&mismatched)?),
        "a 20% stiffness error should leave some of it",
    )?;
    check(error(&integral)?.abs() < 5e-3, "LQI should remove the rest")
}
