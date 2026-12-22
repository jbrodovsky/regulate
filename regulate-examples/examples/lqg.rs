//! LQG by composition: an LQR on the state estimate of a Kalman filter.
//!
//! A 1 kg cart ([`DoubleIntegrator`]) moves 1 m, but only its position is measured, with 2 cm of
//! noise. The velocity the LQR needs comes from the Kalman filter in the companion crate
//! [`estimate`], run on the same discrete model. Differencing the measurements instead gives a
//! velocity so noisy that the force jumps between its limits.
//!
//! Run it with `cargo run -p regulate-examples --example lqg`.

use std::error::Error;

use estimate::covariance::Dense;
use estimate::filter::{Filter, Predict, Update};
use estimate::gaussian::Kf;
use estimate::model::{LinearMeasurement, LinearProcess};
use nalgebra::{Matrix1, Matrix2, Vector1, Vector2};
use rand::SeedableRng;
use rand::rngs::StdRng;
use rand_distr::{Distribution, Normal};
use regulate::linear::{ContinuousStateSpace, StateFeedback, lqr_gain};
use regulate::plants::{DoubleIntegrator, Plant};
use regulate::{Controller, OutputLimits};
use regulate_examples::figure::{Color, Corner, Figure};
use regulate_examples::harness::{Options, Response, check};
use regulate_examples::hold;

/// The control period $\Delta t$, in seconds.
const TIME_STEP: f64 = 0.01;
/// Control periods simulated: 8 s.
const STEPS: u32 = 800;
/// The standard deviation of the position sensor, in metres.
const SENSOR_DEVIATION: f64 = 0.02;
/// The seed of the sensor noise.
const SEED: u64 = 42;

fn main() -> Result<(), Box<dyn Error>> {
    let options = Options::from_env()?;
    let model = ContinuousStateSpace::new(
        Matrix2::new(0.0, 1.0, 0.0, 0.0),
        Vector2::new(0.0, 1.0),
        Vector2::new(1.0, 0.0).transpose(),
        Matrix1::new(0.0),
    )?;
    let plant = model.discretize(TIME_STEP)?;
    let gain = lqr_gain(
        plant.a(),
        plant.b(),
        &Matrix2::new(1.0, 0.0, 0.0, 0.25),
        &Matrix1::new(0.04),
    )?;
    let mut controller = StateFeedback::new(gain, [OutputLimits::symmetric(5.0)?])?;
    let target = Vector2::new(1.0, 0.0);
    let noise = Normal::new(0.0, SENSOR_DEVIATION)?;

    // --8<-- [start:filter]
    // The filter runs on the regulator's own model: x = A x + B u + w, z = C x + v.
    let process = LinearProcess::new(*plant.a(), *plant.b(), Matrix2::new(1e-8, 0.0, 0.0, 1e-6))?;
    let sensor = LinearMeasurement::new(*plant.c(), Matrix1::new(SENSOR_DEVIATION.powi(2)))?;
    let mut filter = Kf::new(Vector2::zeros(), Dense::new(Matrix2::new(1e-4, 0.0, 0.0, 1e-4))?)?;
    // --8<-- [end:filter]

    let mut generator = StdRng::seed_from_u64(SEED);
    let mut state = [0.0; 2];
    let mut measurements = Vec::new();
    let mut with_filter = Response::default();
    for step in 0..=STEPS {
        let time = f64::from(step) * TIME_STEP;
        let position = DoubleIntegrator.output(&state);
        let measured = position + noise.sample(&mut generator);
        measurements.push((time, measured));
        // --8<-- [start:loop]
        filter.update(&sensor, &Vector1::new(measured))?;
        let command = controller.update(&target, filter.belief().mean(), TIME_STEP)?;
        // The filter predicts with the command the actuator gets, which is the saturated one.
        filter.predict(&process, &command)?;
        // --8<-- [end:loop]
        with_filter.record(time, position, command.x);
        state = hold(&DoubleIntegrator, &state, &command.x, TIME_STEP, 1);
    }

    // The same gain, fed the raw position and its finite difference.
    let mut generator = StdRng::seed_from_u64(SEED);
    let mut state = [0.0; 2];
    let mut previous = 0.0;
    let mut with_difference = Response::default();
    for step in 0..=STEPS {
        let position = DoubleIntegrator.output(&state);
        let measured = position + noise.sample(&mut generator);
        let differenced = Vector2::new(measured, (measured - previous) / TIME_STEP);
        previous = measured;
        let command = controller.update(&target, &differenced, TIME_STEP)?;
        with_difference.record(f64::from(step) * TIME_STEP, position, command.x);
        state = hold(&DoubleIntegrator, &state, &command.x, TIME_STEP, 1);
    }

    let effort = |response: &Response| {
        let late: Vec<f64> = response
            .command_points()
            .filter(|&(time, _)| time > 5.0)
            .map(|(_, force)| force * force)
            .collect();
        (late.iter().sum::<f64>() / f64::from(u32::try_from(late.len()).unwrap_or(u32::MAX))).sqrt()
    };
    println!("over the last 3 s, holding still");
    println!("{:<20} {:>12} {:>16}", "", "RMS force", "worst error");
    for (label, response) in [("Kalman filter", &with_filter), ("finite difference", &with_difference)] {
        println!(
            "{label:<20} {:>10.3} N {:>14.4} m",
            effort(response),
            response.worst_error(5.0, |_| 1.0)
        );
    }

    options.save(
        "lqg",
        &Figure::new("time (s)", "position (m)")
            .dots("measurement", Color::Grey, measurements)
            .line("setpoint", Color::Black, [(0.0, 1.0), (8.0, 1.0)])
            .line(
                "position, LQR on the estimate",
                Color::Blue,
                with_filter.output_points(),
            )
            .legend(Corner::LowerRight)
            .panel("force (N)")
            .line("LQR on differences", Color::Orange, with_difference.command_points())
            .line("LQR on the estimate", Color::Blue, with_filter.command_points())
            .legend(Corner::UpperRight),
    )?;

    check(
        with_filter.worst_error(5.0, |_| 1.0) < 0.03,
        "the cart should hold its position",
    )?;
    check(
        effort(&with_filter) < 0.1 * effort(&with_difference),
        "the filter should cut the force's noise by ten at least",
    )
}
