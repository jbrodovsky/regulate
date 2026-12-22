//! Balancing a cart-pole on noisy measurements of its position and angle.
//!
//! The regulator is the LQR of the `cart_pole` example. It needs four states, and the sensors give
//! two: the cart's position with 2 mm of noise and the pole's angle with 0.2° of noise. A Kalman
//! filter from the companion crate [`estimate`] supplies the state, from the same linear model.
//!
//! Run it with `cargo run -p regulate-examples --example cart_pole_lqg`.

use std::error::Error;

use estimate::covariance::Dense;
use estimate::filter::{Filter, Predict, Update};
use estimate::gaussian::Kf;
use estimate::model::{LinearMeasurement, LinearProcess};
use nalgebra::{Matrix1, Matrix2, Matrix2x4, Matrix4, Vector2, Vector4};
use rand::SeedableRng;
use rand::rngs::StdRng;
use rand_distr::{Distribution, Normal};
use regulate::linear::{StateFeedback, lqr_gain};
use regulate::{Controller, OutputLimits};
use regulate_examples::cart_pole::CartPole;
use regulate_examples::figure::{Color, Corner, Figure};
use regulate_examples::harness::{Options, check};
use regulate_examples::hold;

/// The control period $\Delta t$, in seconds.
const TIME_STEP: f64 = 0.01;
/// Control periods simulated: 8 s.
const STEPS: u32 = 800;
/// The position sensor's standard deviation, in metres.
const POSITION_DEVIATION: f64 = 0.002;
/// The angle sensor's standard deviation, in degrees.
const ANGLE_DEVIATION: f64 = 0.2;
/// The seed of the sensor noise.
const SEED: u64 = 7;

fn main() -> Result<(), Box<dyn Error>> {
    let options = Options::from_env()?;
    let plant = CartPole::ON_THE_LEVEL.linearized()?.discretize(TIME_STEP)?;
    let state_cost = Matrix4::from_diagonal(&Vector4::new(25.0, 1.0, 100.0, 1.0));
    let gain = lqr_gain(plant.a(), plant.b(), &state_cost, &Matrix1::new(0.01))?;
    let mut controller = StateFeedback::new(gain, [OutputLimits::symmetric(20.0)?])?;
    let upright = Vector4::new(0.5, 0.0, 0.0, 0.0);

    // --8<-- [start:filter]
    let angle_deviation = ANGLE_DEVIATION.to_radians();
    let process_noise = Matrix4::from_diagonal(&Vector4::new(1e-8, 1e-5, 1e-8, 1e-4));
    let process = LinearProcess::new(*plant.a(), *plant.b(), process_noise)?;
    // z = [position, angle] + noise
    let sensors = LinearMeasurement::new(
        Matrix2x4::new(1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0),
        Matrix2::from_diagonal(&Vector2::new(POSITION_DEVIATION.powi(2), angle_deviation.powi(2))),
    )?;
    let initial_covariance = Matrix4::from_diagonal_element(1e-2);
    let mut filter = Kf::new(Vector4::zeros(), Dense::new(initial_covariance)?)?;
    // --8<-- [end:filter]

    let position_noise = Normal::new(0.0, POSITION_DEVIATION)?;
    let angle_noise = Normal::new(0.0, angle_deviation)?;
    let mut generator = StdRng::seed_from_u64(SEED);
    // Released 5° from upright, which the filter does not know.
    let mut state = [0.0, 0.0, 5.0_f64.to_radians(), 0.0];
    let (mut positions, mut measured_angles) = (Vec::new(), Vec::new());
    let (mut angles, mut estimated_angles, mut forces) = (Vec::new(), Vec::new(), Vec::new());
    let mut worst_position: f64 = 0.0;
    let mut worst_angle: f64 = 0.0;
    for step in 0..=STEPS {
        let time = f64::from(step) * TIME_STEP;
        let [position, _, angle, _] = state;
        let measurement = Vector2::new(
            position + position_noise.sample(&mut generator),
            angle + angle_noise.sample(&mut generator),
        );
        // --8<-- [start:loop]
        filter.update(&sensors, &measurement)?;
        let force = controller.update(&upright, filter.belief().mean(), TIME_STEP)?;
        let estimated_angle = filter.belief().mean().z;
        filter.predict(&process, &force)?;
        // --8<-- [end:loop]
        positions.push((time, position));
        measured_angles.push((time, measurement.y.to_degrees()));
        angles.push((time, angle.to_degrees()));
        estimated_angles.push((time, estimated_angle.to_degrees()));
        forces.push((time, force.x));
        if time > 5.0 {
            worst_position = worst_position.max((position - upright.x).abs());
            worst_angle = worst_angle.max(angle.abs().to_degrees());
        }
        state = hold(&CartPole::ON_THE_LEVEL, &state, &force.x, TIME_STEP, 10);
    }

    println!("while balancing, after 5 s");
    println!("worst position error: {:.1} mm", 1e3 * worst_position);
    println!("worst pole angle:     {worst_angle:.2} deg");

    options.save(
        "cart_pole_lqg",
        &Figure::new("time (s)", "pole angle (deg)")
            .dots("measured", Color::Grey, measured_angles)
            .line("estimated", Color::Orange, estimated_angles)
            .line("true", Color::Blue, angles)
            .legend(Corner::UpperRight)
            .panel("position (m)")
            .line("setpoint", Color::Black, [(0.0, 0.5), (8.0, 0.5)])
            .line("position", Color::Blue, positions)
            .legend(Corner::LowerRight)
            .panel("force (N)")
            .line("", Color::Blue, forces),
    )?;

    check(worst_angle < 1.0, "the pole should balance within a degree")?;
    check(worst_position < 0.05, "the cart should hold its position within 5 cm")
}
