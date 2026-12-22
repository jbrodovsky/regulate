//! Pose control: a free-flying robot moves and turns at the same time.
//!
//! A 10 kg inspection robot with thrusters in every direction moves to a new position while turning
//! 120°. Its thrusters are fixed to the body, so the direction of the force they must give turns
//! with it. [`PoseController`] does that rotation, and the path through space is the same as if
//! the robot were not turning at all.
//!
//! Run it with `cargo run -p regulate-examples --example pose`.

use std::error::Error;

use nalgebra::{Matrix3, UnitQuaternion, Vector3};
use regulate::geometric::{AttitudeController, AttitudeGains, PoseController, PoseReference, PoseState, PositionGains};
use regulate::{ControlError, Controller, OutputLimits};
use regulate_examples::figure::{Color, Corner, Figure};
use regulate_examples::harness::{Options, check};
use regulate_examples::rigid_body::RigidBody;

/// The control period $\Delta t$, in seconds.
const TIME_STEP: f64 = 5e-3;
/// Control periods simulated: 10 s.
const STEPS: u32 = 2_000;
/// The robot's mass $m$, in kg.
const MASS: f64 = 10.0;
/// The robot's moment of inertia about every axis, in kg·m².
const INERTIA: f64 = 0.5;

/// The states and the body-frame force over a run.
#[derive(Debug, Default)]
struct Flight {
    /// The state at each time.
    states: Vec<(f64, PoseState<f64>)>,
    /// The commanded body-frame force, in N.
    forces: Vec<(f64, Vector3<f64>)>,
}

/// Flies to `position` and `attitude` from rest at the origin.
fn fly(position: Vector3<f64>, attitude: UnitQuaternion<f64>) -> Result<Flight, ControlError> {
    let inertia = Matrix3::from_diagonal_element(INERTIA);
    // --8<-- [start:design]
    // Critically damped at 1 rad/s in position and 2 rad/s in attitude.
    let position_gains = PositionGains {
        position: MASS * 1.0,
        velocity: 2.0 * MASS * 1.0,
    };
    let attitude_gains = AttitudeGains {
        attitude: INERTIA * 4.0,
        rate: 2.0 * INERTIA * 2.0,
    };
    let attitude_loop = AttitudeController::new(attitude_gains, inertia, [OutputLimits::symmetric(5.0)?; 3])?;
    let weightless = Vector3::zeros();
    let force_limits = [OutputLimits::symmetric(40.0)?; 3];
    let mut controller = PoseController::new(position_gains, MASS, weightless, force_limits, attitude_loop)?;
    let reference = PoseReference::constant(position, attitude);
    // --8<-- [end:design]

    let mut robot = RigidBody::at_rest(MASS, inertia, UnitQuaternion::identity())?;
    let mut flight = Flight::default();
    // --8<-- [start:loop]
    for step in 0..=STEPS {
        let wrench = controller.update(&reference, &robot.state, TIME_STEP)?;
        let time = f64::from(step) * TIME_STEP;
        flight.states.push((time, robot.state));
        flight.forces.push((time, wrench.force));
        // The thrusters push in the body frame.
        robot.step(
            &(robot.state.attitude.attitude * wrench.force),
            &wrench.torque,
            TIME_STEP,
        );
    }
    // --8<-- [end:loop]
    Ok(flight)
}

fn main() -> Result<(), Box<dyn Error>> {
    let options = Options::from_env()?;
    let target = Vector3::new(2.0, 1.0, -1.0);
    let turned = UnitQuaternion::from_scaled_axis(Vector3::z() * 120.0_f64.to_radians());
    let turning = fly(target, turned)?;
    let straight = fly(target, UnitQuaternion::identity())?;

    let &(_, end) = turning.states.last().ok_or("the run should not be empty")?;
    let separation = turning
        .states
        .iter()
        .zip(&straight.states)
        .map(|((_, first), (_, second))| (first.position - second.position).norm())
        .fold(0.0, f64::max);
    println!("final position error:  {:.4} m", (end.position - target).norm());
    println!(
        "final attitude error:  {:.6} rad",
        end.attitude.attitude.angle_to(&turned)
    );
    println!("largest gap between the turning and the straight path: {separation:.4} m");

    let position = |axis: fn(&Vector3<f64>) -> f64| {
        turning
            .states
            .iter()
            .map(move |(time, state)| (*time, axis(&state.position)))
            .collect::<Vec<_>>()
    };
    let force = |axis: fn(&Vector3<f64>) -> f64| {
        turning
            .forces
            .iter()
            .map(move |(time, force)| (*time, axis(force)))
            .collect::<Vec<_>>()
    };
    let angle = turning
        .states
        .iter()
        .map(|(time, state)| (*time, state.attitude.attitude.angle_to(&turned).to_degrees()));
    options.save(
        "pose",
        &Figure::new("time (s)", "position (m)")
            .line("x", Color::Blue, position(|vector| vector.x))
            .line("y", Color::Orange, position(|vector| vector.y))
            .line("z", Color::Green, position(|vector| vector.z))
            .y_range(-1.5..3.5)
            .legend(Corner::UpperRight)
            .panel("angle to go (deg)")
            .line("", Color::Blue, angle)
            .panel("body force (N)")
            .line("", Color::Blue, force(|vector| vector.x))
            .line("", Color::Orange, force(|vector| vector.y))
            .line("", Color::Green, force(|vector| vector.z)),
    )?;

    check(
        (end.position - target).norm() < 5e-3,
        "the robot should reach its position",
    )?;
    check(
        end.attitude.attitude.angle_to(&turned) < 1e-3,
        "the robot should reach its attitude",
    )?;
    check(separation < 0.01, "turning should not bend the path")
}
