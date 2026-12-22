//! Pointing references: a camera follows a target that drives past.
//!
//! [`PointingFrame`] turns "point the boresight there and keep the camera upright" into the
//! attitude, body rate and angular acceleration an [`AttitudeController`] tracks. The target passes
//! 10 m away at 10 m/s. With the derivatives of the line of sight the camera stays on it; with the
//! direction alone it trails behind.
//!
//! Run it with `cargo run -p regulate-examples --example pointing`.

use std::error::Error;

use nalgebra::{Matrix3, Vector3};
use regulate::geometric::{AttitudeController, AttitudeGains, PointingFrame, VectorDerivatives};
use regulate::{ControlError, Controller, OutputLimits};
use regulate_examples::figure::{Color, Corner, Figure};
use regulate_examples::harness::{Options, check};
use regulate_examples::rigid_body::RigidBody;

/// The control period $\Delta t$, in seconds.
const TIME_STEP: f64 = 1e-3;
/// Control periods simulated: 6 s.
const STEPS: u32 = 6_000;
/// The target's velocity, in m/s.
const TARGET_VELOCITY: Vector3<f64> = Vector3::new(0.0, 10.0, 0.0);

/// The line of sight $v$ to the target, which passes 10 m in front and 2 m below at 3 s.
fn line_of_sight(time: f64) -> Vector3<f64> {
    Vector3::new(10.0, 0.0, -2.0) + TARGET_VELOCITY * (time - 3.0)
}

/// Follows the target, and returns the angle between boresight and target over time, in degrees.
fn follow(with_derivatives: bool) -> Result<Vec<(f64, f64)>, ControlError> {
    let inertia = Matrix3::from_diagonal_element(0.01);
    let gains = AttitudeGains {
        attitude: 0.01 * 100.0, // 10 rad/s
        rate: 2.0 * 0.01 * 10.0,
    };
    let mut controller = AttitudeController::new(gains, inertia, [OutputLimits::symmetric(1.0)?; 3])?;

    // --8<-- [start:frame]
    // The camera looks along body +x, and body +z stays as close to world up as it can.
    let boresight = Vector3::x();
    let frame = PointingFrame::new(boresight, Vector3::z())?;
    let up = VectorDerivatives::constant(Vector3::z());
    // --8<-- [end:frame]

    let start = frame.reference(&VectorDerivatives::constant(line_of_sight(0.0)), &up)?;
    let mut camera = RigidBody::at_rest(1.0, inertia, start.attitude)?;
    let mut errors = Vec::new();
    for step in 0..=STEPS {
        let time = f64::from(step) * TIME_STEP;
        // --8<-- [start:loop]
        let direction = line_of_sight(time);
        let pointing = if with_derivatives {
            VectorDerivatives {
                value: direction,
                rate: TARGET_VELOCITY,
                acceleration: Vector3::zeros(),
            }
        } else {
            VectorDerivatives::constant(direction)
        };
        let reference = frame.reference(&pointing, &up)?;
        let torque = controller.update(&reference, &camera.state.attitude, TIME_STEP)?;
        // --8<-- [end:loop]
        let error = (camera.state.attitude.attitude * boresight).angle(&direction);
        errors.push((time, error.to_degrees()));
        camera.step(&Vector3::zeros(), &torque, TIME_STEP);
    }
    Ok(errors)
}

fn main() -> Result<(), Box<dyn Error>> {
    let options = Options::from_env()?;
    let direction_only = follow(false)?;
    let with_derivatives = follow(true)?;

    // The camera starts at rest, so give it a second to catch the target.
    let worst = |errors: &[(f64, f64)]| {
        errors
            .iter()
            .filter(|&&(time, _)| time > 1.0)
            .map(|&(_, error)| error)
            .fold(0.0, f64::max)
    };
    println!("worst pointing error after the first second");
    println!("direction only:   {:.3} deg", worst(&direction_only));
    println!("with derivatives: {:.3} deg", worst(&with_derivatives));

    let azimuth = (0..=STEPS).map(|step| {
        let time = f64::from(step) * TIME_STEP;
        let direction = line_of_sight(time);
        (time, direction.y.atan2(direction.x).to_degrees())
    });
    options.save(
        "pointing",
        &Figure::new("time (s)", "pointing error (deg)")
            .line("direction only", Color::Orange, direction_only.iter().copied())
            .line("with derivatives", Color::Blue, with_derivatives.iter().copied())
            .legend(Corner::UpperRight)
            .panel("target azimuth (deg)")
            .line("", Color::Black, azimuth),
    )?;

    check(worst(&with_derivatives) < 0.1, "the camera should stay on the target")?;
    check(worst(&direction_only) > 5.0, "without rates the camera should trail")
}
