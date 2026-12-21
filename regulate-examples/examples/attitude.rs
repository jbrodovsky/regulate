//! Attitude control on SO(3): righting a rigid body from any tilt.
//!
//! A body is released at rest at 45°, 120° and 179° from its reference and turned back by the same
//! [`AttitudeController`]. There is no Euler angle to lock and no quaternion sign to choose: the
//! error is defined on the rotation group itself.
//!
//! Run it with `cargo run -p regulate-examples --example attitude`.

use std::error::Error;

use nalgebra::{Matrix3, Unit, UnitQuaternion, Vector3};
use regulate::geometric::{AttitudeController, AttitudeGains, AttitudeReference};
use regulate::{ControlError, Controller, OutputLimits};
use regulate_examples::figure::{Color, Corner, Figure};
use regulate_examples::harness::{Options, check};
use regulate_examples::rigid_body::RigidBody;

/// The control period $\Delta t$, in seconds.
const TIME_STEP: f64 = 2e-3;
/// Control periods simulated: 5 s.
const STEPS: u32 = 2_500;

/// The angle to the reference and the size of the torque over a run.
#[derive(Debug, Default)]
struct Recovery {
    /// The angle between the attitude and its reference, in degrees.
    angle: Vec<(f64, f64)>,
    /// The torque $\lVert M \rVert$, in N·m.
    torque: Vec<(f64, f64)>,
}

impl Recovery {
    /// The time after which the angle stays below 1°.
    fn settling_time(&self) -> f64 {
        self.angle
            .iter()
            .rev()
            .find(|&&(_, angle)| angle > 1.0)
            .map_or(0.0, |&(time, _)| time)
    }
}

/// Releases the body at a tilt about a skew axis and lets the controller right it.
fn recover(initial_tilt: f64) -> Result<Recovery, ControlError> {
    // --8<-- [start:design]
    // Inertia J in kg·m², with different values about each axis.
    let inertia = Matrix3::from_diagonal(&Vector3::new(0.02, 0.03, 0.04));
    // k_R = J ω_n², k_Ω = 2ζ J ω_n on the largest inertia, for 6 rad/s and ζ = 1.
    let (natural_frequency, damping) = (6.0, 1.0);
    let gains = AttitudeGains {
        attitude: 0.04 * natural_frequency * natural_frequency,
        rate: 2.0 * damping * 0.04 * natural_frequency,
    };
    let mut controller = AttitudeController::new(gains, inertia, [OutputLimits::symmetric(2.0)?; 3])?;
    let reference = AttitudeReference::constant(UnitQuaternion::identity());
    // --8<-- [end:design]

    let axis = Unit::new_normalize(Vector3::new(1.0, 1.0, 0.5));
    let tilt = UnitQuaternion::from_axis_angle(&axis, initial_tilt.to_radians());
    let mut body = RigidBody::at_rest(1.0, inertia, tilt)?;
    let mut recovery = Recovery::default();
    // --8<-- [start:loop]
    for step in 0..=STEPS {
        let torque = controller.update(&reference, &body.state.attitude, TIME_STEP)?;
        let time = f64::from(step) * TIME_STEP;
        let angle = body.state.attitude.attitude.angle_to(&reference.attitude);
        recovery.angle.push((time, angle.to_degrees()));
        recovery.torque.push((time, torque.norm()));
        body.step(&Vector3::zeros(), &torque, TIME_STEP);
    }
    // --8<-- [end:loop]
    Ok(recovery)
}

fn main() -> Result<(), Box<dyn Error>> {
    let options = Options::from_env()?;
    let small = recover(45.0)?;
    let large = recover(120.0)?;
    let inverted = recover(179.0)?;

    println!("time to stay within 1 degree");
    for (label, recovery) in [("45 deg", &small), ("120 deg", &large), ("179 deg", &inverted)] {
        println!("{label:>8}: {:.2} s", recovery.settling_time());
        check(recovery.settling_time() < 4.0, "the body should come upright")?;
    }

    options.save(
        "attitude",
        &Figure::new("time (s)", "angle to the reference (deg)")
            .line("from 45°", Color::Green, small.angle)
            .line("from 120°", Color::Blue, large.angle)
            .line("from 179°", Color::Orange, inverted.angle)
            .legend(Corner::UpperRight)
            .panel("torque (N·m)")
            .line("", Color::Green, small.torque)
            .line("", Color::Blue, large.torque)
            .line("", Color::Orange, inverted.torque),
    )?;
    Ok(())
}
