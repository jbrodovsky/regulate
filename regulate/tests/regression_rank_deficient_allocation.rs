//! Regression tests for <https://github.com/jbrodovsky/regulate/issues/112>.
#![cfg(any(feature = "std", feature = "libm"))]

use nalgebra::{Matrix2x4, Matrix3x2, Matrix4, Vector1, Vector2, Vector3, Vector4};
use regulate::allocation::{WlsConfig, pseudo_inverse, redistributed_pseudo_inverse, weighted_least_squares};
use regulate::{ControlError, OutputLimits};

/// Thrust, roll, pitch and yaw from four rotors, the first of which has failed.
const fn failed_rotor() -> Matrix4<f64> {
    Matrix4::new(
        0.0, 1.0, 1.0, 1.0, //
        0.0, 1.0, 1.0, -1.0, //
        0.0, 1.0, -1.0, -1.0, //
        0.0, -0.1, 0.1, -0.1,
    )
}

#[test]
fn a_lost_actuator_is_reported_and_not_allocated_as_zeros() {
    let demand = Vector4::new(20.0, 0.0, 0.0, 0.0);
    let limits = [OutputLimits::new(0.0, 10.0).unwrap(); 4];
    let expected = Err(ControlError::InvalidParameter);
    assert_eq!(pseudo_inverse(&failed_rotor(), &demand), expected);
    assert_eq!(
        redistributed_pseudo_inverse(&failed_rotor(), &demand, &limits),
        expected
    );
}

#[test]
fn more_axes_than_actuators_are_reported() {
    let effectiveness = Matrix3x2::new(1.0, 0.0, 0.0, 1.0, 1.0, 1.0);
    let limits = [OutputLimits::symmetric(1.0).unwrap(); 2];
    let command = redistributed_pseudo_inverse(&effectiveness, &Vector3::new(0.1, 0.1, 0.2), &limits);
    assert_eq!(command, Err(ControlError::InvalidParameter));
}

#[test]
fn weighted_least_squares_still_allocates_the_axis_that_is_left() {
    let roll_only = Matrix2x4::new(1.0, 0.5, -0.5, -1.0, 0.0, 0.0, 0.0, 0.0);
    let demand = Vector2::new(1.0, 0.0);
    let limits = [OutputLimits::symmetric(1.0).unwrap(); 4];
    assert_eq!(
        redistributed_pseudo_inverse(&roll_only, &demand, &limits),
        Err(ControlError::InvalidParameter)
    );
    let config = WlsConfig {
        virtual_weights: Vector2::new(1.0, 1.0),
        actuator_weights: Vector4::repeat(1.0),
        preferred: Vector4::zeros(),
        priority: 1.0e6,
    };
    let command = weighted_least_squares(&config, &roll_only, &demand, &limits).unwrap();
    assert!((command - Vector4::new(0.4, 0.2, -0.2, -0.4)).abs().max() < 1e-5);
}

#[test]
fn running_out_of_free_actuators_still_gives_the_clamped_commands() {
    let effectiveness = nalgebra::Matrix1x2::new(1.0, 2.0);
    let limits = [OutputLimits::symmetric(1.0).unwrap(); 2];
    let command = redistributed_pseudo_inverse(&effectiveness, &Vector1::new(10.0), &limits);
    assert_eq!(command, Ok(Vector2::new(1.0, 1.0)));
}
