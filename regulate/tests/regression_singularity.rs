//! Regression tests for <https://github.com/jbrodovsky/regulate/issues/96>.
#![cfg(any(feature = "std", feature = "libm"))]

use nalgebra::{Complex, Matrix1, Matrix2, Matrix2x3, Matrix3, Matrix3x2, UnitQuaternion, Vector1, Vector2, Vector3};
use regulate::allocation::pseudo_inverse;
use regulate::linear::ackermann_gain;
use regulate::nonlinear::Indi;
use regulate::{ControlError, OutputLimits};

fn planar_rotation() -> Matrix2<f64> {
    let (sine, cosine) = 0.7_f64.sin_cos();
    Matrix2::new(cosine, -sine, sine, cosine)
}

fn spatial_rotation() -> Matrix3<f64> {
    UnitQuaternion::from_scaled_axis(Vector3::new(0.4, -0.7, 1.1))
        .to_rotation_matrix()
        .into_inner()
}

#[test]
fn ackermann_rejects_rotated_uncontrollable_systems() {
    let rotation = spatial_rotation();
    let poles = [Complex::new(0.5, 0.0); 3];
    for (diagonal, input) in [
        (Vector3::new(1.0, 2.0, 3.0), rotation * Vector3::new(1.0, 1.0, 0.0)),
        (Vector3::new(1.0, 1.0, 2.0), Vector3::new(1.0, 2.0, 3.0)),
    ] {
        let state = rotation * Matrix3::from_diagonal(&diagonal) * rotation.transpose();
        let gain = ackermann_gain(&state, &input, &poles);
        assert_eq!(gain, Err(ControlError::InvalidParameter));
    }
}

#[test]
fn ackermann_rejects_poles_without_their_conjugates() {
    let state = Matrix2::new(0.0_f64, 1.0, 0.0, 0.0);
    let input = Vector2::new(0.0, 1.0);
    for poles in [
        [Complex::new(1e9, 0.0), Complex::new(1e9, 1.0)],
        [Complex::new(0.0, 1e-9), Complex::new(0.0, 0.0)],
    ] {
        let gain = ackermann_gain(&state, &input, &poles);
        assert_eq!(gain, Err(ControlError::InvalidParameter));
    }
    let gain = ackermann_gain(
        &Matrix2::new(0.0_f32, 1.0, 0.0, 0.0),
        &Vector2::new(0.0, 1.0),
        &[Complex::new(1.0, 0.0), Complex::new(1.0, 1e-4)],
    );
    assert_eq!(gain, Err(ControlError::InvalidParameter));
    // The modulus of this pole overflows, so a tolerance taken from it would call the pole real.
    let huge = [Complex::new(1.7e308, 1.7e308)];
    let gain = ackermann_gain(&Matrix1::new(0.0_f64), &Vector1::new(1.0), &huge);
    assert_eq!(gain, Err(ControlError::InvalidParameter));
    let pair = [Complex::new(0.5, 0.2), Complex::new(0.5, -0.2)];
    assert!(ackermann_gain(&state, &input, &pair).is_ok());
}

#[test]
fn pseudo_inverse_rejects_rank_deficient_matrices() {
    let rank_one = planar_rotation() * Matrix2x3::new(1.0, 2.0, 3.0, 0.0, 0.0, 0.0);
    let command = pseudo_inverse(&rank_one, &Vector2::new(1.0, 1.0));
    assert_eq!(command, Err(ControlError::InvalidParameter));

    let overdetermined = spatial_rotation() * Matrix3x2::new(1.0, 0.0, 0.0, 1.0, 0.0, 0.0);
    let command = pseudo_inverse(&overdetermined, &Vector3::new(1.0, 2.0, 3.0));
    assert_eq!(command, Err(ControlError::InvalidParameter));
}

#[test]
fn indi_rejects_a_rotated_singular_effectiveness() {
    let rotation = planar_rotation();
    let singular = rotation * Matrix2::new(1.0, 0.0, 0.0, 0.0) * rotation.transpose();
    let limits = [OutputLimits::symmetric(1.0).unwrap(); 2];
    let controller = Indi::new(singular, limits);
    assert_eq!(controller.map(|_| ()), Err(ControlError::InvalidParameter));
}

#[test]
fn a_gram_matrix_that_overflows_is_rejected() {
    let command = pseudo_inverse(&nalgebra::Matrix1::new(1e200), &nalgebra::Vector1::new(1e200));
    assert_eq!(command, Err(ControlError::InvalidParameter));
}
