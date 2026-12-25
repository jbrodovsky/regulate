//! Regression tests for <https://github.com/jbrodovsky/regulate/issues/113>.
#![cfg(any(feature = "std", feature = "libm"))]

use nalgebra::{Matrix1, Matrix2, Matrix3, Vector2};
use proptest::prelude::*;
use regulate::geometric::{AttitudeController, AttitudeGains};
use regulate::linear::{DiscreteStateSpace, Lqi, lqr_gain, solve_dare};
use regulate::{ControlError, OutputLimits};

/// The powers of two that keep the weights of these tests inside the normal range of `f32`.
const EXPONENTS: core::ops::Range<i32> = -80..80;

proptest! {
    /// Only the ratio of $Q$ to $R$ matters. Powers of two scale without rounding.
    #[test]
    fn scaling_both_weights_does_not_change_the_gain(
        pole in 0.1_f32..1.2,
        input in 1e-3_f32..1.0,
        ratio in 0.01_f32..100.0,
        exponent in EXPONENTS,
    ) {
        let (a, b) = (Matrix1::new(pole), Matrix1::new(input));
        let scale = 2.0_f32.powi(exponent);
        let expected = lqr_gain(&a, &b, &Matrix1::new(ratio), &Matrix1::new(1.0))?;
        let gain = lqr_gain(&a, &b, &Matrix1::new(ratio * scale), &Matrix1::new(scale))?;
        prop_assert!((gain[0] / expected[0] - 1.0).abs() < 1e-4, "{} vs {}", gain[0], expected[0]);
    }
}

#[test]
fn a_heavily_weighted_state_does_not_hide_the_error_of_another() {
    // Two independent plants. The first settles fast and has a solution 1e8 times larger.
    let a = Matrix2::from_diagonal(&Vector2::new(0.1_f32, 0.84));
    let b = Matrix2::identity() * 1e-3;
    let weights = Matrix2::from_diagonal(&Vector2::new(1e8, 1.0));
    let together = lqr_gain(&a, &b, &weights, &weights).unwrap();
    let alone = lqr_gain(
        &Matrix1::new(0.84),
        &Matrix1::new(1e-3),
        &Matrix1::new(1.0),
        &Matrix1::new(1.0),
    )
    .unwrap();
    assert!(
        (together[(1, 1)] / alone[0] - 1.0).abs() < 1e-5,
        "{} vs {}",
        together[(1, 1)],
        alone[0]
    );
}

#[test]
fn lqi_gains_do_not_depend_on_the_scale_of_the_weights() {
    let plant = DiscreteStateSpace::new(
        Matrix1::new(0.84_f32),
        Matrix1::new(1e-3),
        Matrix1::new(1.0),
        Matrix1::new(0.0),
        0.01,
    )
    .unwrap();
    let design = |ratio: f32, scale: f32| {
        let state_cost = Matrix1::new(ratio * scale);
        let input_cost = Matrix1::new(scale);
        let limits = [OutputLimits::symmetric(10.0).unwrap()];
        Lqi::new(&plant, &state_cost, &state_cost, &input_cost, limits).unwrap()
    };
    for exponent in -10..20 {
        let ratio = 2.0_f32.powi(exponent);
        let (expected, small) = (design(ratio, 1.0), design(ratio, 2.0_f32.powi(-60)));
        assert!((small.state_gain()[0] / expected.state_gain()[0] - 1.0).abs() < 1e-4);
        assert!((small.integral_gain()[0] / expected.integral_gain()[0] - 1.0).abs() < 1e-4);
    }
}

#[test]
fn a_small_asymmetric_matrix_is_rejected() {
    // The inertia of a palm-sized quadrotor, in kg m^2, with one product of inertia left out.
    let inertia = Matrix3::new(1.4e-5_f32, 4e-7, 0.0, 0.0, 1.4e-5, 0.0, 0.0, 0.0, 2.2e-5);
    let gains = AttitudeGains {
        attitude: 1.0,
        rate: 1.0,
    };
    let limits = [OutputLimits::symmetric(1.0).unwrap(); 3];
    let controller = AttitudeController::new(gains, inertia, limits);
    assert_eq!(controller.map(|_| ()), Err(ControlError::InvalidParameter));

    let symmetric = (inertia + inertia.transpose()) * 0.5;
    assert!(AttitudeController::new(gains, symmetric, limits).is_ok());
}

#[test]
fn a_zero_state_cost_is_symmetric() {
    let zero = Matrix2::<f32>::zeros();
    let solution = solve_dare(
        &(Matrix2::identity() * 0.5),
        &Matrix2::identity(),
        &zero,
        &Matrix2::identity(),
    );
    assert_eq!(solution, Ok(zero));
}
