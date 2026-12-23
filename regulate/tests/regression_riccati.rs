//! Regression tests for <https://github.com/jbrodovsky/regulate/issues/95>.
#![cfg(any(feature = "std", feature = "libm"))]

use nalgebra::{Matrix1, Matrix2, Matrix2x1, Matrix3};
use regulate::geometric::{AttitudeController, AttitudeGains};
use regulate::linear::{DiscreteStateSpace, Lqi, lqr_gain, solve_dare};
use regulate::{ControlError, OutputLimits};

#[test]
fn an_unweighted_unstable_mode_is_not_given_a_zero_gain() {
    for input in [1.0, 0.0] {
        let solution = solve_dare(
            &Matrix1::new(2.0),
            &Matrix1::new(input),
            &Matrix1::new(0.0),
            &Matrix1::new(1.0),
        );
        assert_eq!(solution, Err(ControlError::NotConverged));
    }
    let gain = lqr_gain(
        &Matrix2::new(2.0, 0.0, 0.0, 0.5),
        &Matrix2x1::new(1.0, 1.0),
        &Matrix2::new(0.0, 0.0, 0.0, 1.0),
        &Matrix1::new(1.0),
    );
    assert_eq!(gain, Err(ControlError::NotConverged));

    let plant = DiscreteStateSpace::new(
        Matrix1::new(2.0),
        Matrix1::new(1.0),
        Matrix1::new(1.0),
        Matrix1::new(0.0),
        0.1,
    )
    .unwrap();
    let controller = Lqi::new(
        &plant,
        &Matrix1::new(0.0),
        &Matrix1::new(0.0),
        &Matrix1::new(1.0),
        [OutputLimits::symmetric(10.0).unwrap()],
    );
    assert!(controller.is_err());
}

#[test]
fn a_stable_plant_with_no_state_cost_still_needs_no_gain() {
    let gain = lqr_gain(
        &Matrix1::new(0.999),
        &Matrix1::new(1.0),
        &Matrix1::new(0.0),
        &Matrix1::new(1.0),
    );
    assert_eq!(gain, Ok(Matrix1::new(0.0)));
}

#[test]
fn a_huge_state_cost_gives_a_finite_solution() {
    let solution = solve_dare(
        &Matrix1::new(0.0),
        &Matrix1::new(1.0),
        &Matrix1::new(1e308),
        &Matrix1::new(1.0),
    );
    assert_eq!(solution, Ok(Matrix1::new(1e308)));
}

#[test]
fn a_huge_asymmetric_matrix_is_rejected() {
    let cost = Matrix2::new(1e308, 1e308, 0.0, 1.0);
    let solution = solve_dare(&Matrix2::zeros(), &Matrix2x1::new(0.0, 1.0), &cost, &Matrix1::new(1.0));
    assert_eq!(solution, Err(ControlError::InvalidParameter));

    let inertia = Matrix3::new(1e308, 1e308, 0.0, 0.0, 1e308, 0.0, 0.0, 0.0, 1e308);
    let controller = AttitudeController::new(
        AttitudeGains {
            attitude: 1.0,
            rate: 1.0,
        },
        inertia,
        [OutputLimits::symmetric(1.0).unwrap(); 3],
    );
    assert_eq!(controller.map(|_| ()), Err(ControlError::InvalidParameter));
}

#[test]
fn a_solution_whose_norm_overflows_is_not_reported_as_settled() {
    let a = nalgebra::Matrix2::identity() * 0.1;
    let state_cost = nalgebra::Matrix2::from_element(1e308);
    let solution = regulate::linear::solve_dare(
        &a,
        &nalgebra::Matrix2::zeros(),
        &state_cost,
        &nalgebra::Matrix2::identity(),
    );
    assert_eq!(solution, Err(regulate::ControlError::NotConverged));
}
