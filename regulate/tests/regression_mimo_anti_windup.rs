//! Regression tests for <https://github.com/jbrodovsky/regulate/issues/94>.
#![cfg(any(feature = "std", feature = "libm"))]

use nalgebra::{Matrix1, Matrix2, Vector1, Vector2};
use regulate::linear::{DiscreteStateSpace, Lqi};
use regulate::{ControlError, Controller, OutputLimits};

#[test]
fn a_saturated_channel_does_not_wind_up_while_another_is_active() {
    let plant = DiscreteStateSpace::new(
        Matrix2::new(0.9, 0.0, 0.0, 0.9),
        Matrix2::new(0.1, 0.0, 0.0, 0.1),
        Matrix2::identity(),
        Matrix2::zeros(),
        0.1,
    )
    .unwrap();
    let mut controller = Lqi::new(
        &plant,
        &Matrix2::identity(),
        &Matrix2::new(0.1, 0.0, 0.0, 0.1),
        &Matrix2::identity(),
        [OutputLimits::symmetric(1.0).unwrap(); 2],
    )
    .unwrap();
    let mut state = Vector2::zeros();
    for step in 0..5_000 {
        let moving = 0.5 * (0.005 * f64::from(step)).sin();
        let command = controller.update(&Vector2::new(10.0, moving), &state, 0.1).unwrap();
        state = plant.next_state(&state, &command).unwrap();
    }
    assert!(controller.integral().x.abs() < 100.0, "{}", controller.integral().x);

    // Back to a reachable setpoint, the channel must leave its limit and settle.
    for _ in 0..5_000 {
        let command = controller.update(&Vector2::new(0.5, 0.0), &state, 0.1).unwrap();
        state = plant.next_state(&state, &command).unwrap();
    }
    assert!((state.x - 0.5).abs() < 1e-3, "{}", state.x);
}

#[test]
fn an_overflowing_error_is_reported_while_saturated() {
    let plant = DiscreteStateSpace::new(
        Matrix1::new(0.0),
        Matrix1::new(1.0),
        Matrix1::new(1.0),
        Matrix1::new(0.0),
        0.1,
    )
    .unwrap();
    let mut controller = Lqi::new(
        &plant,
        &Matrix1::new(1.0),
        &Matrix1::new(1.0),
        &Matrix1::new(1.0),
        [OutputLimits::symmetric(1.0).unwrap()],
    )
    .unwrap();
    controller
        .update(&Vector1::new(100.0), &Vector1::new(0.0), 0.1)
        .unwrap();
    let command = controller.update(&Vector1::new(1e308), &Vector1::new(-1e308), 0.1);
    assert_eq!(command, Err(ControlError::NonFinite));
}
