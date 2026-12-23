//! Regression tests for <https://github.com/jbrodovsky/regulate/issues/93>.
#![cfg(any(feature = "std", feature = "libm"))]

use nalgebra::{Matrix1, Matrix1x2, Vector1, Vector2};
use regulate::linear::StateFeedback;
use regulate::nonlinear::{PhaseState, SlidingMode, SlidingModeConfig};
use regulate::{ControlError, Controller, OutputLimits};

#[test]
fn state_feedback_reports_an_overflowed_command() {
    let limits = OutputLimits::new(-10.0, 10.0).unwrap();
    let mut two_states = StateFeedback::new(Matrix1x2::new(1.0, 1.0), [limits]).unwrap();
    let not_a_number = two_states.update(&Vector2::new(-1e308, 1e308), &Vector2::new(1e308, -1e308), 0.01);
    assert_eq!(not_a_number, Err(ControlError::NonFinite));

    let mut one_state = StateFeedback::new(Matrix1::new(1e200), [limits]).unwrap();
    let infinite = one_state.update(&Vector1::new(0.0), &Vector1::new(1e200), 0.01);
    assert_eq!(infinite, Err(ControlError::NonFinite));
}

#[test]
fn sliding_mode_reports_a_surface_that_is_not_a_number() {
    let config = SlidingModeConfig {
        surface_slope: 1.0,
        switching_gain: 5.0,
        boundary_layer: 0.1,
    };
    let mut controller = SlidingMode::new(config, OutputLimits::symmetric(10.0).unwrap()).unwrap();
    let setpoint = PhaseState {
        value: 1e308,
        rate: -1e308,
    };
    let measurement = PhaseState {
        value: -1e308,
        rate: 1e308,
    };
    let command = controller.update(&setpoint, &measurement, 0.01);
    assert_eq!(command, Err(ControlError::NonFinite));
}
