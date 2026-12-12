//! Round trips of the `serde` feature, and rejection of invalid files.
#![cfg(feature = "serde")]

use regulate::OutputLimits;
use regulate::loops::Feedforward;
use regulate::nonlinear::{PhaseState, SlidingModeConfig};
use regulate::pid::{AntiWindup, Gains};

#[test]
fn gains_limits_and_configs_round_trip() {
    let gains = Gains::parallel(2.0, 0.5, 0.1).unwrap();
    let text = serde_json::to_string(&gains).unwrap();
    assert_eq!(text, r#"{"proportional":2.0,"integral":0.5,"derivative":0.1}"#);
    assert_eq!(serde_json::from_str::<Gains<f64>>(&text).unwrap(), gains);

    let limits = OutputLimits::new(-1.0_f32, 2.0).unwrap();
    let text = serde_json::to_string(&limits).unwrap();
    assert_eq!(serde_json::from_str::<OutputLimits<f32>>(&text).unwrap(), limits);

    let feedforward = Feedforward::new(1.0, 0.2).unwrap();
    let text = serde_json::to_string(&feedforward).unwrap();
    assert_eq!(serde_json::from_str::<Feedforward<f64>>(&text).unwrap(), feedforward);

    let scheme = AntiWindup::BackCalculation { tracking_time: 0.3 };
    let text = serde_json::to_string(&scheme).unwrap();
    assert_eq!(serde_json::from_str::<AntiWindup<f64>>(&text).unwrap(), scheme);

    let config = SlidingModeConfig {
        surface_slope: 2.0,
        switching_gain: 1.0,
        boundary_layer: 0.05,
    };
    let text = serde_json::to_string(&config).unwrap();
    assert_eq!(serde_json::from_str::<SlidingModeConfig<f64>>(&text).unwrap(), config);

    let state = PhaseState { value: 1.0, rate: -0.5 };
    let text = serde_json::to_string(&state).unwrap();
    assert_eq!(serde_json::from_str::<PhaseState<f64>>(&text).unwrap(), state);
}

#[test]
fn invalid_files_are_rejected_by_the_constructors() {
    let inverted = r#"{"lower":2.0,"upper":-1.0}"#;
    assert!(serde_json::from_str::<OutputLimits<f64>>(inverted).is_err());
    let missing = r#"{"proportional":2.0,"integral":0.5}"#;
    assert!(serde_json::from_str::<Gains<f64>>(missing).is_err());
}
