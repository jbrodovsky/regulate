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

#[cfg(any(feature = "std", feature = "libm"))]
#[test]
fn geometric_gains_and_references_round_trip() {
    use nalgebra::{UnitQuaternion, Vector3};
    use regulate::geometric::{
        AttitudeGains, AttitudeReference, PositionGains, TranslationReference, TranslationState, VectorDerivatives,
        Wrench,
    };

    let gains = AttitudeGains {
        attitude: 0.5,
        rate: 0.2,
    };
    let text = serde_json::to_string(&gains).unwrap();
    assert_eq!(text, r#"{"attitude":0.5,"rate":0.2}"#);
    assert_eq!(serde_json::from_str::<AttitudeGains<f64>>(&text).unwrap(), gains);

    let gains = PositionGains {
        position: 2.0_f32,
        velocity: 4.0,
    };
    let text = serde_json::to_string(&gains).unwrap();
    assert_eq!(serde_json::from_str::<PositionGains<f32>>(&text).unwrap(), gains);

    let reference = AttitudeReference {
        attitude: UnitQuaternion::from_scaled_axis(Vector3::new(0.1, -0.2, 0.3)),
        angular_velocity: Vector3::new(0.0, 0.5, 0.0),
        angular_acceleration: Vector3::zeros(),
    };
    let text = serde_json::to_string(&reference).unwrap();
    let loaded = serde_json::from_str::<AttitudeReference<f64>>(&text).unwrap();
    assert!(loaded.attitude.angle_to(&reference.attitude) < 1e-12);
    assert_eq!(loaded.angular_velocity, reference.angular_velocity);
    assert_eq!(loaded.angular_acceleration, reference.angular_acceleration);

    let wrench = Wrench {
        force: Vector3::new(0.0, 0.0, 9.81),
        torque: Vector3::new(0.1, 0.0, -0.1),
    };
    let text = serde_json::to_string(&wrench).unwrap();
    assert_eq!(serde_json::from_str::<Wrench<f64>>(&text).unwrap(), wrench);

    let reference = TranslationReference {
        position: Vector3::new(1.0, 2.0, 3.0),
        velocity: Vector3::new(0.0, 0.5, 0.0),
        acceleration: Vector3::new(-0.1, 0.0, 0.0),
    };
    let text = serde_json::to_string(&reference).unwrap();
    assert_eq!(
        serde_json::from_str::<TranslationReference<f64>>(&text).unwrap(),
        reference
    );

    let state = TranslationState {
        position: Vector3::new(0.5_f32, 0.0, 3.0),
        velocity: Vector3::new(0.0, 0.0, -0.2),
    };
    let text = serde_json::to_string(&state).unwrap();
    assert_eq!(serde_json::from_str::<TranslationState<f32>>(&text).unwrap(), state);

    let force = VectorDerivatives {
        value: Vector3::new(0.0, 3.0, 14.7),
        rate: Vector3::new(0.0, 0.0, 0.1),
        acceleration: Vector3::new(-3.0, 0.0, 0.0),
    };
    let text = serde_json::to_string(&force).unwrap();
    assert_eq!(serde_json::from_str::<VectorDerivatives<f64>>(&text).unwrap(), force);
}

#[test]
fn invalid_files_are_rejected_by_the_constructors() {
    let inverted = r#"{"lower":2.0,"upper":-1.0}"#;
    assert!(serde_json::from_str::<OutputLimits<f64>>(inverted).is_err());
    let missing = r#"{"proportional":2.0,"integral":0.5}"#;
    assert!(serde_json::from_str::<Gains<f64>>(missing).is_err());
}

#[cfg(any(feature = "std", feature = "libm"))]
#[test]
fn reference_gains_round_trip() {
    use nalgebra::{Matrix1, Vector2};
    use regulate::linear::ReferenceGains;

    let gains = ReferenceGains {
        state: Vector2::new(1.0, 0.0),
        input: Matrix1::new(4.0),
    };
    let text = serde_json::to_string(&gains).unwrap();
    assert_eq!(serde_json::from_str::<ReferenceGains<f64, 2, 1>>(&text).unwrap(), gains);
}

/// Regression test for <https://github.com/jbrodovsky/regulate/issues/97>.
#[cfg(any(feature = "std", feature = "libm"))]
#[test]
fn an_attitude_that_is_not_unit_length_is_rejected() {
    use regulate::geometric::{AttitudeReference, AttitudeState};

    for quaternion in ["[0.0,0.0,0.0,0.0]", "[10.0,0.0,0.0,0.0]", "[0.0,0.0,0.0,0.5]"] {
        let state = format!(r#"{{"attitude":{quaternion},"angular_velocity":[0.0,0.0,0.0]}}"#);
        assert!(
            serde_json::from_str::<AttitudeState<f64>>(&state).is_err(),
            "{quaternion}"
        );
        let reference = format!(
            r#"{{"attitude":{quaternion},"angular_velocity":[0.0,0.0,0.0],"angular_acceleration":[0.0,0.0,0.0]}}"#
        );
        assert!(serde_json::from_str::<AttitudeReference<f64>>(&reference).is_err());
        let pose = format!(r#"{{"position":[0.0,0.0,0.0],"velocity":[0.0,0.0,0.0],"attitude":{state}}}"#);
        assert!(serde_json::from_str::<regulate::geometric::PoseState<f64>>(&pose).is_err());
    }
    let level = r#"{"attitude":[0.0,0.0,0.0,1.0],"angular_velocity":[0.0,0.0,0.0]}"#;
    assert!(serde_json::from_str::<AttitudeState<f64>>(level).is_ok());
}
