//! Regression test for <https://github.com/jbrodovsky/regulate/issues/97>.
#![cfg(any(feature = "std", feature = "libm"))]

use nalgebra::{Matrix3, Quaternion, UnitQuaternion, Vector3};
use regulate::geometric::{AttitudeController, AttitudeGains, AttitudeReference, AttitudeState};
use regulate::{ControlError, Controller, OutputLimits};

#[test]
fn a_controller_rejects_an_attitude_that_is_not_unit_length() {
    let gains = AttitudeGains {
        attitude: 1.0,
        rate: 0.5,
    };
    let limits = [OutputLimits::symmetric(1.0).unwrap(); 3];
    let mut controller = AttitudeController::new(gains, Matrix3::identity(), limits).unwrap();
    let reference = AttitudeReference::constant(UnitQuaternion::identity());
    for real_part in [0.0_f64, 10.0] {
        let state = AttitudeState {
            attitude: UnitQuaternion::new_unchecked(Quaternion::new(real_part, 0.0, 0.0, 0.0)),
            angular_velocity: Vector3::zeros(),
        };
        let torque = controller.update(&reference, &state, 0.01);
        assert_eq!(torque, Err(ControlError::InvalidParameter));
    }
}
