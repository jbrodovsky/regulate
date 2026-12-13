//! Property-based safety suite for [`regulate::geometric`].
//!
//! Over random gains, inertias, references and states: every `Ok` command is finite and inside
//! its limits, and the attitude error is bounded by one, since $\lVert e_R \rVert = \sin\theta$.

// The geometric module needs nalgebra's `RealField` for floats, which needs `std` or `libm`.
#![cfg(any(feature = "std", feature = "libm"))]

use nalgebra::{Matrix3, UnitQuaternion, Vector3};
use proptest::prelude::*;
use regulate::geometric::{
    AttitudeController, AttitudeGains, AttitudeReference, AttitudeState, PoseController, PoseReference, PoseState,
    PositionGains, attitude_error,
};
use regulate::{Controller, OutputLimits};

fn vector(bound: f64) -> impl Strategy<Value = Vector3<f64>> {
    (-bound..bound, -bound..bound, -bound..bound).prop_map(|(x, y, z)| Vector3::new(x, y, z))
}

fn rotation() -> impl Strategy<Value = UnitQuaternion<f64>> {
    vector(4.0).prop_map(UnitQuaternion::from_scaled_axis)
}

/// A symmetric positive definite inertia: a random rotation of positive principal moments.
fn inertia() -> impl Strategy<Value = Matrix3<f64>> {
    (rotation(), (1e-3..1.0, 1e-3..1.0, 1e-3..1.0)).prop_map(|(axes, (first, second, third))| {
        let rotation = axes.to_rotation_matrix().into_inner();
        let principal = Matrix3::from_diagonal(&Vector3::new(first, second, third));
        let inertia = rotation * principal * rotation.transpose();
        (inertia + inertia.transpose()) * 0.5
    })
}

fn attitude_controller() -> impl Strategy<Value = AttitudeController<f64>> {
    (1e-3..10.0, 1e-3..10.0, inertia(), 1e-3..10.0).prop_filter_map(
        "valid controller",
        |(attitude, rate, inertia, limit)| {
            let limits = [OutputLimits::symmetric(limit).ok()?; 3];
            AttitudeController::new(AttitudeGains { attitude, rate }, inertia, limits).ok()
        },
    )
}

fn attitude_reference() -> impl Strategy<Value = AttitudeReference<f64>> {
    (rotation(), vector(10.0), vector(100.0)).prop_map(|(attitude, angular_velocity, angular_acceleration)| {
        AttitudeReference {
            attitude,
            angular_velocity,
            angular_acceleration,
        }
    })
}

fn attitude_state() -> impl Strategy<Value = AttitudeState<f64>> {
    (rotation(), vector(10.0)).prop_map(|(attitude, angular_velocity)| AttitudeState {
        attitude,
        angular_velocity,
    })
}

proptest! {
    #[test]
    fn attitude_error_is_at_most_one(reference in rotation(), attitude in rotation()) {
        prop_assert!(attitude_error(&reference, &attitude).norm() <= 1.0 + 1e-12);
    }

    #[test]
    fn torques_are_finite_and_inside_the_limits(
        mut controller in attitude_controller(),
        reference in attitude_reference(),
        state in attitude_state(),
        time_step in 1e-4..1.0,
    ) {
        let torque = controller.update(&reference, &state, time_step)?;
        for (entry, limits) in torque.iter().zip(controller.limits().iter()) {
            prop_assert!(entry.is_finite());
            prop_assert!(limits.contains(*entry));
        }
    }

    #[test]
    fn wrenches_are_finite_and_inside_the_limits(
        attitude in attitude_controller(),
        (position, velocity, mass, force_limit) in (1e-3..100.0, 1e-3..100.0, 1e-2..100.0, 1e-2..1e3),
        gravity in vector(20.0),
        (reference_position, reference_velocity, reference_acceleration) in (vector(1e3), vector(1e2), vector(1e2)),
        reference_attitude in attitude_reference(),
        (measured_position, measured_velocity) in (vector(1e3), vector(1e2)),
        measured_attitude in attitude_state(),
    ) {
        let gains = PositionGains { position, velocity };
        let force_limits = [OutputLimits::symmetric(force_limit)?; 3];
        let mut controller = PoseController::new(gains, mass, gravity, force_limits, attitude)?;
        let reference = PoseReference {
            position: reference_position,
            velocity: reference_velocity,
            acceleration: reference_acceleration,
            attitude: reference_attitude,
        };
        let state = PoseState { position: measured_position, velocity: measured_velocity, attitude: measured_attitude };
        let wrench = controller.update(&reference, &state, 0.01)?;
        for entry in wrench.force.iter() {
            prop_assert!(entry.is_finite() && entry.abs() <= force_limit);
        }
        for (entry, limits) in wrench.torque.iter().zip(controller.attitude().limits().iter()) {
            prop_assert!(entry.is_finite() && limits.contains(*entry));
        }
    }
}
