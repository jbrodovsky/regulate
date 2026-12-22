//! Desktop timing of one controller update, with criterion. Run with `cargo bench -p regulate`.
//!
//! Each benchmark measures a single `update` (or allocation) on warm state, the cost a control
//! loop pays per step. `regulate-examples/benchmarks` counts instructions for the same cases on a
//! Cortex-M4F (docs/benchmarks.md).

use std::hint::black_box;

use criterion::Criterion;
use nalgebra::{
    Matrix2, Matrix2x4, Matrix2x6, Matrix3, Matrix4, Matrix4x2, UnitQuaternion, Vector2, Vector3, Vector4, Vector6,
};
use regulate::allocation::{WlsConfig, redistributed_pseudo_inverse, weighted_least_squares};
use regulate::compensator::{FilteredDerivative, LeadLag, LowPass, SecondOrderLowPass};
use regulate::geometric::{
    AttitudeController, AttitudeGains, AttitudeReference, AttitudeState, PoseController, PoseReference, PoseState,
    PositionGains,
};
use regulate::limits::RateLimiter;
use regulate::linear::{DiscreteStateSpace, StateFeedback, lqr_gain};
use regulate::nonlinear::{Indi, IndiMeasurement, PhaseState, SlidingMode, SlidingModeConfig};
use regulate::pid::{AntiWindup, Gains, Pid};
use regulate::{ControlError, Controller, OutputLimits};

/// PID with derivative filter, rate limit and back-calculation anti-windup.
fn pid(criterion: &mut Criterion) -> Result<(), ControlError> {
    let gains = Gains::parallel(2.0, 0.5, 0.1)?;
    let mut controller = black_box(
        Pid::builder(gains, OutputLimits::symmetric(10.0)?)
            .derivative_filter(0.01)
            .rate_limit(100.0)
            .anti_windup(AntiWindup::BackCalculation { tracking_time: 0.1 })
            .build()?,
    );
    criterion.bench_function("pid_update_f64", |bencher| {
        bencher.iter(|| controller.update(black_box(&1.0), black_box(&0.9), black_box(0.001)));
    });
    Ok(())
}

/// Filters at a fixed step (coefficients cached).
fn filters(criterion: &mut Criterion) -> Result<(), ControlError> {
    let mut compensator = black_box(LeadLag::new(2.0, 5.0, 50.0)?);
    criterion.bench_function("lead_lag_update_f64", |bencher| {
        bencher.iter(|| compensator.update(black_box(0.3), black_box(0.001)));
    });
    let mut low_pass = black_box(LowPass::new(50.0)?);
    criterion.bench_function("low_pass_update_f64", |bencher| {
        bencher.iter(|| low_pass.update(black_box(0.3), black_box(0.001)));
    });
    let mut second_order = black_box(SecondOrderLowPass::new(50.0, 0.7)?);
    criterion.bench_function("second_order_low_pass_update_f64", |bencher| {
        bencher.iter(|| second_order.update(black_box(0.3), black_box(0.001)));
    });
    let mut derivative = black_box(FilteredDerivative::new(50.0)?);
    criterion.bench_function("filtered_derivative_update_f64", |bencher| {
        bencher.iter(|| derivative.update(black_box(0.3), black_box(0.001)));
    });
    let mut ramp = black_box(RateLimiter::new(1e-6)?); // slow enough to keep ramping
    criterion.bench_function("rate_limiter_update_f64", |bencher| {
        bencher.iter(|| ramp.update(black_box(1.0), black_box(0.001)));
    });
    Ok(())
}

/// Saturated full-state feedback, 4 states and 2 inputs, alone and with reference feedforward.
fn state_feedback(criterion: &mut Criterion) -> Result<(), ControlError> {
    let a = Matrix4::new(
        1.0, 0.01, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.01, 0.0, 0.0, 0.0, 1.0,
    );
    let b = Matrix4x2::new(0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.0, 0.01);
    let gain = lqr_gain(&a, &b, &Matrix4::identity(), &Matrix2::identity())?;
    let mut controller = black_box(StateFeedback::new(gain, [OutputLimits::symmetric(1.0)?; 2])?);
    let reference = Vector4::zeros();
    let state = Vector4::new(0.1, 0.0, -0.1, 0.0);
    criterion.bench_function("state_feedback_4x2_update_f64", |bencher| {
        bencher.iter(|| controller.update(black_box(&reference), black_box(&state), black_box(0.01)));
    });
    let positions = Matrix2x4::new(1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0);
    let gains = black_box(DiscreteStateSpace::new(a, b, positions, Matrix2::zeros(), 0.01)?.reference_gains()?);
    let setpoint = Vector2::new(0.2, -0.2);
    criterion.bench_function("reference_feedforward_4x2_update_f64", |bencher| {
        bencher.iter(|| {
            let (reference, feedforward) = gains.equilibrium(black_box(&setpoint));
            controller.update_with_feedforward(&reference, black_box(&state), &feedforward, black_box(0.01))
        });
    });
    Ok(())
}

/// Sliding mode control inside the boundary layer.
fn sliding_mode(criterion: &mut Criterion) -> Result<(), ControlError> {
    let config = SlidingModeConfig {
        surface_slope: 2.0,
        switching_gain: 1.0,
        boundary_layer: 0.1,
    };
    let mut controller = black_box(SlidingMode::new(config, OutputLimits::symmetric(10.0)?)?);
    let target = PhaseState { value: 0.0, rate: 0.0 };
    let state = PhaseState {
        value: 0.02,
        rate: 0.02,
    };
    criterion.bench_function("sliding_mode_update_f64", |bencher| {
        bencher.iter(|| controller.update(black_box(&target), black_box(&state), black_box(0.01)));
    });
    Ok(())
}

/// INDI on 3 axes with 3 actuators (the inverse of $G$ is cached at construction).
fn indi(criterion: &mut Criterion) -> Result<(), ControlError> {
    let effectiveness = Matrix3::new(2.0, 0.1, 0.0, 0.0, 1.5, 0.2, 0.1, 0.0, 1.0);
    let mut controller = black_box(Indi::new(effectiveness, [OutputLimits::symmetric(1.0)?; 3])?);
    let pseudo_control = Vector3::new(0.3, -0.1, 0.2);
    let measured = IndiMeasurement {
        acceleration: Vector3::new(0.1, 0.0, -0.1),
        actuator: Vector3::new(0.2, 0.1, 0.0),
    };
    criterion.bench_function("indi_3x3_update_f64", |bencher| {
        bencher.iter(|| controller.update(black_box(&pseudo_control), black_box(&measured), black_box(0.01)));
    });
    Ok(())
}

/// Geometric attitude tracking on SO(3), and pose tracking on SE(3) around it.
fn geometric(criterion: &mut Criterion) -> Result<(), ControlError> {
    let inertia = Matrix3::from_diagonal(&Vector3::new(0.02, 0.02, 0.04));
    let gains = AttitudeGains {
        attitude: 0.5,
        rate: 0.2,
    };
    let mut attitude = black_box(AttitudeController::new(
        gains,
        inertia,
        [OutputLimits::symmetric(1.0)?; 3],
    )?);
    let reference = AttitudeReference {
        attitude: UnitQuaternion::from_euler_angles(0.1, -0.2, 0.3),
        angular_velocity: Vector3::new(0.0, 0.5, 0.0),
        angular_acceleration: Vector3::new(0.1, 0.0, 0.0),
    };
    let state = AttitudeState {
        attitude: UnitQuaternion::from_euler_angles(0.0, 0.1, 0.2),
        angular_velocity: Vector3::new(0.1, 0.0, -0.1),
    };
    criterion.bench_function("attitude_update_f64", |bencher| {
        bencher.iter(|| attitude.update(black_box(&reference), black_box(&state), black_box(0.01)));
    });

    let position_gains = PositionGains {
        position: 2.0,
        velocity: 4.0,
    };
    let gravity = Vector3::new(0.0, 0.0, -9.81);
    let mut pose = black_box(PoseController::new(
        position_gains,
        2.0,
        gravity,
        [OutputLimits::symmetric(40.0)?; 3],
        attitude,
    )?);
    let pose_reference = PoseReference {
        position: Vector3::new(1.0, 0.0, 10.0),
        velocity: Vector3::new(0.5, 0.0, 0.0),
        acceleration: Vector3::zeros(),
        attitude: reference,
    };
    let pose_state = PoseState {
        position: Vector3::new(0.9, 0.1, 9.8),
        velocity: Vector3::new(0.4, 0.0, 0.1),
        attitude: state,
    };
    criterion.bench_function("pose_update_f64", |bencher| {
        bencher.iter(|| pose.update(black_box(&pose_reference), black_box(&pose_state), black_box(0.01)));
    });
    Ok(())
}

/// Control allocation, 2 virtual axes and 6 actuators, with saturation active.
fn allocation(criterion: &mut Criterion) -> Result<(), ControlError> {
    let effectiveness = Matrix2x6::new(1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, -1.0, 0.5, -0.5, 0.0, 0.0);
    let limits = black_box([OutputLimits::symmetric(0.3)?; 6]);
    let desired = Vector2::new(1.5, 0.4);
    let config = black_box(WlsConfig {
        virtual_weights: Vector2::new(1.0, 1.0),
        actuator_weights: Vector6::repeat(1.0),
        preferred: Vector6::zeros(),
        priority: 1.0e4,
    });
    criterion.bench_function("redistributed_pinv_2x6_f64", |bencher| {
        bencher.iter(|| redistributed_pseudo_inverse(black_box(&effectiveness), black_box(&desired), &limits));
    });
    criterion.bench_function("wls_2x6_f64", |bencher| {
        bencher.iter(|| weighted_least_squares(&config, black_box(&effectiveness), black_box(&desired), &limits));
    });
    Ok(())
}

/// Runs every benchmark; a setup error is a bug in the benchmark and fails the run.
fn main() -> Result<(), ControlError> {
    let mut criterion = Criterion::default().configure_from_args();
    pid(&mut criterion)?;
    filters(&mut criterion)?;
    state_feedback(&mut criterion)?;
    sliding_mode(&mut criterion)?;
    indi(&mut criterion)?;
    geometric(&mut criterion)?;
    allocation(&mut criterion)?;
    criterion.final_summary();
    drop(criterion);
    Ok(())
}
