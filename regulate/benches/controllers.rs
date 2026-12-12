//! Desktop timing of one controller update, with criterion. Run with `cargo bench -p regulate`.
//!
//! Each benchmark measures a single `update` (or allocation) on warm state, the cost a control
//! loop pays per step. Embedded cycle counts are measured separately (docs/benchmarks.md).

use std::hint::black_box;

use criterion::Criterion;
use nalgebra::{Matrix2, Matrix2x6, Matrix4, Matrix4x2, Vector2, Vector4, Vector6};
use regulate::allocation::{WlsConfig, redistributed_pseudo_inverse, weighted_least_squares};
use regulate::compensator::LeadLag;
use regulate::linear::{StateFeedback, lqr_gain};
use regulate::pid::{AntiWindup, Gains, Pid};
use regulate::{ControlError, Controller, OutputLimits};

/// PID with derivative filter, rate limit and back-calculation anti-windup.
fn pid(criterion: &mut Criterion) -> Result<(), ControlError> {
    let gains = Gains::parallel(2.0, 0.5, 0.1)?;
    let mut controller = Pid::builder(gains, OutputLimits::symmetric(10.0)?)
        .derivative_filter(0.01)
        .rate_limit(100.0)
        .anti_windup(AntiWindup::BackCalculation { tracking_time: 0.1 })
        .build()?;
    criterion.bench_function("pid_update_f64", |bencher| {
        bencher.iter(|| controller.update(black_box(&1.0), black_box(&0.9), black_box(0.001)));
    });
    Ok(())
}

/// Lead-lag compensator at a fixed step (coefficients cached).
fn lead_lag(criterion: &mut Criterion) -> Result<(), ControlError> {
    let mut compensator = LeadLag::new(2.0, 5.0, 50.0)?;
    criterion.bench_function("lead_lag_update_f64", |bencher| {
        bencher.iter(|| compensator.update(black_box(0.3), black_box(0.001)));
    });
    Ok(())
}

/// Saturated full-state feedback, 4 states and 2 inputs.
fn state_feedback(criterion: &mut Criterion) -> Result<(), ControlError> {
    let a = Matrix4::new(
        1.0, 0.01, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.01, 0.0, 0.0, 0.0, 1.0,
    );
    let b = Matrix4x2::new(0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.0, 0.01);
    let gain = lqr_gain(&a, &b, &Matrix4::identity(), &Matrix2::identity())?;
    let mut controller = StateFeedback::new(gain, [OutputLimits::symmetric(1.0)?; 2])?;
    let reference = Vector4::zeros();
    let state = Vector4::new(0.1, 0.0, -0.1, 0.0);
    criterion.bench_function("state_feedback_4x2_update_f64", |bencher| {
        bencher.iter(|| controller.update(black_box(&reference), black_box(&state), black_box(0.01)));
    });
    Ok(())
}

/// Control allocation, 2 virtual axes and 6 actuators, with saturation active.
fn allocation(criterion: &mut Criterion) -> Result<(), ControlError> {
    let effectiveness = Matrix2x6::new(1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, -1.0, 0.5, -0.5, 0.0, 0.0);
    let limits = [OutputLimits::symmetric(0.3)?; 6];
    let desired = Vector2::new(1.5, 0.4);
    let config = WlsConfig {
        virtual_weights: Vector2::new(1.0, 1.0),
        actuator_weights: Vector6::repeat(1.0),
        preferred: Vector6::zeros(),
        priority: 1.0e4,
    };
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
    lead_lag(&mut criterion)?;
    state_feedback(&mut criterion)?;
    allocation(&mut criterion)?;
    criterion.final_summary();
    drop(criterion);
    Ok(())
}
