//! Property-based safety suite for [`regulate::pid::Pid`].
//!
//! Checks the contract from the README over random gains, limits, settings and input
//! sequences: every `Ok` command is finite and inside the output limits (and the rate limit),
//! an `Err` leaves the controller bit-identical, and the integrator does not wind up while the
//! output is saturated.

use proptest::prelude::*;
use regulate::pid::{AntiWindup, Gains, Pid};
use regulate::{ControlError, Controller, OutputLimits};

/// One update's inputs: setpoint, measurement and time step.
type Step = (f64, f64, f64);

/// One update's inputs with feedforward: setpoint, measurement, feedforward and time step.
type FeedforwardStep = (f64, f64, f64, f64);

fn gains() -> impl Strategy<Value = Gains<f64>> {
    (-50.0..50.0, -50.0..50.0, -5.0..5.0).prop_filter_map("finite gains", |(proportional, integral, derivative)| {
        Gains::parallel(proportional, integral, derivative).ok()
    })
}

fn limits() -> impl Strategy<Value = OutputLimits<f64>> {
    (-100.0..100.0, 1e-3..200.0).prop_filter_map("ordered limits", |(lower, width): (f64, f64)| {
        OutputLimits::new(lower, lower + width).ok()
    })
}

fn anti_windup() -> impl Strategy<Value = AntiWindup<f64>> {
    prop_oneof![
        Just(AntiWindup::Clamping),
        (1e-3..10.0).prop_map(|tracking_time| AntiWindup::BackCalculation { tracking_time }),
    ]
}

fn controller() -> impl Strategy<Value = Pid<f64>> {
    (
        gains(),
        limits(),
        0.0..1.0,
        proptest::option::of(1e-2..1e3),
        anti_windup(),
    )
        .prop_filter_map("valid settings", |(gains, limits, filter, rate, scheme)| {
            let builder = Pid::builder(gains, limits)
                .derivative_filter(filter)
                .anti_windup(scheme);
            rate.map_or(builder, |max_rate| builder.rate_limit(max_rate))
                .build()
                .ok()
        })
}

fn steps() -> impl Strategy<Value = Vec<Step>> {
    proptest::collection::vec((-1e3..1e3, -1e3..1e3, 1e-4..1.0), 1..200)
}

fn feedforward_steps() -> impl Strategy<Value = Vec<FeedforwardStep>> {
    proptest::collection::vec((-1e3..1e3, -1e3..1e3, -1e3..1e3, 1e-4..1.0), 1..200)
}

fn non_finite() -> impl Strategy<Value = f64> + Clone {
    prop_oneof![Just(f64::NAN), Just(f64::INFINITY), Just(f64::NEG_INFINITY)]
}

/// A value an update must reject: NaN, an infinity, or a non-positive time step.
fn invalid_step() -> impl Strategy<Value = (Step, ControlError)> {
    let bad = non_finite();
    prop_oneof![
        bad.clone()
            .prop_map(|value| ((value, 0.0, 0.1), ControlError::NonFinite)),
        bad.clone()
            .prop_map(|value| ((0.0, value, 0.1), ControlError::NonFinite)),
        bad.prop_map(|value| ((0.0, 0.0, value), ControlError::NonFinite)),
        (-1.0..=0.0).prop_map(|time_step| ((0.0, 0.0, time_step), ControlError::InvalidParameter)),
    ]
}

proptest! {
    #[test]
    fn outputs_are_finite_and_bounded(mut pid in controller(), steps in steps()) {
        let limits = pid.limits();
        let mut previous: Option<f64> = None;
        for (setpoint, measurement, time_step) in steps {
            let command = pid.update(&setpoint, &measurement, time_step)?;
            prop_assert!(command.is_finite());
            prop_assert!(limits.contains(command));
            if let (Some(max_rate), Some(previous)) = (pid.rate_limit(), previous) {
                let tolerance = 1e-9 * (1.0 + previous.abs());
                prop_assert!((command - previous).abs() <= max_rate * time_step + tolerance);
            }
            previous = Some(command);
        }
    }

    #[test]
    fn outputs_with_feedforward_are_finite_and_bounded(mut pid in controller(), steps in feedforward_steps()) {
        let limits = pid.limits();
        let mut previous: Option<f64> = None;
        for (setpoint, measurement, feedforward, time_step) in steps {
            let command = pid.update_with_feedforward(setpoint, measurement, feedforward, time_step)?;
            prop_assert!(command.is_finite());
            prop_assert!(limits.contains(command));
            if let (Some(max_rate), Some(previous)) = (pid.rate_limit(), previous) {
                let tolerance = 1e-9 * (1.0 + previous.abs());
                prop_assert!((command - previous).abs() <= max_rate * time_step + tolerance);
            }
            previous = Some(command);
        }
    }

    #[test]
    fn non_finite_feedforward_leaves_the_controller_unchanged(
        mut pid in controller(),
        warm_up in steps(),
        feedforward in non_finite(),
    ) {
        for (setpoint, measurement, time_step) in warm_up {
            pid.update(&setpoint, &measurement, time_step)?;
        }
        let before = pid;
        prop_assert_eq!(
            pid.update_with_feedforward(0.0, 0.0, feedforward, 0.1),
            Err(ControlError::NonFinite)
        );
        prop_assert_eq!(
            pid.track_with_feedforward(0.0, 0.0, feedforward, 0.0, 0.1),
            Err(ControlError::NonFinite)
        );
        prop_assert_eq!(pid, before);
    }

    #[test]
    fn errors_leave_the_controller_unchanged(
        mut pid in controller(),
        warm_up in steps(),
        (invalid, expected) in invalid_step(),
    ) {
        for (setpoint, measurement, time_step) in warm_up {
            pid.update(&setpoint, &measurement, time_step)?;
        }
        let before = pid;
        let (setpoint, measurement, time_step) = invalid;
        prop_assert_eq!(pid.update(&setpoint, &measurement, time_step), Err(expected));
        prop_assert_eq!(pid.track(setpoint, measurement, 0.0, time_step), Err(expected));
        prop_assert_eq!(pid, before);
    }

    /// Under clamping, extra saturated steps leave the controller exactly where the first one
    /// did: the integrator holds instead of winding up.
    #[test]
    fn clamping_does_not_wind_up(
        proportional in 0.1..10.0,
        integral in 0.1..10.0,
        error in 0.1..10.0,
        headroom in 0.01..0.99,
        time_step in 1e-3..0.1,
        extra_steps in 1_usize..500,
    ) {
        let gains = Gains::parallel(proportional, integral, 0.0)?;
        // The upper limit sits below k_p e, so every step saturates high.
        let limits = OutputLimits::new(-1e3, headroom * proportional * error)?;
        let mut pid: Pid<f64> = Pid::new(gains, limits);
        pid.update(&error, &0.0, time_step)?;
        let after_first = pid;
        for _ in 0..extra_steps {
            let command = pid.update(&error, &0.0, time_step)?;
            prop_assert_eq!(command.to_bits(), limits.upper().to_bits());
        }
        prop_assert_eq!(pid, after_first);
    }
}
