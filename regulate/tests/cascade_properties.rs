//! Property-based safety suite for [`regulate::loops::Cascade`].
//!
//! Over random direct-acting PID loops and input sequences: every `Ok` command is finite and
//! inside the inner loop's limits, the cascade is exactly the calls made by hand, an `Err`
//! leaves both loops unchanged, and the outer integrator never moves toward a limit the inner
//! loop is held at.

use proptest::prelude::*;
use regulate::limits::{Saturating, Saturation};
use regulate::loops::{Cascade, Inhibit};
use regulate::pid::{Gains, Pid};
use regulate::{ControlError, Controller, OutputLimits};

/// One update's inputs: setpoint, outer measurement, inner measurement and time step.
type Step = (f64, f64, f64, f64);

/// A direct-acting PID loop (non-negative gains), as the cascade's invariant requires.
fn controller() -> impl Strategy<Value = Pid<f64>> {
    (0.0..20.0, 0.0..20.0, 0.0..2.0, 1e-2..100.0).prop_filter_map(
        "valid loop",
        |(proportional, integral, derivative, limit): (f64, f64, f64, f64)| {
            let gains = Gains::parallel(proportional, integral, derivative).ok()?;
            Some(Pid::new(gains, OutputLimits::symmetric(limit).ok()?))
        },
    )
}

/// An outer loop whose integral can be read back: no derivative, and limits it never reaches.
fn observable_outer() -> impl Strategy<Value = Pid<f64>> {
    (0.0..20.0, 1e-2..20.0).prop_filter_map("valid loop", |(proportional, integral)| {
        let gains = Gains::parallel(proportional, integral, 0.0).ok()?;
        Some(Pid::new(gains, OutputLimits::symmetric(1e12).ok()?))
    })
}

fn steps() -> impl Strategy<Value = Vec<Step>> {
    proptest::collection::vec((-1e3..1e3, -1e3..1e3, -1e3..1e3, 1e-4..1.0), 1..200)
}

/// The outer loop's integral $I$: with no derivative and unreachable limits, a zero-error
/// update on a copy commands exactly $I$.
fn integral(outer: &Pid<f64>) -> Result<f64, ControlError> {
    let mut probe = *outer;
    probe.update(&0.0, &0.0, 1e-3)
}

proptest! {
    #[test]
    fn outputs_are_finite_and_inside_the_inner_limits(
        outer in controller(),
        inner in controller(),
        steps in steps(),
    ) {
        let mut cascade = Cascade::new(outer, inner);
        for (setpoint, outer_measurement, inner_measurement, time_step) in steps {
            let command = cascade.update(&setpoint, &(outer_measurement, inner_measurement), time_step)?;
            prop_assert!(command.is_finite());
            prop_assert!(inner.limits().contains(command));
        }
    }

    #[test]
    fn the_cascade_is_the_calls_made_by_hand(
        outer in controller(),
        inner in controller(),
        steps in steps(),
    ) {
        let mut cascade = Cascade::new(outer, inner);
        let (mut by_hand_outer, mut by_hand_inner) = (outer, inner);
        for (setpoint, outer_measurement, inner_measurement, time_step) in steps {
            let command = cascade.update(&setpoint, &(outer_measurement, inner_measurement), time_step)?;
            by_hand_outer.inhibit(by_hand_inner.saturation());
            let inner_setpoint = by_hand_outer.update(&setpoint, &outer_measurement, time_step)?;
            let by_hand = by_hand_inner.update(&inner_setpoint, &inner_measurement, time_step)?;
            prop_assert_eq!(command.to_bits(), by_hand.to_bits(), "bit-identical commands");
            prop_assert_eq!(cascade.outer(), &by_hand_outer);
            prop_assert_eq!(cascade.inner(), &by_hand_inner);
        }
    }

    #[test]
    fn errors_leave_both_loops_unchanged(
        outer in controller(),
        inner in controller(),
        warm_up in steps(),
        which in 0_usize..3,
        bad in prop_oneof![Just(f64::NAN), Just(f64::INFINITY), Just(f64::NEG_INFINITY)],
    ) {
        let mut cascade = Cascade::new(outer, inner);
        for (setpoint, outer_measurement, inner_measurement, time_step) in warm_up {
            cascade.update(&setpoint, &(outer_measurement, inner_measurement), time_step)?;
        }
        let before = cascade;
        let (setpoint, measurement) = match which {
            0 => (bad, (0.0, 0.0)),
            1 => (0.0, (bad, 0.0)),
            _ => (0.0, (0.0, bad)),
        };
        prop_assert_eq!(cascade.update(&setpoint, &measurement, 0.1), Err(ControlError::NonFinite));
        prop_assert_eq!(cascade, before);
    }

    #[test]
    fn the_outer_integrator_never_moves_toward_a_held_limit(
        outer in observable_outer(),
        inner in controller(),
        steps in steps(),
    ) {
        let mut cascade = Cascade::new(outer, inner);
        for (setpoint, outer_measurement, inner_measurement, time_step) in steps {
            let held = cascade.inner().saturation();
            let before = integral(cascade.outer())?;
            cascade.update(&setpoint, &(outer_measurement, inner_measurement), time_step)?;
            let after = integral(cascade.outer())?;
            match held {
                Saturation::Upper => prop_assert!(after <= before),
                Saturation::Lower => prop_assert!(after >= before),
                Saturation::Unsaturated => {}
            }
        }
    }
}
