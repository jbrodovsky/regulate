//! Property-based safety suite for [`regulate::linear::Lqi`].
//!
//! Over random stable first-order plants, weights, limits and setpoint sequences: every `Ok`
//! command is finite and inside the limits, and after any finite spell of setpoints the plant
//! cannot reach, the loop returns to a setpoint it can reach (issue #73: the integrator must not
//! latch the command at a limit).
//!
//! `linear` needs nalgebra's `RealField`, so this suite needs the `std` or `libm` feature.

#![cfg(any(feature = "std", feature = "libm"))]

use nalgebra::{Matrix1, Vector1};
use proptest::prelude::*;
use regulate::linear::{DiscreteStateSpace, Lqi};
use regulate::{Controller, OutputLimits};

/// The sample period every loop here runs at, in seconds.
const TIME_STEP: f64 = 0.1;

/// A loop under test: the plant $x_{k+1} = a x_k + b u_k$, $y = x$, its controller and its limit.
#[derive(Debug, Clone)]
struct Loop {
    plant: DiscreteStateSpace<f64, 1, 1, 1>,
    controller: Lqi<f64, 1, 1, 1>,
    limit: f64,
}

impl Loop {
    /// The output the plant settles at with the input held at its upper limit.
    fn reachable_output(&self) -> f64 {
        self.limit * self.plant.b()[0] / (1.0 - self.plant.a()[0])
    }
}

fn control_loop() -> impl Strategy<Value = Loop> {
    (0.5..0.95, 0.05..0.5, 0.1..10.0, 0.1..10.0, 0.01..1.0, 0.1..10.0).prop_filter_map(
        "valid loop",
        |(pole, input_gain, state_cost, integral_cost, input_cost, limit): (f64, f64, f64, f64, f64, f64)| {
            let plant = DiscreteStateSpace::new(
                Matrix1::new(pole),
                Matrix1::new(input_gain),
                Matrix1::new(1.0),
                Matrix1::new(0.0),
                TIME_STEP,
            )
            .ok()?;
            let controller = Lqi::new(
                &plant,
                &Matrix1::new(state_cost),
                &Matrix1::new(integral_cost),
                &Matrix1::new(input_cost),
                [OutputLimits::symmetric(limit).ok()?],
            )
            .ok()?;
            Some(Loop {
                plant,
                controller,
                limit,
            })
        },
    )
}

proptest! {
    #[test]
    fn commands_are_finite_and_inside_the_limits(
        control_loop in control_loop(),
        steps in prop::collection::vec((-1e6..1e6, -1e6..1e6), 1..200),
    ) {
        let mut controller = control_loop.controller;
        for (setpoint, state) in steps {
            let command = controller.update(&Vector1::new(setpoint), &Vector1::new(state), TIME_STEP)?;
            prop_assert!(command[0].is_finite());
            prop_assert!(command[0].abs() <= control_loop.limit);
        }
    }

    #[test]
    fn the_loop_recovers_from_unreachable_setpoints(
        control_loop in control_loop(),
        // Each as a multiple of the largest output the plant can hold.
        unreachable in prop::collection::vec(-100.0..100.0, 1..50),
        reachable in -0.5..0.5,
    ) {
        let scale = control_loop.reachable_output();
        let Loop { plant, mut controller, .. } = control_loop;
        let mut state = Vector1::new(0.0);
        for multiple in unreachable {
            let command = controller.update(&Vector1::new(multiple * scale), &state, TIME_STEP)?;
            state = plant.next_state(&state, &command)?;
        }
        let setpoint = reachable * scale;
        for _ in 0..20_000 {
            let command = controller.update(&Vector1::new(setpoint), &state, TIME_STEP)?;
            state = plant.next_state(&state, &command)?;
        }
        prop_assert!((state[0] - setpoint).abs() <= 1e-6 * scale, "settled at {} for setpoint {setpoint}", state[0]);
    }
}
