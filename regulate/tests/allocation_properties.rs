//! Property-based suite for [`regulate::allocation::weighted_least_squares`].
//!
//! Over random effectiveness matrices, demands, limits and priorities, most of them with some
//! actuators saturated: the solver always converges, its command is inside the limits, and the
//! command is optimal (issue #81). Optimality is the KKT conditions of the box-constrained
//! problem: the cost's gradient is zero for a free actuator and points out of the box for one at
//! a limit.
//!
//! `allocation` needs nalgebra's `RealField`, so this suite needs the `std` or `libm` feature.

#![cfg(any(feature = "std", feature = "libm"))]

use nalgebra::{SMatrix, SVector};
use proptest::prelude::*;
use regulate::OutputLimits;
use regulate::allocation::{WlsConfig, weighted_least_squares};

/// The largest gradient accepted as zero, relative to the terms it is a difference of.
const GRADIENT_TOLERANCE: f64 = 1e-12;

/// A two-axis allocation problem with $M$ actuators.
#[derive(Debug, Clone)]
struct Problem<const M: usize> {
    config: WlsConfig<f64, 2, M>,
    effectiveness: SMatrix<f64, 2, M>,
    demand: SVector<f64, 2>,
    limits: [OutputLimits<f64>; M],
}

/// Problems with priorities from $10^2$ to `10^largest_exponent` and demands that often saturate.
fn problem<const M: usize>(largest_exponent: f64) -> impl Strategy<Value = Problem<M>> {
    let column = (-1.0..1.0, -1.0..1.0);
    (
        prop::collection::vec((column, 0.05..1.0, 0.5..2.0, -0.5..0.5), M),
        (-2.0..2.0, -2.0..2.0),
        2.0..largest_exponent,
    )
        .prop_filter_map("valid limits", |(actuators, (first, second), exponent)| {
            let columns = actuators.iter().flat_map(|((roll, pitch), ..)| [*roll, *pitch]);
            let effectiveness = SMatrix::<f64, 2, M>::from_iterator(columns);
            let actuator_weights = SVector::<f64, M>::from_iterator(actuators.iter().map(|(_, _, weight, _)| *weight));
            let preferred = SVector::<f64, M>::from_iterator(actuators.iter().map(|(.., trim)| *trim));
            let limits: Result<Vec<_>, _> = actuators
                .iter()
                .map(|(_, limit, ..)| OutputLimits::symmetric(*limit))
                .collect();
            let limits = limits.ok()?.try_into().ok()?;
            Some(Problem {
                config: WlsConfig {
                    virtual_weights: SVector::<f64, 2>::new(1.0, 1.0),
                    actuator_weights,
                    preferred,
                    priority: 10.0_f64.powf(exponent),
                },
                effectiveness,
                demand: SVector::<f64, 2>::new(first, second),
                limits,
            })
        })
}

/// Checks that the solver converges to a command that is inside the limits and optimal.
fn check_optimal<const M: usize>(problem: &Problem<M>) -> Result<(), TestCaseError> {
    let Problem {
        config,
        effectiveness,
        demand,
        limits,
    } = problem;
    let command = weighted_least_squares(config, effectiveness, demand, limits)?;
    let weights = config.actuator_weights.component_mul(&config.actuator_weights);
    let demand_term = effectiveness.transpose() * (effectiveness * command - demand) * config.priority;
    let gradient = demand_term + weights.component_mul(&(command - config.preferred));
    let scale =
        effectiveness.transpose().abs() * (effectiveness.abs() * command.abs() + demand.abs()) * config.priority
            + weights;
    for (((entry, bound), slope), size) in command.iter().zip(limits).zip(&gradient).zip(&scale) {
        let tolerance = GRADIENT_TOLERANCE * size;
        prop_assert!(bound.contains(*entry));
        if *entry < bound.upper() {
            prop_assert!(*slope >= -tolerance, "{entry} should move up: gradient {slope}");
        }
        if *entry > bound.lower() {
            prop_assert!(*slope <= tolerance, "{entry} should move down: gradient {slope}");
        }
    }
    Ok(())
}

/// Checks that the solver converges inside the limits in single precision.
fn check_single_precision<const M: usize>(problem: &Problem<M>) -> Result<(), TestCaseError> {
    let single = |value: f64| {
        value
            .to_string()
            .parse::<f32>()
            .map_err(|error| TestCaseError::fail(error.to_string()))
    };
    let mut limits = [OutputLimits::symmetric(1.0_f32)?; M];
    for (target, source) in limits.iter_mut().zip(&problem.limits) {
        *target = OutputLimits::symmetric(single(source.upper())?)?;
    }
    let config = WlsConfig {
        virtual_weights: SVector::<f32, 2>::new(1.0, 1.0),
        actuator_weights: nalgebra::convert(problem.config.actuator_weights),
        preferred: nalgebra::convert(problem.config.preferred),
        priority: single(problem.config.priority)?,
    };
    let effectiveness: SMatrix<f32, 2, M> = nalgebra::convert(problem.effectiveness);
    let demand: SVector<f32, 2> = nalgebra::convert(problem.demand);
    let command = weighted_least_squares(&config, &effectiveness, &demand, &limits)?;
    for (entry, bound) in command.iter().zip(&limits) {
        prop_assert!(bound.contains(*entry));
    }
    Ok(())
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(2_000))]

    #[test]
    fn three_actuators_are_allocated_optimally(problem in problem::<3>(12.0)) {
        check_optimal(&problem)?;
    }

    #[test]
    fn four_actuators_are_allocated_optimally(problem in problem::<4>(12.0)) {
        check_optimal(&problem)?;
    }

    #[test]
    fn six_actuators_are_allocated_optimally(problem in problem::<6>(12.0)) {
        check_optimal(&problem)?;
    }

    #[test]
    fn single_precision_converges(four in problem::<4>(5.0), six in problem::<6>(5.0)) {
        check_single_precision(&four)?;
        check_single_precision(&six)?;
    }
}
