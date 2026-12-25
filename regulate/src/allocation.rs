//! Control allocation (tier 3): map a virtual command to actuator commands.
//!
//! Given the control effectiveness $B$ ($N$ virtual axes by $M \ge N$ actuators), find actuator
//! commands $u$ with
//!
//! ```math
//! B u = \nu, \qquad u_{\min} \le u \le u_{\max}
//! ```
//!
//! for a desired virtual command $\nu$ (forces and moments). Three methods, from cheapest to most
//! capable:
//!
//! - [`pseudo_inverse`]: the minimum-norm $u = B^\top (B B^\top)^{-1} \nu$, ignoring limits.
//! - [`redistributed_pseudo_inverse`]: clamps saturated actuators and re-solves with the rest.
//! - [`weighted_least_squares`]: the exact box-constrained weighted least-squares solution by an
//!   active-set method.
//!
//! Needs the `std` or `libm` feature (matrix inverses).
//!
//! # Examples
//!
//! Two thrusters share a single force command:
//!
//! ```
//! use nalgebra::{Matrix1x2, Vector1, Vector2};
//! use regulate::allocation::pseudo_inverse;
//! use regulate::ControlError;
//!
//! let effectiveness = Matrix1x2::new(1.0, 1.0);
//! assert_eq!(pseudo_inverse(&effectiveness, &Vector1::new(2.0))?, Vector2::new(1.0, 1.0));
//! # Ok::<(), ControlError>(())
//! ```

use nalgebra::{Cholesky, RealField, SMatrix, SVector};

use crate::linear::{check_finite, regular_inverse};
use crate::{ControlError, OutputLimits, Real};

/// Upper bound on active-set iterations; each changes the working set by one actuator, so a
/// well-posed problem needs a small multiple of $M$.
const MAX_ACTIVE_SET_STEPS: usize = 100;

/// Computes the minimum-norm allocation $u = B^\top (B B^\top)^{-1} \nu$, ignoring limits.
///
/// # Arguments
///
/// * `effectiveness` - The control effectiveness $B$, full row rank.
/// * `virtual_command` - The desired virtual command $\nu$.
///
/// # Returns
///
/// The actuator commands $u$ with $B u = \nu$ and least $\lVert u \rVert_2$.
///
/// # Errors
///
/// [`ControlError::NonFinite`] if an input is NaN or $\pm\infty$, and
/// [`ControlError::InvalidParameter`] if $B$ is rank deficient.
///
/// # Examples
///
/// ```
/// use nalgebra::{Matrix1x2, Vector1};
/// use regulate::allocation::pseudo_inverse;
/// use regulate::ControlError;
///
/// let rank_deficient = Matrix1x2::new(0.0, 0.0);
/// assert_eq!(pseudo_inverse(&rank_deficient, &Vector1::new(1.0)), Err(ControlError::InvalidParameter));
/// ```
pub fn pseudo_inverse<T: Real + RealField, const N: usize, const M: usize>(
    effectiveness: &SMatrix<T, N, M>,
    virtual_command: &SVector<T, N>,
) -> Result<SVector<T, M>, ControlError> {
    check_finite(effectiveness)?;
    check_finite(virtual_command)?;
    minimum_norm(effectiveness, virtual_command).ok_or(ControlError::InvalidParameter)
}

/// Returns $B^\top (B B^\top)^{-1} r$, or `None` if $B B^\top$ is singular to working precision,
/// as it always is with more commands than actuators.
fn minimum_norm<T: Real + RealField, const N: usize, const M: usize>(
    effectiveness: &SMatrix<T, N, M>,
    residual: &SVector<T, N>,
) -> Option<SVector<T, M>> {
    if N > M {
        return None;
    }
    let gram = effectiveness * effectiveness.transpose();
    let solution = effectiveness.transpose() * regular_inverse(&gram)? * residual;
    solution.iter().all(|entry| Real::is_finite(*entry)).then_some(solution)
}

/// Allocates with the redistributed pseudo-inverse.
///
/// Solves [`pseudo_inverse`], clamps every actuator that violates its limits, removes those from
/// $B$ and re-solves the remaining command $\nu - B u_{\text{clamped}}$ with the free actuators,
/// until no free actuator violates its limits:
///
/// ```math
/// u_F = B_F^\top (B_F B_F^\top)^{-1} \left(\nu - B_S u_S\right)
/// ```
///
/// Cheap and usually good, but not optimal; when too few free actuators remain to span $\nu$ it
/// returns the clamped commands and $B u \ne \nu$.
///
/// $B$ itself must span every axis. If it may not, for example after an actuator has failed, use
/// [`weighted_least_squares`], which gives a best effort for any $B$.
///
/// # Arguments
///
/// * `effectiveness` - The control effectiveness $B$, full row rank.
/// * `virtual_command` - The desired virtual command $\nu$.
/// * `limits` - The limits of each of the $M$ actuators.
///
/// # Returns
///
/// Actuator commands within their limits.
///
/// # Errors
///
/// [`ControlError::NonFinite`] if an input is NaN or $\pm\infty$, and
/// [`ControlError::InvalidParameter`] if $B$ is rank deficient, as for [`pseudo_inverse`].
///
/// # Examples
///
/// ```
/// use nalgebra::{Matrix1x2, Vector1, Vector2};
/// use regulate::allocation::redistributed_pseudo_inverse;
/// use regulate::{ControlError, OutputLimits};
///
/// // The second actuator is twice as effective but limited to 0.5; the first makes up the rest.
/// let effectiveness = Matrix1x2::new(1.0, 2.0);
/// let limits = [OutputLimits::symmetric(5.0)?, OutputLimits::symmetric(0.5)?];
/// let command = redistributed_pseudo_inverse(&effectiveness, &Vector1::new(5.0), &limits)?;
/// assert!((command - Vector2::new(4.0, 0.5)).abs().max() < 1e-12);
/// # Ok::<(), ControlError>(())
/// ```
pub fn redistributed_pseudo_inverse<T: Real + RealField, const N: usize, const M: usize>(
    effectiveness: &SMatrix<T, N, M>,
    virtual_command: &SVector<T, N>,
    limits: &[OutputLimits<T>; M],
) -> Result<SVector<T, M>, ControlError> {
    check_finite(effectiveness)?;
    check_finite(virtual_command)?;
    let mut saturated = [false; M];
    let mut command = minimum_norm(effectiveness, virtual_command).ok_or(ControlError::InvalidParameter)?;
    // Every pass but the last clamps at least one more actuator.
    for _ in 0..=M {
        if !clamp_violations(&mut command, limits, &mut saturated) {
            return Ok(command);
        }
        let free = mask_columns(effectiveness, &saturated);
        let residual = virtual_command - (effectiveness - free) * command;
        let Some(free_command) = minimum_norm(&free, &residual) else {
            break;
        };
        for ((entry, solved), fixed) in command.iter_mut().zip(free_command.iter()).zip(saturated.iter()) {
            if !*fixed {
                *entry = *solved;
            }
        }
    }
    clamp_all(&mut command, limits);
    Ok(command)
}

/// Returns $B$ with the columns of saturated actuators zeroed.
fn mask_columns<T: Real + RealField, const N: usize, const M: usize>(
    effectiveness: &SMatrix<T, N, M>,
    saturated: &[bool; M],
) -> SMatrix<T, N, M> {
    let mut free = *effectiveness;
    for (mut column, fixed) in free.column_iter_mut().zip(saturated.iter()) {
        if *fixed {
            column.fill(T::ZERO);
        }
    }
    free
}

/// Clamps actuators outside their limits and marks them saturated; returns whether any was.
fn clamp_violations<T: Real + RealField, const M: usize>(
    command: &mut SVector<T, M>,
    limits: &[OutputLimits<T>; M],
    saturated: &mut [bool; M],
) -> bool {
    let mut violated = false;
    for ((entry, channel_limits), fixed) in command.iter_mut().zip(limits.iter()).zip(saturated.iter_mut()) {
        if !channel_limits.contains(*entry) {
            *entry = channel_limits.clamp(*entry);
            *fixed = true;
            violated = true;
        }
    }
    violated
}

/// Clamps every actuator to its limits.
fn clamp_all<T: Real + RealField, const M: usize>(command: &mut SVector<T, M>, limits: &[OutputLimits<T>; M]) {
    for (entry, channel_limits) in command.iter_mut().zip(limits.iter()) {
        *entry = channel_limits.clamp(*entry);
    }
}

/// Weights of a [`weighted_least_squares`] allocation, all diagonal.
///
/// # Examples
///
/// ```
/// use nalgebra::{Vector1, Vector2};
/// use regulate::allocation::WlsConfig;
///
/// let config = WlsConfig {
///     virtual_weights: Vector1::new(1.0_f64),
///     actuator_weights: Vector2::new(1.0, 1.0),
///     preferred: Vector2::zeros(),
///     priority: 1.0e3,
/// };
/// assert!(config.priority > 0.0);
/// ```
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WlsConfig<T: Real + RealField, const N: usize, const M: usize> {
    /// The diagonal of $W_\nu$: how much each virtual axis's error matters.
    pub virtual_weights: SVector<T, N>,
    /// The diagonal of $W_u$: how much each actuator's deviation from `preferred` costs.
    pub actuator_weights: SVector<T, M>,
    /// The preferred actuator commands $u_p$, for example zero or trim.
    pub preferred: SVector<T, M>,
    /// The priority $\gamma > 0$ of meeting $\nu$ over staying near $u_p$; typically large.
    pub priority: T,
}

/// Which bound, if any, an actuator is held at in the active-set method.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Activity {
    Free,
    Lower,
    Upper,
}

/// Allocates by box-constrained weighted least squares.
///
/// ```math
/// \min_{u_{\min} \le u \le u_{\max}}
///     \lVert W_u (u - u_p) \rVert_2^2 + \gamma \lVert W_\nu (B u - \nu) \rVert_2^2
/// ```
///
/// solved exactly by a primal active-set method on the equivalent quadratic program with
/// Hessian $H = \gamma B^\top W_\nu^2 B + W_u^2$. Unlike the pseudo-inverse methods, it degrades
/// gracefully when $\nu$ is unattainable, trading axes by $W_\nu$.
///
/// $H$ is as ill-conditioned as $\gamma W_\nu^2 / W_u^2$ is large, for effectiveness entries near
/// one. Keep that ratio at or below $10^{12}$ in `f64` and $10^5$ in `f32`. Far above it the
/// actuator weights are lost to rounding, and the result is [`ControlError::NotConverged`].
///
/// # Arguments
///
/// * `config` - The weights $W_\nu$, $W_u$, preferred commands $u_p$ and priority $\gamma$.
/// * `effectiveness` - The control effectiveness $B$.
/// * `virtual_command` - The desired virtual command $\nu$.
/// * `limits` - The limits of each of the $M$ actuators.
///
/// # Returns
///
/// The optimal actuator commands, within their limits.
///
/// # Errors
///
/// - [`ControlError::NonFinite`] if an input is NaN or $\pm\infty$.
/// - [`ControlError::InvalidParameter`] unless every weight and $\gamma$ is positive.
/// - [`ControlError::NotConverged`] if the active set does not settle within its bound.
///
/// # Examples
///
/// Two thrusters, one limited to 0.5, asked for more than they can give together:
///
/// ```
/// use nalgebra::{Matrix1x2, Vector1, Vector2};
/// use regulate::allocation::{weighted_least_squares, WlsConfig};
/// use regulate::{ControlError, OutputLimits};
///
/// let config = WlsConfig {
///     virtual_weights: Vector1::new(1.0),
///     actuator_weights: Vector2::new(1.0, 1.0),
///     preferred: Vector2::zeros(),
///     priority: 1.0e6,
/// };
/// let limits = [OutputLimits::symmetric(1.0)?, OutputLimits::symmetric(0.5)?];
/// let command = weighted_least_squares(&config, &Matrix1x2::new(1.0, 1.0), &Vector1::new(3.0), &limits)?;
/// assert!((command - Vector2::new(1.0, 0.5)).abs().max() < 1e-12);
/// # Ok::<(), ControlError>(())
/// ```
pub fn weighted_least_squares<T: Real + RealField, const N: usize, const M: usize>(
    config: &WlsConfig<T, N, M>,
    effectiveness: &SMatrix<T, N, M>,
    virtual_command: &SVector<T, N>,
    limits: &[OutputLimits<T>; M],
) -> Result<SVector<T, M>, ControlError> {
    check_wls_inputs(config, effectiveness, virtual_command)?;
    let virtual_squared =
        SMatrix::<T, N, N>::from_diagonal(&config.virtual_weights.component_mul(&config.virtual_weights));
    let actuator_squared =
        SMatrix::<T, M, M>::from_diagonal(&config.actuator_weights.component_mul(&config.actuator_weights));
    let weighted_transpose = effectiveness.transpose() * virtual_squared * config.priority;
    let hessian = weighted_transpose * effectiveness + actuator_squared;
    let linear_term = weighted_transpose * virtual_command + actuator_squared * config.preferred;
    let mut command = config.preferred;
    clamp_all(&mut command, limits);
    let mut activity = [Activity::Free; M];
    // The gradient is a difference of large terms. A multiplier smaller than its rounding error
    // has no meaningful sign, and releasing its actuator could repeat the same steps forever.
    let two = T::ONE + T::ONE;
    let tolerance = two * two * T::default_epsilon();
    for _ in 0..MAX_ACTIVE_SET_STEPS {
        let target = solve_working_set(&hessian, &linear_term, &command, &activity)?;
        if let Some((step, blocking, bound)) = blocking_step(&command, &target, limits) {
            command += (target - command) * step;
            hold_at_bound(&mut command, blocking, bound, limits);
            set_activity(&mut activity, blocking, bound);
            clamp_all(&mut command, limits);
            continue;
        }
        command = target;
        let gradient = hessian * command - linear_term;
        let rounding = (hessian.abs() * command.abs() + linear_term.abs()) * tolerance;
        match worst_multiplier(&gradient, &rounding, &activity) {
            Some(index) => set_activity(&mut activity, index, Activity::Free),
            None => return Ok(command),
        }
    }
    Err(ControlError::NotConverged)
}

/// Checks that inputs are finite and every weight and the priority are positive.
fn check_wls_inputs<T: Real + RealField, const N: usize, const M: usize>(
    config: &WlsConfig<T, N, M>,
    effectiveness: &SMatrix<T, N, M>,
    virtual_command: &SVector<T, N>,
) -> Result<(), ControlError> {
    check_finite(effectiveness)?;
    check_finite(virtual_command)?;
    check_finite(&config.virtual_weights)?;
    check_finite(&config.actuator_weights)?;
    check_finite(&config.preferred)?;
    if !Real::is_finite(config.priority) {
        return Err(ControlError::NonFinite);
    }
    let positive = config.priority > T::ZERO
        && config.virtual_weights.iter().all(|weight| *weight > T::ZERO)
        && config.actuator_weights.iter().all(|weight| *weight > T::ZERO);
    if positive {
        Ok(())
    } else {
        Err(ControlError::InvalidParameter)
    }
}

/// Minimizes over the free actuators with the held ones fixed.
///
/// With the actuators split into free ($f$) and held ($h$), it solves
///
/// ```math
/// H_{ff} u_f = g_f - H_{fh} u_h
/// ```
///
/// The held rows and columns become those of the identity, which keeps the system symmetric
/// positive definite for a Cholesky solve. An explicit inverse is not accurate enough: $H$ is as
/// ill-conditioned as the priority is large. The held entries are returned unchanged, so they
/// stay exactly on their bounds.
fn solve_working_set<T: Real + RealField, const M: usize>(
    hessian: &SMatrix<T, M, M>,
    linear_term: &SVector<T, M>,
    command: &SVector<T, M>,
    activity: &[Activity; M],
) -> Result<SVector<T, M>, ControlError> {
    let is_held = |index: usize| activity.get(index).is_some_and(|state| *state != Activity::Free);
    let held_command = SVector::<T, M>::from_fn(|row, _| {
        let held = command.get(row).filter(|_| is_held(row));
        held.copied().unwrap_or(T::ZERO)
    });
    let system = SMatrix::<T, M, M>::from_fn(|row, column| {
        if !is_held(row) && !is_held(column) {
            hessian.get((row, column)).copied().unwrap_or(T::ZERO)
        } else if row == column {
            T::ONE
        } else {
            T::ZERO
        }
    });
    let reduced_term = linear_term - hessian * held_command;
    let right_side = SVector::<T, M>::from_fn(|row, _| {
        let source = if is_held(row) { &held_command } else { &reduced_term };
        source.get(row).copied().unwrap_or(T::ZERO)
    });
    let factor = Cholesky::new(system).ok_or(ControlError::NotConverged)?;
    let target = factor.solve(&right_side);
    check_finite(&target).map_err(|_| ControlError::NotConverged)?;
    Ok(target)
}

/// Puts the blocking actuator exactly on the bound it hit; the step only reaches it to rounding.
fn hold_at_bound<T: Real + RealField, const M: usize>(
    command: &mut SVector<T, M>,
    index: usize,
    bound: Activity,
    limits: &[OutputLimits<T>; M],
) {
    if let (Some(entry), Some(channel_limits)) = (command.get_mut(index), limits.get(index)) {
        *entry = match bound {
            Activity::Free => *entry,
            Activity::Lower => channel_limits.lower(),
            Activity::Upper => channel_limits.upper(),
        };
    }
}

/// Returns the largest step $\alpha < 1$ toward `target` that stays feasible, the actuator that
/// blocks it and the bound it hits; `None` if the full step is feasible.
fn blocking_step<T: Real + RealField, const M: usize>(
    command: &SVector<T, M>,
    target: &SVector<T, M>,
    limits: &[OutputLimits<T>; M],
) -> Option<(T, usize, Activity)> {
    let mut blocking: Option<(T, usize, Activity)> = None;
    for (index, ((current, goal), channel_limits)) in command.iter().zip(target.iter()).zip(limits.iter()).enumerate() {
        let (bound, activity) = if *goal > channel_limits.upper() {
            (channel_limits.upper(), Activity::Upper)
        } else if *goal < channel_limits.lower() {
            (channel_limits.lower(), Activity::Lower)
        } else {
            continue;
        };
        let step = Real::clamp((bound - *current) / (*goal - *current), T::ZERO, T::ONE);
        if blocking.is_none_or(|(smallest, _, _)| step < smallest) {
            blocking = Some((step, index, activity));
        }
    }
    blocking
}

/// Returns the held actuator whose Lagrange multiplier has the wrong sign (the bound is pulling
/// the wrong way) by the largest margin, if any.
fn worst_multiplier<T: Real + RealField, const M: usize>(
    gradient: &SVector<T, M>,
    rounding: &SVector<T, M>,
    activity: &[Activity; M],
) -> Option<usize> {
    let mut worst: Option<(T, usize)> = None;
    for (index, ((slope, error), state)) in gradient.iter().zip(rounding.iter()).zip(activity.iter()).enumerate() {
        let violation = match state {
            Activity::Free => continue,
            Activity::Lower => -*slope,
            Activity::Upper => *slope,
        };
        if violation > *error && worst.is_none_or(|(largest, _)| violation > largest) {
            worst = Some((violation, index));
        }
    }
    worst.map(|(_, index)| index)
}

/// Sets the activity of actuator `index`.
fn set_activity<const M: usize>(activity: &mut [Activity; M], index: usize, state: Activity) {
    if let Some(entry) = activity.get_mut(index) {
        *entry = state;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nalgebra::{Matrix2, Matrix2x3, Matrix2x4, Vector2, Vector3, Vector4};

    fn three_actuators() -> Matrix2x3<f64> {
        Matrix2x3::new(1.0, 1.0, 1.0, 1.0, -1.0, 0.0)
    }

    fn config() -> WlsConfig<f64, 2, 3> {
        WlsConfig {
            virtual_weights: Vector2::new(1.0, 1.0),
            actuator_weights: Vector3::new(1.0, 1.0, 1.0),
            preferred: Vector3::zeros(),
            priority: 1.0e6,
        }
    }

    #[test]
    fn methods_agree_when_no_limit_is_active() {
        let limits = [OutputLimits::symmetric(10.0).unwrap(); 3];
        let desired = Vector2::new(1.0, 0.5);
        let minimum = pseudo_inverse(&three_actuators(), &desired).unwrap();
        let redistributed = redistributed_pseudo_inverse(&three_actuators(), &desired, &limits).unwrap();
        let weighted = weighted_least_squares(&config(), &three_actuators(), &desired, &limits).unwrap();
        assert!((three_actuators() * minimum - desired).abs().max() < 1e-12);
        assert!((redistributed - minimum).abs().max() < 1e-12);
        assert!((weighted - minimum).abs().max() < 1e-5);
    }

    #[test]
    fn constrained_methods_respect_limits_and_still_meet_attainable_commands() {
        // The pseudo-inverse would command 0.42 on the first actuator.
        let limits = [OutputLimits::symmetric(0.4).unwrap(); 3];
        let desired = Vector2::new(0.8, 0.3);
        let redistributed = redistributed_pseudo_inverse(&three_actuators(), &desired, &limits).unwrap();
        let weighted = weighted_least_squares(&config(), &three_actuators(), &desired, &limits).unwrap();
        for command in [redistributed, weighted] {
            assert!(
                command
                    .iter()
                    .zip(limits.iter())
                    .all(|(entry, bound)| bound.contains(*entry))
            );
        }
        assert!((three_actuators() * weighted - desired).abs().max() < 1e-5);
        assert!((three_actuators() * redistributed - desired).abs().max() < 1e-12);
    }

    #[test]
    fn unattainable_commands_saturate_without_error() {
        let limits = [OutputLimits::symmetric(0.1).unwrap(); 3];
        let desired = Vector2::new(5.0, 5.0);
        let redistributed = redistributed_pseudo_inverse(&three_actuators(), &desired, &limits).unwrap();
        let weighted = weighted_least_squares(&config(), &three_actuators(), &desired, &limits).unwrap();
        assert_eq!(redistributed.abs().max(), 0.1);
        assert!(
            weighted
                .iter()
                .zip(limits.iter())
                .all(|(entry, bound)| bound.contains(*entry))
        );
    }

    #[test]
    fn rejects_bad_inputs() {
        let limits = [OutputLimits::symmetric(1.0).unwrap(); 3];
        let nan = Vector2::new(f64::NAN, 0.0);
        assert_eq!(pseudo_inverse(&three_actuators(), &nan), Err(ControlError::NonFinite));
        assert_eq!(
            redistributed_pseudo_inverse(&three_actuators(), &nan, &limits),
            Err(ControlError::NonFinite)
        );
        let mut bad = config();
        bad.priority = 0.0;
        assert_eq!(
            weighted_least_squares(&bad, &three_actuators(), &Vector2::zeros(), &limits),
            Err(ControlError::InvalidParameter)
        );
        bad.priority = f64::INFINITY;
        assert_eq!(
            weighted_least_squares(&bad, &three_actuators(), &Vector2::zeros(), &limits),
            Err(ControlError::NonFinite)
        );
    }

    /// Four elevons for roll and pitch, as in the user guide's flying wing.
    fn four_actuators() -> Matrix2x4<f64> {
        Matrix2x4::new(-1.0, -0.6, 0.6, 1.0, 0.5, 0.8, 0.8, 0.5)
    }

    /// Priorities $\gamma$ from $10^2$ to $10^{12}$, with unit weights.
    fn priorities() -> impl Iterator<Item = f64> {
        (2..=12).map(|exponent| 10.0_f64.powi(exponent))
    }

    fn four_actuator_config(priority: f64) -> WlsConfig<f64, 2, 4> {
        WlsConfig {
            virtual_weights: Vector2::new(1.0, 1.0),
            actuator_weights: Vector4::repeat(1.0),
            preferred: Vector4::zeros(),
            priority,
        }
    }

    #[test]
    fn weighted_least_squares_is_accurate_at_any_priority() {
        // With unit weights the unconstrained optimum is u = B^T (B B^T + I / gamma)^-1 nu, whose
        // 2x2 system is well conditioned at every priority.
        let limits = [OutputLimits::symmetric(10.0).unwrap(); 4];
        let effectiveness = four_actuators();
        let desired = Vector2::new(0.7, -0.4);
        for priority in priorities() {
            let command =
                weighted_least_squares(&four_actuator_config(priority), &effectiveness, &desired, &limits).unwrap();
            let gram = effectiveness * effectiveness.transpose() + Matrix2::identity() / priority;
            let exact = effectiveness.transpose() * gram.try_inverse().unwrap() * desired;
            let error = (command - exact).abs().max();
            assert!(error < 1e-3, "priority {priority:e}: error {error:e}");
        }
    }

    #[test]
    fn weighted_least_squares_is_accurate_with_a_saturated_actuator() {
        // The first actuator is held at its limit, and the other three still meet the command.
        let mut limits = [OutputLimits::symmetric(10.0).unwrap(); 4];
        limits[0] = OutputLimits::symmetric(0.1).unwrap();
        let effectiveness = four_actuators();
        let desired = Vector2::new(0.7, -0.4);
        for priority in priorities() {
            let command =
                weighted_least_squares(&four_actuator_config(priority), &effectiveness, &desired, &limits).unwrap();
            let free = effectiveness.fixed_columns::<3>(1).into_owned();
            let residual = desired - effectiveness.column(0) * command.x;
            let gram = free * free.transpose() + Matrix2::identity() / priority;
            let exact = free.transpose() * gram.try_inverse().unwrap() * residual;
            let error = (command.fixed_rows::<3>(1) - exact).abs().max();
            assert_eq!(command.x, -0.1);
            assert!(error < 1e-3, "priority {priority:e}: error {error:e}");
        }
    }
}
