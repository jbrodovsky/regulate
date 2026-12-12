//! Loop structures (tier 1): feedforward and gain scheduling; cascaded loops are planned.
//!
//! Cascades connect an outer controller's output to an inner controller's setpoint, with
//! limits passed down so the inner loop's saturation stops the outer integrator. Feedforward adds
//! a model-based term $u_{\text{ff}}(r, \dot{r})$ to a feedback law. Gain scheduling
//! interpolates controller parameters over a scheduling variable such as airspeed or altitude.
//!
//! [`Feedforward`] computes a model-based command that a feedback law adds before it saturates,
//! for example through [`Pid::update_with_feedforward`](crate::pid::Pid::update_with_feedforward),
//! so limits and anti-windup see the total command.
//!
//! A [`Schedule`] is a fixed-size table, so it needs no allocation. It is applied by a plain
//! function call each step, for example `pid.set_gains(schedule.evaluate(airspeed)?)`.
//!
//! # Examples
//!
//! ```
//! use regulate::loops::Schedule;
//! use regulate::ControlError;
//!
//! // A proportional gain that falls with airspeed.
//! let schedule = Schedule::new([20.0, 40.0, 80.0], [2.0, 1.0, 0.5])?;
//! assert_eq!(schedule.evaluate(30.0)?, 1.5);
//! assert_eq!(schedule.evaluate(100.0)?, 0.5); // clamped at the last breakpoint
//! # Ok::<(), ControlError>(())
//! ```

use crate::{ControlError, Real};

/// A value that can be linearly interpolated, such as a gain or a set of PID gains.
///
/// # For implementors
///
/// Return [`ControlError::NonFinite`] rather than a value with a NaN or $\pm\infty$ in it, and
/// return exactly `self` at $\lambda = 0$ and exactly `other` at $\lambda = 1$, so a
/// [`Schedule`] reproduces its table at the breakpoints.
///
/// # Examples
///
/// ```
/// use regulate::loops::Interpolate;
/// use regulate::ControlError;
///
/// assert_eq!(2.0_f64.interpolate(&4.0, 0.25)?, 2.5);
/// # Ok::<(), ControlError>(())
/// ```
pub trait Interpolate<T: Real>: Sized {
    /// Returns $(1 - \lambda) a + \lambda b$, a fraction $\lambda$ of the way from `self` to `other`.
    ///
    /// # Arguments
    ///
    /// * `other` - The end point $b$.
    /// * `fraction` - $\lambda \in [0, 1]$.
    ///
    /// # Returns
    ///
    /// The interpolated value.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if the result is NaN or $\pm\infty$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::loops::Interpolate;
    /// use regulate::ControlError;
    ///
    /// assert_eq!(1.0_f32.interpolate(&3.0, 0.5)?, 2.0);
    /// # Ok::<(), ControlError>(())
    /// ```
    fn interpolate(&self, other: &Self, fraction: T) -> Result<Self, ControlError>;
}

impl<T: Real> Interpolate<T> for T {
    /// $(1 - \lambda) a + \lambda b$ rather than $a + \lambda (b - a)$: it is exact at both ends,
    /// where the other form can miss $b$ by a rounding error, and $b - a$ cannot overflow.
    fn interpolate(&self, other: &Self, fraction: T) -> Result<Self, ControlError> {
        let value = (T::ONE - fraction) * *self + fraction * *other;
        if value.is_finite() {
            Ok(value)
        } else {
            Err(ControlError::NonFinite)
        }
    }
}

/// A linear feedforward term $u_{\text{ff}} = k_r r + k_v \dot{r}$.
///
/// $k_r$ inverts the plant's DC gain (for a plant with DC gain $K$, $k_r = 1/K$), and $k_v$
/// cancels a first-order lag or viscous friction while the setpoint moves.
///
/// # Examples
///
/// ```
/// use regulate::loops::Feedforward;
/// use regulate::ControlError;
///
/// let feedforward = Feedforward::new(0.5, 0.1)?;
/// assert_eq!(feedforward.command(2.0, 10.0)?, 2.0);
/// # Ok::<(), ControlError>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Feedforward<T: Real> {
    setpoint_gain: T,
    rate_gain: T,
}

impl<T: Real> Feedforward<T> {
    /// Creates a feedforward term.
    ///
    /// # Arguments
    ///
    /// * `setpoint_gain` - $k_r$, applied to the setpoint.
    /// * `rate_gain` - $k_v$, applied to the setpoint rate, in seconds.
    ///
    /// # Returns
    ///
    /// The feedforward term.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if a gain is NaN or $\pm\infty$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::loops::Feedforward;
    /// use regulate::ControlError;
    ///
    /// assert_eq!(Feedforward::new(f64::NAN, 0.0), Err(ControlError::NonFinite));
    /// ```
    pub fn new(setpoint_gain: T, rate_gain: T) -> Result<Self, ControlError> {
        if setpoint_gain.is_finite() && rate_gain.is_finite() {
            Ok(Self {
                setpoint_gain,
                rate_gain,
            })
        } else {
            Err(ControlError::NonFinite)
        }
    }

    /// Returns the setpoint gain $k_r$.
    ///
    /// # Returns
    ///
    /// $k_r$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::loops::Feedforward;
    /// # use regulate::ControlError;
    ///
    /// assert_eq!(Feedforward::new(0.5, 0.1)?.setpoint_gain(), 0.5);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn setpoint_gain(&self) -> T {
        self.setpoint_gain
    }

    /// Returns the rate gain $k_v$, in seconds.
    ///
    /// # Returns
    ///
    /// $k_v$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::loops::Feedforward;
    /// # use regulate::ControlError;
    ///
    /// assert_eq!(Feedforward::new(0.5, 0.1)?.rate_gain(), 0.1);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn rate_gain(&self) -> T {
        self.rate_gain
    }

    /// Returns the feedforward command $u_{\text{ff}} = k_r r + k_v \dot{r}$.
    ///
    /// # Arguments
    ///
    /// * `setpoint` - The setpoint $r$.
    /// * `setpoint_rate` - Its rate of change $\dot{r}$, per second.
    ///
    /// # Returns
    ///
    /// $u_{\text{ff}}$.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if an input or the result is NaN or $\pm\infty$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::loops::Feedforward;
    /// use regulate::ControlError;
    ///
    /// let feedforward = Feedforward::new(2.0, 0.0)?;
    /// assert_eq!(feedforward.command(1.5, 0.0)?, 3.0);
    /// assert_eq!(feedforward.command(f64::NAN, 0.0), Err(ControlError::NonFinite));
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn command(&self, setpoint: T, setpoint_rate: T) -> Result<T, ControlError> {
        let command = self.setpoint_gain * setpoint + self.rate_gain * setpoint_rate;
        if command.is_finite() {
            Ok(command)
        } else {
            Err(ControlError::NonFinite)
        }
    }
}

/// A gain schedule: values at $N$ breakpoints of a scheduling variable, interpolated linearly.
///
/// ```math
/// v(\sigma) = (1 - \lambda) v_i + \lambda v_{i+1}, \qquad
/// \lambda = \frac{\sigma - \sigma_i}{\sigma_{i+1} - \sigma_i}, \qquad
/// \sigma_i \le \sigma \le \sigma_{i+1}
/// ```
///
/// Outside the table the value is held at the nearest end, so the schedule never extrapolates.
///
/// # Invariant
///
/// $N \ge 1$, the breakpoints $\sigma_i$ are finite and strictly increasing, and the values
/// $v_i$ are finite.
///
/// # Examples
///
/// Scheduling PID gains over altitude:
///
/// ```
/// use regulate::loops::Schedule;
/// use regulate::pid::Gains;
/// use regulate::ControlError;
///
/// let schedule = Schedule::new(
///     [0.0_f64, 1_000.0],
///     [Gains::parallel(2.0, 0.4, 0.0)?, Gains::parallel(4.0, 0.8, 0.0)?],
/// )?;
/// let gains = schedule.evaluate(500.0)?;
/// assert_eq!(gains.proportional(), 3.0);
/// assert!((gains.integral() - 0.6).abs() < 1e-12);
/// # Ok::<(), ControlError>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Schedule<T: Real, V, const N: usize> {
    breakpoints: [T; N],
    values: [V; N],
}

impl<T: Real, V: Interpolate<T> + Copy, const N: usize> Schedule<T, V, N> {
    /// Creates a schedule from breakpoints and the values at them.
    ///
    /// # Arguments
    ///
    /// * `breakpoints` - The scheduling-variable values $\sigma_i$, strictly increasing.
    /// * `values` - The value $v_i$ at each breakpoint.
    ///
    /// # Returns
    ///
    /// The schedule.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if a breakpoint or value is NaN or $\pm\infty$, and
    /// [`ControlError::InvalidParameter`] if $N = 0$ or the breakpoints are not strictly
    /// increasing.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::loops::Schedule;
    /// use regulate::ControlError;
    ///
    /// assert!(Schedule::new([0.0, 1.0], [5.0, 6.0]).is_ok());
    /// assert_eq!(Schedule::new([1.0, 1.0], [5.0, 6.0]), Err(ControlError::InvalidParameter));
    /// assert_eq!(Schedule::new([0.0, 1.0], [5.0, f64::NAN]), Err(ControlError::NonFinite));
    /// ```
    pub fn new(breakpoints: [T; N], values: [V; N]) -> Result<Self, ControlError> {
        if !breakpoints.iter().all(|breakpoint| breakpoint.is_finite()) {
            return Err(ControlError::NonFinite);
        }
        // `evaluate` returns the end values as stored, so check them here. `Interpolate` reports
        // a non-finite result as an error, and interpolating a value with itself returns it.
        for value in &values {
            value.interpolate(value, T::ZERO)?;
        }
        let increasing = breakpoints
            .windows(2)
            .all(|pair| matches!(pair, [lower, upper] if upper > lower));
        if N == 0 || !increasing {
            return Err(ControlError::InvalidParameter);
        }
        Ok(Self { breakpoints, values })
    }

    /// Returns the breakpoints $\sigma_i$.
    ///
    /// # Returns
    ///
    /// The breakpoints.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::loops::Schedule;
    /// # use regulate::ControlError;
    ///
    /// assert_eq!(Schedule::new([0.0, 1.0], [5.0, 6.0])?.breakpoints(), &[0.0, 1.0]);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn breakpoints(&self) -> &[T; N] {
        &self.breakpoints
    }

    /// Returns the values $v_i$ at the breakpoints.
    ///
    /// # Returns
    ///
    /// The values.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::loops::Schedule;
    /// # use regulate::ControlError;
    ///
    /// assert_eq!(Schedule::new([0.0, 1.0], [5.0, 6.0])?.values(), &[5.0, 6.0]);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn values(&self) -> &[V; N] {
        &self.values
    }

    /// Returns the scheduled value at $\sigma$, held at the ends of the table.
    ///
    /// # Arguments
    ///
    /// * `variable` - The scheduling variable $\sigma$.
    ///
    /// # Returns
    ///
    /// $v(\sigma)$.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if $\sigma$ is NaN or $\pm\infty$, or the interpolated value
    /// would be.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::loops::Schedule;
    /// use regulate::ControlError;
    ///
    /// let schedule = Schedule::new([0.0, 10.0], [0.0, 1.0])?;
    /// assert_eq!(schedule.evaluate(2.5)?, 0.25);
    /// assert_eq!(schedule.evaluate(-5.0)?, 0.0);
    /// assert_eq!(schedule.evaluate(f64::NAN), Err(ControlError::NonFinite));
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn evaluate(&self, variable: T) -> Result<V, ControlError> {
        if !variable.is_finite() {
            return Err(ControlError::NonFinite);
        }
        let segments = self.breakpoints.windows(2).zip(self.values.windows(2));
        for (breakpoint_pair, value_pair) in segments {
            if let ([lower, upper], [start, end]) = (breakpoint_pair, value_pair)
                && variable <= *upper
            {
                let fraction = Real::max(variable - *lower, T::ZERO) / (*upper - *lower);
                return start.interpolate(end, fraction);
            }
        }
        self.values.last().copied().ok_or(ControlError::InvalidParameter)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn interpolates_and_clamps() {
        let schedule = Schedule::new([0.0, 1.0, 3.0], [0.0, 10.0, 30.0]).unwrap();
        assert_eq!(schedule.evaluate(-1.0).unwrap(), 0.0);
        assert_eq!(schedule.evaluate(0.0).unwrap(), 0.0);
        assert_eq!(schedule.evaluate(0.5).unwrap(), 5.0);
        assert_eq!(schedule.evaluate(1.0).unwrap(), 10.0);
        assert_eq!(schedule.evaluate(2.0).unwrap(), 20.0);
        assert_eq!(schedule.evaluate(3.0).unwrap(), 30.0);
        assert_eq!(schedule.evaluate(9.0).unwrap(), 30.0);
    }

    #[test]
    fn single_breakpoint_is_constant() {
        let schedule = Schedule::new([5.0_f32], [2.0]).unwrap();
        assert_eq!(schedule.evaluate(-100.0).unwrap(), 2.0);
        assert_eq!(schedule.evaluate(100.0).unwrap(), 2.0);
    }

    #[test]
    fn rejects_bad_tables_and_inputs() {
        assert_eq!(
            Schedule::<f64, f64, 0>::new([], []),
            Err(ControlError::InvalidParameter)
        );
        assert_eq!(Schedule::new([0.0, f64::NAN], [1.0, 2.0]), Err(ControlError::NonFinite));
        assert_eq!(
            Schedule::new([1.0, 0.0], [1.0, 2.0]),
            Err(ControlError::InvalidParameter)
        );
        let schedule = Schedule::new([0.0, 1.0], [-1.0, 1.0]).unwrap();
        assert_eq!(schedule.evaluate(f64::INFINITY), Err(ControlError::NonFinite));
    }

    #[test]
    fn rejects_non_finite_values() {
        // Past the last breakpoint (or with a single one) the stored value is returned as is,
        // so a NaN or infinity there would otherwise come back as `Ok`.
        assert_eq!(Schedule::new([0.0, 1.0], [1.0, f64::NAN]), Err(ControlError::NonFinite));
        assert_eq!(
            Schedule::new([0.0, 1.0], [f64::NEG_INFINITY, 1.0]),
            Err(ControlError::NonFinite)
        );
        assert_eq!(Schedule::new([0.0], [f64::INFINITY]), Err(ControlError::NonFinite));
    }

    #[test]
    fn exact_at_breakpoints_and_for_large_values() {
        // a + 1·(b - a) misses b for these, by one rounding error.
        let schedule = Schedule::new([0.0, 1.0, 2.0], [0.1, 0.45, 0.001]).unwrap();
        assert_eq!(schedule.evaluate(1.0).unwrap(), 0.45);
        assert_eq!(schedule.evaluate(2.0).unwrap(), 0.001);
        // b - a overflows here, but the interpolated values are all finite.
        let schedule = Schedule::new([0.0, 1.0], [-f64::MAX, f64::MAX]).unwrap();
        assert_eq!(schedule.evaluate(0.0).unwrap(), -f64::MAX);
        assert_eq!(schedule.evaluate(0.5).unwrap(), 0.0);
        assert_eq!(schedule.evaluate(1.0).unwrap(), f64::MAX);
    }

    #[test]
    fn feedforward() {
        let feedforward = Feedforward::new(0.5_f64, 0.1).unwrap();
        assert_eq!((feedforward.setpoint_gain(), feedforward.rate_gain()), (0.5, 0.1));
        assert!((feedforward.command(2.0, 10.0).unwrap() - 2.0).abs() < 1e-12);
        assert_eq!(
            feedforward.command(f64::MAX, f64::MAX * 10.0),
            Err(ControlError::NonFinite)
        );
        assert_eq!(Feedforward::new(0.0, f64::INFINITY), Err(ControlError::NonFinite));
    }

    #[test]
    fn accessors() {
        let schedule = Schedule::new([0.0, 1.0], [5.0, 6.0]).unwrap();
        assert_eq!(schedule.breakpoints(), &[0.0, 1.0]);
        assert_eq!(schedule.values(), &[5.0, 6.0]);
    }
}
