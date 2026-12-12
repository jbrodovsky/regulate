//! PID control (tier 1).
//!
//! A discrete PID controller with derivative on measurement, a first-order filter on the
//! derivative term, and output limits. With tracking error $e_k = r_k - y_k$:
//!
//! ```math
//! \begin{aligned}
//! I_k &= I_{k-1} + k_i e_k \Delta t_k \\
//! D_k &= \frac{T_f D_{k-1} + (y_k - y_{k-1})}{T_f + \Delta t_k} \\
//! u_k &= \operatorname{clamp}\left(k_p e_k + I_k - k_d D_k,\ u_{\min},\ u_{\max}\right)
//! \end{aligned}
//! ```
//!
//! $D_k$ is the backward-Euler discretization of the filter $T_f \dot{D} + D = \dot{y}$, so a
//! filter time constant $T_f = 0$ gives the raw finite difference. The derivative acts on the
//! measurement, not the error, so a setpoint step does not kick the output. The first update
//! after construction or [`reset`](crate::Controller::reset) has no previous measurement, and
//! its derivative term is zero.
//!
//! The integrator accumulates $k_i e \Delta t$ rather than $e \Delta t$, so changing $k_i$ on
//! the fly does not bump the output.
//!
//! # Examples
//!
//! ```
//! use regulate::pid::{Gains, Pid};
//! use regulate::{ControlError, Controller, OutputLimits};
//!
//! let gains = Gains::parallel(2.0_f64, 0.5, 0.0)?;
//! let mut pid = Pid::new(gains, OutputLimits::symmetric(10.0)?);
//!
//! // e = 1: u = 2·1 + 0.5·1·0.1 = 2.05.
//! let command = pid.update(&1.0, &0.0, 0.1)?;
//! assert!((command - 2.05).abs() < 1e-12);
//! # Ok::<(), ControlError>(())
//! ```

use crate::{ControlError, Controller, OutputLimits, Real};

/// The PID gains $k_p$, $k_i$, $k_d$ in parallel form.
///
/// Build them in parallel form with [`Gains::parallel`], or from the ideal (ISA) form
/// $K_c (1 + \frac{1}{T_i s} + T_d s)$ with [`Gains::ideal`].
///
/// # Examples
///
/// ```
/// use regulate::pid::Gains;
/// use regulate::ControlError;
///
/// let ideal = Gains::ideal(2.0, 4.0, 0.5)?;
/// assert_eq!(ideal, Gains::parallel(2.0, 0.5, 1.0)?);
/// # Ok::<(), ControlError>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Gains<T: Real> {
    proportional: T,
    integral: T,
    derivative: T,
}

impl<T: Real> Gains<T> {
    /// Creates gains in parallel form.
    ///
    /// ```math
    /// u = k_p e + k_i \int e \, dt - k_d \dot{y}
    /// ```
    ///
    /// Gains may be negative, for a reverse-acting loop.
    ///
    /// # Arguments
    ///
    /// * `proportional_gain` - $k_p$.
    /// * `integral_gain` - $k_i$, in 1/s.
    /// * `derivative_gain` - $k_d$, in s.
    ///
    /// # Returns
    ///
    /// The gains.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if a gain is NaN or $\pm\infty$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::pid::Gains;
    /// use regulate::ControlError;
    ///
    /// let gains = Gains::parallel(1.0, 0.1, 0.01)?;
    /// assert_eq!(gains.integral(), 0.1);
    /// assert_eq!(Gains::parallel(f64::NAN, 0.0, 0.0), Err(ControlError::NonFinite));
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn parallel(proportional_gain: T, integral_gain: T, derivative_gain: T) -> Result<Self, ControlError> {
        let all_finite = proportional_gain.is_finite() && integral_gain.is_finite() && derivative_gain.is_finite();
        if !all_finite {
            return Err(ControlError::NonFinite);
        }
        Ok(Self {
            proportional: proportional_gain,
            integral: integral_gain,
            derivative: derivative_gain,
        })
    }

    /// Creates gains from the ideal (ISA) form $K_c (1 + \frac{1}{T_i s} + T_d s)$.
    ///
    /// ```math
    /// k_p = K_c, \qquad k_i = \frac{K_c}{T_i}, \qquad k_d = K_c T_d
    /// ```
    ///
    /// For a controller with no integral action, use [`Gains::parallel`] with $k_i = 0$.
    ///
    /// # Arguments
    ///
    /// * `controller_gain` - $K_c$.
    /// * `integral_time` - $T_i$, in seconds.
    /// * `derivative_time` - $T_d$, in seconds.
    ///
    /// # Returns
    ///
    /// The equivalent parallel gains.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if a parameter is NaN or $\pm\infty$, and
    /// [`ControlError::InvalidParameter`] if $T_i \le 0$ or $T_d < 0$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::pid::Gains;
    /// use regulate::ControlError;
    ///
    /// let gains = Gains::ideal(4.0, 2.0, 0.25)?;
    /// assert_eq!((gains.proportional(), gains.integral(), gains.derivative()), (4.0, 2.0, 1.0));
    /// assert_eq!(Gains::ideal(4.0, 0.0, 0.25), Err(ControlError::InvalidParameter));
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn ideal(controller_gain: T, integral_time: T, derivative_time: T) -> Result<Self, ControlError> {
        let all_finite = controller_gain.is_finite() && integral_time.is_finite() && derivative_time.is_finite();
        if !all_finite {
            return Err(ControlError::NonFinite);
        }
        if integral_time <= T::ZERO || derivative_time < T::ZERO {
            return Err(ControlError::InvalidParameter);
        }
        Self::parallel(
            controller_gain,
            controller_gain / integral_time,
            controller_gain * derivative_time,
        )
    }

    /// Returns the proportional gain $k_p$.
    ///
    /// # Returns
    ///
    /// $k_p$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::pid::Gains;
    /// # use regulate::ControlError;
    ///
    /// assert_eq!(Gains::parallel(1.5, 0.0, 0.0)?.proportional(), 1.5);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn proportional(&self) -> T {
        self.proportional
    }

    /// Returns the integral gain $k_i$, in 1/s.
    ///
    /// # Returns
    ///
    /// $k_i$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::pid::Gains;
    /// # use regulate::ControlError;
    ///
    /// assert_eq!(Gains::parallel(0.0, 0.2, 0.0)?.integral(), 0.2);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn integral(&self) -> T {
        self.integral
    }

    /// Returns the derivative gain $k_d$, in s.
    ///
    /// # Returns
    ///
    /// $k_d$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::pid::Gains;
    /// # use regulate::ControlError;
    ///
    /// assert_eq!(Gains::parallel(0.0, 0.0, 0.3)?.derivative(), 0.3);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn derivative(&self) -> T {
        self.derivative
    }
}

/// Builds a [`Pid`] with non-default settings.
///
/// # Examples
///
/// ```
/// use regulate::pid::{Gains, Pid};
/// use regulate::{ControlError, OutputLimits};
///
/// let pid = Pid::builder(Gains::parallel(1.0, 0.5, 0.1)?, OutputLimits::symmetric(5.0)?)
///     .derivative_filter(0.02)
///     .build()?;
/// assert_eq!(pid.derivative_filter(), 0.02);
/// # Ok::<(), ControlError>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PidBuilder<T: Real> {
    gains: Gains<T>,
    limits: OutputLimits<T>,
    derivative_filter: T,
}

impl<T: Real> PidBuilder<T> {
    /// Sets the derivative filter time constant $T_f$, in seconds. The default is $0$.
    ///
    /// A common choice is $T_f = T_d / N$ with $N$ between 5 and 20.
    ///
    /// # Arguments
    ///
    /// * `time_constant` - $T_f \ge 0$, checked by [`build`](Self::build).
    ///
    /// # Returns
    ///
    /// The builder.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::pid::{Gains, Pid};
    /// use regulate::{ControlError, OutputLimits};
    ///
    /// let builder = Pid::builder(Gains::parallel(1.0, 0.0, 0.1)?, OutputLimits::symmetric(1.0)?);
    /// assert_eq!(builder.derivative_filter(-1.0).build(), Err(ControlError::InvalidParameter));
    /// # Ok::<(), ControlError>(())
    /// ```
    #[must_use]
    pub const fn derivative_filter(mut self, time_constant: T) -> Self {
        self.derivative_filter = time_constant;
        self
    }

    /// Validates the settings and builds the controller.
    ///
    /// # Returns
    ///
    /// The controller, with zero integrator and filter state.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if $T_f$ is NaN or $\pm\infty$, and
    /// [`ControlError::InvalidParameter`] if $T_f < 0$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::pid::{Gains, Pid};
    /// use regulate::{ControlError, OutputLimits};
    ///
    /// let built = Pid::builder(Gains::parallel(1.0, 0.0, 0.0)?, OutputLimits::symmetric(1.0)?).build()?;
    /// assert_eq!(built.derivative_filter(), 0.0);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn build(self) -> Result<Pid<T>, ControlError> {
        if !self.derivative_filter.is_finite() {
            return Err(ControlError::NonFinite);
        }
        if self.derivative_filter < T::ZERO {
            return Err(ControlError::InvalidParameter);
        }
        Ok(Pid {
            gains: self.gains,
            limits: self.limits,
            derivative_filter: self.derivative_filter,
            state: State::default(),
        })
    }
}

/// The controller's memory between updates.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
struct State<T: Real> {
    /// The integral term $I_{k-1}$, already scaled by $k_i$.
    integral: T,
    /// The filtered measurement derivative $D_{k-1}$.
    filtered_derivative: T,
    /// The previous measurement $y_{k-1}$, `None` before the first update.
    previous_measurement: Option<T>,
}

/// A discrete PID controller with derivative on measurement, a filter and output limits.
///
/// See the [module docs](self) for the control law.
///
/// # Examples
///
/// Driving the error to zero on a first-order plant $\dot{y} = u - y$:
///
/// ```
/// use regulate::pid::{Gains, Pid};
/// use regulate::{ControlError, Controller, OutputLimits};
///
/// let mut pid = Pid::new(Gains::parallel(2.0, 1.0, 0.0)?, OutputLimits::symmetric(10.0)?);
/// let (setpoint, time_step) = (1.0_f64, 0.01);
/// let mut output = 0.0;
/// for _ in 0..2_000 {
///     let command = pid.update(&setpoint, &output, time_step)?;
///     output += time_step * (command - output);
/// }
/// assert!((output - setpoint).abs() < 1e-3);
/// # Ok::<(), ControlError>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pid<T: Real> {
    gains: Gains<T>,
    limits: OutputLimits<T>,
    derivative_filter: T,
    state: State<T>,
}

impl<T: Real> Pid<T> {
    /// Creates a PID controller with no derivative filter.
    ///
    /// # Arguments
    ///
    /// * `gains` - The gains $k_p$, $k_i$, $k_d$.
    /// * `limits` - The output limits $[u_{\min}, u_{\max}]$.
    ///
    /// # Returns
    ///
    /// The controller, with zero integrator and filter state.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::pid::{Gains, Pid};
    /// use regulate::{ControlError, Controller, OutputLimits};
    ///
    /// let mut pid = Pid::new(Gains::parallel(1.0, 0.0, 0.0)?, OutputLimits::symmetric(1.0)?);
    /// assert_eq!(pid.update(&5.0, &0.0, 0.1)?, 1.0); // clamped
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn new(gains: Gains<T>, limits: OutputLimits<T>) -> Self {
        Self {
            gains,
            limits,
            derivative_filter: T::ZERO,
            state: State::default(),
        }
    }

    /// Starts a [`PidBuilder`] for non-default settings.
    ///
    /// # Arguments
    ///
    /// * `gains` - The gains $k_p$, $k_i$, $k_d$.
    /// * `limits` - The output limits $[u_{\min}, u_{\max}]$.
    ///
    /// # Returns
    ///
    /// A builder with the defaults of [`Pid::new`].
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::pid::{Gains, Pid};
    /// use regulate::{ControlError, OutputLimits};
    ///
    /// let gains = Gains::parallel(1.0, 0.0, 0.0)?;
    /// let limits = OutputLimits::symmetric(1.0)?;
    /// assert_eq!(Pid::builder(gains, limits).build()?, Pid::new(gains, limits));
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn builder(gains: Gains<T>, limits: OutputLimits<T>) -> PidBuilder<T> {
        PidBuilder {
            gains,
            limits,
            derivative_filter: T::ZERO,
        }
    }

    /// Returns the gains.
    ///
    /// # Returns
    ///
    /// The gains $k_p$, $k_i$, $k_d$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::pid::{Gains, Pid};
    /// use regulate::{ControlError, OutputLimits};
    ///
    /// let gains = Gains::parallel(1.0, 0.5, 0.0)?;
    /// assert_eq!(Pid::new(gains, OutputLimits::symmetric(1.0)?).gains(), gains);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn gains(&self) -> Gains<T> {
        self.gains
    }

    /// Returns the output limits.
    ///
    /// # Returns
    ///
    /// The limits $[u_{\min}, u_{\max}]$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::pid::{Gains, Pid};
    /// use regulate::{ControlError, OutputLimits};
    ///
    /// let limits = OutputLimits::symmetric(2.0)?;
    /// assert_eq!(Pid::new(Gains::parallel(1.0, 0.0, 0.0)?, limits).limits(), limits);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn limits(&self) -> OutputLimits<T> {
        self.limits
    }

    /// Returns the derivative filter time constant $T_f$, in seconds.
    ///
    /// # Returns
    ///
    /// $T_f$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::pid::{Gains, Pid};
    /// use regulate::{ControlError, OutputLimits};
    ///
    /// let pid = Pid::new(Gains::parallel(1.0, 0.0, 0.0)?, OutputLimits::symmetric(1.0)?);
    /// assert_eq!(pid.derivative_filter(), 0.0);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn derivative_filter(&self) -> T {
        self.derivative_filter
    }

    /// Returns $D_k$, the filtered derivative of the measurement.
    fn filtered_derivative(&self, measurement: T, time_step: T) -> T {
        let Some(previous) = self.state.previous_measurement else {
            return T::ZERO;
        };
        let filter = self.derivative_filter;
        (filter * self.state.filtered_derivative + (measurement - previous)) / (filter + time_step)
    }
}

/// Checks that the inputs to an update are finite and the time step is positive.
fn check_inputs<T: Real>(setpoint: T, measurement: T, time_step: T) -> Result<(), ControlError> {
    if !(setpoint.is_finite() && measurement.is_finite() && time_step.is_finite()) {
        return Err(ControlError::NonFinite);
    }
    if time_step <= T::ZERO {
        return Err(ControlError::InvalidParameter);
    }
    Ok(())
}

impl<T: Real> Controller for Pid<T> {
    type Scalar = T;
    type Setpoint = T;
    type Measurement = T;
    type Output = T;

    fn update(&mut self, setpoint: &T, measurement: &T, time_step: T) -> Result<T, ControlError> {
        let (setpoint, measurement) = (*setpoint, *measurement);
        check_inputs(setpoint, measurement, time_step)?;
        let error = setpoint - measurement;
        let integral = self.state.integral + self.gains.integral * error * time_step;
        let filtered_derivative = self.filtered_derivative(measurement, time_step);
        let unclamped = self.gains.proportional * error + integral - self.gains.derivative * filtered_derivative;
        if !(unclamped.is_finite() && integral.is_finite() && filtered_derivative.is_finite()) {
            return Err(ControlError::NonFinite);
        }
        self.state = State {
            integral,
            filtered_derivative,
            previous_measurement: Some(measurement),
        };
        Ok(self.limits.clamp(unclamped))
    }

    fn reset(&mut self) {
        self.state = State::default();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn limits() -> OutputLimits<f64> {
        OutputLimits::symmetric(100.0).unwrap()
    }

    fn pid(proportional: f64, integral: f64, derivative: f64) -> Pid<f64> {
        Pid::new(Gains::parallel(proportional, integral, derivative).unwrap(), limits())
    }

    #[test]
    fn proportional_only() {
        let mut controller = pid(3.0, 0.0, 0.0);
        assert_eq!(controller.update(&2.0, &0.5, 0.1).unwrap(), 4.5);
    }

    #[test]
    fn integral_accumulates_gain_times_error() {
        let mut controller = pid(0.0, 2.0, 0.0);
        for expected in [0.2, 0.4, 0.6] {
            let command = controller.update(&1.0, &0.0, 0.1).unwrap();
            assert!((command - expected).abs() < 1e-12);
        }
    }

    #[test]
    fn derivative_acts_on_measurement_without_setpoint_kick() {
        let mut controller = pid(0.0, 0.0, 1.0);
        assert_eq!(controller.update(&0.0, &0.0, 0.1).unwrap(), 0.0);
        // A setpoint step with a constant measurement leaves the derivative term at zero.
        assert_eq!(controller.update(&10.0, &0.0, 0.1).unwrap(), 0.0);
        // Measurement rising at 1/s pushes the command down by k_d · 1.
        let command = controller.update(&10.0, &0.1, 0.1).unwrap();
        assert!((command + 1.0).abs() < 1e-12);
    }

    #[test]
    fn derivative_filter_matches_backward_euler() {
        let gains = Gains::parallel(0.0, 0.0, 1.0).unwrap();
        let mut controller = Pid::builder(gains, limits()).derivative_filter(0.1).build().unwrap();
        controller.update(&0.0, &0.0, 0.1).unwrap();
        // Ramp y = t: D_k = (0.1 D_{k-1} + 0.1) / 0.2 converges to 1 as 1 - 2^{-k}.
        let mut measurement = 0.0;
        let mut expected = 0.0;
        for _ in 0..10 {
            measurement += 0.1;
            expected = 0.5 * expected + 0.5;
            let command = controller.update(&0.0, &measurement, 0.1).unwrap();
            assert!((command + expected).abs() < 1e-12);
        }
    }

    #[test]
    fn output_is_clamped() {
        let mut controller = Pid::new(
            Gains::parallel(10.0, 0.0, 0.0).unwrap(),
            OutputLimits::new(-1.0, 2.0).unwrap(),
        );
        assert_eq!(controller.update(&1.0, &0.0, 0.1).unwrap(), 2.0);
        assert_eq!(controller.update(&-1.0, &0.0, 0.1).unwrap(), -1.0);
    }

    #[test]
    fn errors_leave_state_unchanged() {
        let mut controller = pid(1.0, 1.0, 1.0);
        controller.update(&1.0, &0.0, 0.1).unwrap();
        let before = controller;
        assert_eq!(controller.update(&f64::NAN, &0.0, 0.1), Err(ControlError::NonFinite));
        assert_eq!(
            controller.update(&1.0, &f64::INFINITY, 0.1),
            Err(ControlError::NonFinite)
        );
        assert_eq!(controller.update(&1.0, &0.0, f64::NAN), Err(ControlError::NonFinite));
        assert_eq!(controller.update(&1.0, &0.0, 0.0), Err(ControlError::InvalidParameter));
        assert_eq!(controller.update(&1.0, &0.0, -0.1), Err(ControlError::InvalidParameter));
        assert_eq!(
            controller.update(&f64::MAX, &-f64::MAX, 0.1),
            Err(ControlError::NonFinite)
        );
        assert_eq!(controller, before);
    }

    #[test]
    fn reset_clears_state() {
        let mut controller = pid(1.0, 1.0, 1.0);
        let fresh = controller;
        controller.update(&1.0, &0.0, 0.1).unwrap();
        controller.update(&1.0, &0.5, 0.1).unwrap();
        controller.reset();
        assert_eq!(controller, fresh);
    }

    #[test]
    fn ideal_form_validation() {
        assert_eq!(Gains::ideal(1.0, f64::NAN, 0.0), Err(ControlError::NonFinite));
        assert_eq!(Gains::ideal(1.0, 1.0, -0.1), Err(ControlError::InvalidParameter));
        assert_eq!(
            Gains::ideal(2.0_f32, 0.5, 0.0).unwrap(),
            Gains::parallel(2.0, 4.0, 0.0).unwrap()
        );
    }

    #[test]
    fn builder_rejects_non_finite_filter() {
        let gains = Gains::parallel(1.0, 0.0, 0.0).unwrap();
        let built = Pid::builder(gains, limits()).derivative_filter(f64::NAN).build();
        assert_eq!(built, Err(ControlError::NonFinite));
    }

    #[test]
    fn works_with_f32() {
        let mut controller = Pid::new(
            Gains::parallel(1.0_f32, 0.0, 0.0).unwrap(),
            OutputLimits::symmetric(1.0).unwrap(),
        );
        assert_eq!(controller.update(&0.5, &0.0, 0.01).unwrap(), 0.5);
    }

    #[test]
    fn accessors_return_settings() {
        let gains = Gains::parallel(1.0, 2.0, 3.0).unwrap();
        assert_eq!(
            (gains.proportional(), gains.integral(), gains.derivative()),
            (1.0, 2.0, 3.0)
        );
        let controller = Pid::builder(gains, limits()).derivative_filter(0.5).build().unwrap();
        assert_eq!(controller.gains(), gains);
        assert_eq!(controller.limits(), limits());
        assert_eq!(controller.derivative_filter(), 0.5);
    }

    #[test]
    fn rejects_bad_gains_and_filter() {
        assert_eq!(Gains::parallel(1.0, f64::INFINITY, 0.0), Err(ControlError::NonFinite));
        let gains = Gains::parallel(1.0, 0.0, 0.0).unwrap();
        let built = Pid::builder(gains, limits()).derivative_filter(-0.1).build();
        assert_eq!(built, Err(ControlError::InvalidParameter));
    }
}
