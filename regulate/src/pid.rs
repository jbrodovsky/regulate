//! PID control (tier 1).
//!
//! A discrete PID controller with derivative on measurement, a first-order filter on the
//! derivative term, output and rate limits, anti-windup and bumpless transfer. With tracking
//! error $e_k = r_k - y_k$:
//!
//! ```math
//! \begin{aligned}
//! I_k &= I_{k-1} + k_i e_k \Delta t_k \\
//! D_k &= \frac{T_f D_{k-1} + (y_k - y_{k-1})}{T_f + \Delta t_k} \\
//! v_k &= k_p e_k + I_k - k_d D_k \\
//! u_k &= \operatorname{clamp}\left(
//!     \operatorname{clamp}(v_k,\ u_{k-1} - R \Delta t_k,\ u_{k-1} + R \Delta t_k),
//!     \ u_{\min},\ u_{\max}\right)
//! \end{aligned}
//! ```
//!
//! $D_k$ is the backward-Euler discretization of the filter $T_f \dot{D} + D = \dot{y}$, so a
//! filter time constant $T_f = 0$ gives the raw finite difference. The derivative acts on the
//! measurement, not the error, so a setpoint step does not kick the output. The first update
//! after construction or [`reset`](crate::Controller::reset) has no previous measurement or
//! command, so its derivative term is zero and its rate limit is skipped.
//!
//! When $u_k \ne v_k$ the output is saturated, and the [`AntiWindup`] scheme corrects $I_k$.
//! The integrator accumulates $k_i e \Delta t$ rather than $e \Delta t$, so changing $k_i$ on
//! the fly does not bump the output, and [`Pid::track`] back-solves it while another source
//! drives the actuator, so switching back to automatic is bumpless.
//!
//! In a [`Cascade`](crate::loops::Cascade), a [`Pid`] works as either loop. As the inner loop it
//! reports which limit held its command, through [`Saturating`]. As the outer loop,
//! [`Inhibit::inhibit`] holds its integrator for one update in the direction the inner loop
//! cannot follow: $I_k = I_{k-1}$ whenever $k_i e_k \Delta t_k > 0$ while the inner loop is held at
//! its upper limit, or $k_i e_k \Delta t_k < 0$ while it is held at its lower limit. The
//! anti-windup scheme then acts on the controller's own saturation as before.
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

use crate::limits::{Saturating, Saturation};
use crate::loops::{Inhibit, Interpolate};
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
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "serde",
    serde(try_from = "GainsFields<T>", bound(deserialize = "T: serde::Deserialize<'de>"))
)]
pub struct Gains<T: Real> {
    proportional: T,
    integral: T,
    derivative: T,
}

/// The serialized fields of [`Gains`], checked by its constructor on the way in.
#[cfg(feature = "serde")]
#[derive(serde::Deserialize)]
struct GainsFields<T> {
    proportional: T,
    integral: T,
    derivative: T,
}

#[cfg(feature = "serde")]
impl<T: Real> TryFrom<GainsFields<T>> for Gains<T> {
    type Error = ControlError;

    fn try_from(fields: GainsFields<T>) -> Result<Self, ControlError> {
        Self::parallel(fields.proportional, fields.integral, fields.derivative)
    }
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

impl<T: Real> Interpolate<T> for Gains<T> {
    fn interpolate(&self, other: &Self, fraction: T) -> Result<Self, ControlError> {
        Self::parallel(
            self.proportional.interpolate(&other.proportional, fraction)?,
            self.integral.interpolate(&other.integral, fraction)?,
            self.derivative.interpolate(&other.derivative, fraction)?,
        )
    }
}

/// How the integrator is kept from winding up while the output saturates.
///
/// Saturation here means the final command $u_k$ (after output and rate limits) differs from
/// the unsaturated law $v_k = k_p e_k + I_k - k_d D_k$.
///
/// The enum is `#[non_exhaustive]`: a new scheme can come without a breaking change, so a `match`
/// needs a wildcard arm.
///
/// # Examples
///
/// ```
/// use regulate::pid::{AntiWindup, Gains, Pid};
/// use regulate::{ControlError, OutputLimits};
///
/// let pid = Pid::builder(Gains::parallel(1.0, 1.0, 0.0)?, OutputLimits::symmetric(1.0)?)
///     .anti_windup(AntiWindup::BackCalculation { tracking_time: 0.5 })
///     .build()?;
/// assert_eq!(pid.anti_windup(), AntiWindup::BackCalculation { tracking_time: 0.5 });
/// # Ok::<(), ControlError>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[non_exhaustive]
pub enum AntiWindup<T: Real> {
    /// Conditional integration, the default.
    ///
    /// While the output saturates and the error would drive it further into saturation, the
    /// integrator advances only as far as takes the command to the limit, and holds its value once
    /// the command is there.
    #[default]
    Clamping,
    /// Back-calculation with tracking time constant $T_t$, in seconds.
    ///
    /// The saturation excess bleeds the integrator off:
    ///
    /// ```math
    /// I_k = I_{k-1} + k_i e_k \Delta t_k + \frac{\Delta t_k}{T_t + \Delta t_k} (u_k - v_k)
    /// ```
    ///
    /// The factor $\Delta t / (T_t + \Delta t)$ is the backward-Euler form of $\Delta t / T_t$:
    /// the two agree for $\Delta t \ll T_t$, and unlike the forward form it never overcorrects,
    /// so the integrator stays stable for any time step. A common choice is
    /// $T_t = \sqrt{T_i T_d}$.
    ///
    /// With $k_i = 0$ there is no windup to undo and no integral action to recover from the bleed, so
    /// $I_k$ is held, as under [`Clamping`](Self::Clamping).
    BackCalculation {
        /// The tracking time constant $T_t > 0$, in seconds.
        tracking_time: T,
    },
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
///     .rate_limit(10.0)
///     .build()?;
/// assert_eq!(pid.derivative_filter(), 0.02);
/// assert_eq!(pid.rate_limit(), Some(10.0));
/// # Ok::<(), ControlError>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PidBuilder<T: Real> {
    gains: Gains<T>,
    limits: OutputLimits<T>,
    derivative_filter: T,
    rate_limit: Option<T>,
    anti_windup: AntiWindup<T>,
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

    /// Limits how fast the command may change, $\lvert u_k - u_{k-1} \rvert \le R \Delta t_k$.
    ///
    /// The default is no rate limit. The first update after construction or a reset has no
    /// previous command, so only the output limits apply to it.
    ///
    /// # Arguments
    ///
    /// * `max_rate` - $R > 0$, in output units per second, checked by [`build`](Self::build).
    ///
    /// # Returns
    ///
    /// The builder.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::pid::{Gains, Pid};
    /// use regulate::{ControlError, Controller, OutputLimits};
    ///
    /// let mut pid = Pid::builder(Gains::parallel(1.0_f64, 0.0, 0.0)?, OutputLimits::symmetric(10.0)?)
    ///     .rate_limit(2.0)
    ///     .build()?;
    /// assert_eq!(pid.update(&0.0, &0.0, 0.1)?, 0.0);
    /// // The law asks for 5, but the command may only move 2·0.1 per step.
    /// assert!((pid.update(&5.0, &0.0, 0.1)? - 0.2).abs() < 1e-12);
    /// # Ok::<(), ControlError>(())
    /// ```
    #[must_use]
    pub const fn rate_limit(mut self, max_rate: T) -> Self {
        self.rate_limit = Some(max_rate);
        self
    }

    /// Chooses the anti-windup scheme. The default is [`AntiWindup::Clamping`].
    ///
    /// # Arguments
    ///
    /// * `scheme` - The scheme, checked by [`build`](Self::build).
    ///
    /// # Returns
    ///
    /// The builder.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::pid::{AntiWindup, Gains, Pid};
    /// use regulate::{ControlError, OutputLimits};
    ///
    /// let builder = Pid::builder(Gains::parallel(1.0, 1.0, 0.0)?, OutputLimits::symmetric(1.0)?);
    /// let scheme = AntiWindup::BackCalculation { tracking_time: 0.0 };
    /// assert_eq!(builder.anti_windup(scheme).build(), Err(ControlError::InvalidParameter));
    /// # Ok::<(), ControlError>(())
    /// ```
    #[must_use]
    pub const fn anti_windup(mut self, scheme: AntiWindup<T>) -> Self {
        self.anti_windup = scheme;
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
    /// [`ControlError::NonFinite`] if $T_f$, $R$ or $T_t$ is NaN or $\pm\infty$, and
    /// [`ControlError::InvalidParameter`] if $T_f < 0$, $R \le 0$ or $T_t \le 0$.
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
        check_non_negative(self.derivative_filter)?;
        if let Some(max_rate) = self.rate_limit {
            check_positive(max_rate)?;
        }
        if let AntiWindup::BackCalculation { tracking_time } = self.anti_windup {
            check_positive(tracking_time)?;
        }
        Ok(Pid {
            gains: self.gains,
            limits: self.limits,
            derivative_filter: self.derivative_filter,
            rate_limit: self.rate_limit,
            anti_windup: self.anti_windup,
            state: State::default(),
        })
    }
}

/// Checks that a parameter is finite and not negative.
fn check_non_negative<T: Real>(value: T) -> Result<(), ControlError> {
    if !value.is_finite() {
        return Err(ControlError::NonFinite);
    }
    if value < T::ZERO {
        return Err(ControlError::InvalidParameter);
    }
    Ok(())
}

/// Checks that a parameter is finite and strictly positive.
fn check_positive<T: Real>(value: T) -> Result<(), ControlError> {
    check_non_negative(value)?;
    if value == T::ZERO {
        return Err(ControlError::InvalidParameter);
    }
    Ok(())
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
    /// The previous command $u_{k-1}$, `None` before the first update.
    previous_output: Option<T>,
    /// Which limit, if any, held $u_{k-1}$.
    saturation: Saturation,
    /// The direction the next update must not integrate in, from [`Inhibit::inhibit`].
    inhibited: Saturation,
}

/// The parts of one step of the law, before anti-windup.
struct Terms<T> {
    error: T,
    /// $k_p e_k - k_d D_k + u_{\text{ff}}$: everything except the integral.
    non_integral: T,
    filtered_derivative: T,
}

/// The integrator and commands of one step, after anti-windup.
struct Step<T> {
    /// $I_k$.
    integral: T,
    /// $u_k$.
    output: T,
    /// $v_k$, what the law asked for before anti-windup.
    requested: T,
}

/// A discrete PID controller with derivative on measurement, a filter and output limits.
///
/// See the [module docs](self) for the control law, and [`Pid::builder`] for the derivative
/// filter, rate limit and anti-windup scheme.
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
    rate_limit: Option<T>,
    anti_windup: AntiWindup<T>,
    state: State<T>,
}

impl<T: Real> Pid<T> {
    /// Creates a PID controller with default settings.
    ///
    /// The defaults are no derivative filter, no rate limit, and [`AntiWindup::Clamping`].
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
            rate_limit: None,
            anti_windup: AntiWindup::Clamping,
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
            rate_limit: None,
            anti_windup: AntiWindup::Clamping,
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

    /// Replaces the gains, for example from a [`Schedule`](crate::loops::Schedule).
    ///
    /// The change is bumpless in the integral term, because the integrator stores
    /// $k_i \int e \mathrm{d}t$ rather than $\int e \mathrm{d}t$. The proportional and derivative terms
    /// change at once.
    ///
    /// # Arguments
    ///
    /// * `gains` - The new gains $k_p$, $k_i$, $k_d$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::pid::{Gains, Pid};
    /// use regulate::{ControlError, Controller, OutputLimits};
    ///
    /// let mut pid = Pid::new(Gains::parallel(0.0, 1.0, 0.0)?, OutputLimits::symmetric(10.0)?);
    /// let before = pid.update(&1.0, &0.0, 1.0)?; // I = 1
    /// pid.set_gains(Gains::parallel(0.0, 5.0, 0.0)?);
    /// // The stored integral carries over; only the new increment uses k_i = 5.
    /// assert_eq!(pid.update(&1.0, &0.0, 1.0)?, before + 5.0);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn set_gains(&mut self, gains: Gains<T>) {
        self.gains = gains;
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

    /// Returns the rate limit $R$, in output units per second, if one is set.
    ///
    /// # Returns
    ///
    /// $R$, or `None`.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::pid::{Gains, Pid};
    /// use regulate::{ControlError, OutputLimits};
    ///
    /// let pid = Pid::new(Gains::parallel(1.0, 0.0, 0.0)?, OutputLimits::symmetric(1.0)?);
    /// assert_eq!(pid.rate_limit(), None);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn rate_limit(&self) -> Option<T> {
        self.rate_limit
    }

    /// Returns the anti-windup scheme.
    ///
    /// # Returns
    ///
    /// The scheme.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::pid::{AntiWindup, Gains, Pid};
    /// use regulate::{ControlError, OutputLimits};
    ///
    /// let pid = Pid::new(Gains::parallel(1.0, 1.0, 0.0)?, OutputLimits::symmetric(1.0)?);
    /// assert_eq!(pid.anti_windup(), AntiWindup::Clamping);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn anti_windup(&self) -> AntiWindup<T> {
        self.anti_windup
    }

    /// Follows a command applied by someone else, so a later switch to automatic is bumpless.
    ///
    /// Call it every step while the loop is in manual (or driven by another controller). It
    /// updates the derivative filter and back-solves the integrator so the law would have
    /// produced the applied command:
    ///
    /// ```math
    /// I_k = u_k - k_p e_k + k_d D_k
    /// ```
    ///
    /// The applied command is clamped to the output limits first, since the actuator cannot
    /// exceed them either. The next [`update`](Controller::update) then starts from $u_k$. If
    /// the loop will resume with feedforward, use [`track_with_feedforward`](Self::track_with_feedforward)
    /// instead, or the first automatic command is off by $u_{\text{ff}}$.
    ///
    /// With $k_i = 0$ nothing integrates afterwards, so $I_k$ stays as a fixed bias (a manual
    /// reset) until the next `track` or [`reset`](Controller::reset), under either [`AntiWindup`]
    /// scheme.
    ///
    /// # Arguments
    ///
    /// * `setpoint` - The reference $r_k$.
    /// * `measurement` - The measurement $y_k$.
    /// * `applied_output` - The command $u_k$ actually sent to the actuator.
    /// * `time_step` - The time $\Delta t_k$ since the previous call, in seconds.
    ///
    /// # Returns
    ///
    /// `Ok(())` once the controller has taken on the applied command.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if an input is NaN or $\pm\infty$ or the integrator would
    /// be, and [`ControlError::InvalidParameter`] if `time_step` is not positive. The state is
    /// unchanged on error.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::pid::{Gains, Pid};
    /// use regulate::{ControlError, Controller, OutputLimits};
    ///
    /// let mut pid = Pid::new(Gains::parallel(2.0_f64, 1.0, 0.0)?, OutputLimits::symmetric(10.0)?);
    /// // An operator holds the valve at 3 while the error is 0.5.
    /// pid.track(1.0, 0.5, 3.0, 0.1)?;
    /// // Back in automatic, the command continues from 3 instead of jumping to 2·0.5.
    /// let command = pid.update(&1.0, &0.5, 0.1)?;
    /// assert!((command - 3.05).abs() < 1e-12);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn track(&mut self, setpoint: T, measurement: T, applied_output: T, time_step: T) -> Result<(), ControlError> {
        self.track_with_feedforward(setpoint, measurement, T::ZERO, applied_output, time_step)
    }

    /// Follows an applied command with feedforward active, so resuming automatic is bumpless.
    ///
    /// This is [`track`](Self::track) for a loop that resumes with
    /// [`update_with_feedforward`](Self::update_with_feedforward): the feedforward is taken out
    /// of the back-solved integrator, since the law will add it back:
    ///
    /// ```math
    /// I_k = u_k - k_p e_k + k_d D_k - u_{\text{ff}, k}
    /// ```
    ///
    /// # Arguments
    ///
    /// * `setpoint` - The reference $r_k$.
    /// * `measurement` - The measurement $y_k$.
    /// * `feedforward` - The feedforward command $u_{\text{ff}, k}$ the law will add.
    /// * `applied_output` - The command $u_k$ actually sent to the actuator.
    /// * `time_step` - The time $\Delta t_k$ since the previous call, in seconds.
    ///
    /// # Returns
    ///
    /// `Ok(())` once the controller has taken on the applied command.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if an input is NaN or $\pm\infty$ or the integrator would
    /// be, and [`ControlError::InvalidParameter`] if `time_step` is not positive. The state is
    /// unchanged on error.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::pid::{Gains, Pid};
    /// use regulate::{ControlError, OutputLimits};
    ///
    /// let mut pid = Pid::new(Gains::parallel(2.0_f64, 1.0, 0.0)?, OutputLimits::symmetric(10.0)?);
    /// // An operator holds the valve at 3 while the error is 0.5 and the feedforward is 1.
    /// pid.track_with_feedforward(1.0, 0.5, 1.0, 3.0, 0.1)?;
    /// // Back in automatic, the command continues from 3, plus the new k_i e Δt = 0.05.
    /// let command = pid.update_with_feedforward(1.0, 0.5, 1.0, 0.1)?;
    /// assert!((command - 3.05).abs() < 1e-12);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn track_with_feedforward(
        &mut self,
        setpoint: T,
        measurement: T,
        feedforward: T,
        applied_output: T,
        time_step: T,
    ) -> Result<(), ControlError> {
        check_inputs(setpoint, measurement, time_step)?;
        check_finite(&[feedforward, applied_output])?;
        let mut terms = self.terms(setpoint, measurement, time_step);
        terms.non_integral += feedforward;
        let output = self.limits.clamp(applied_output);
        let integral = output - terms.non_integral;
        check_finite(&[integral, terms.filtered_derivative])?;
        let saturation = Saturation::from_commands(applied_output, output);
        self.commit(integral, &terms, measurement, output, saturation);
        Ok(())
    }

    /// Advances the law by one step with a feedforward term added before saturation.
    ///
    /// ```math
    /// v_k = k_p e_k + I_k - k_d D_k + u_{\text{ff}, k}
    /// ```
    ///
    /// The output and rate limits and the anti-windup scheme act on the total, so a large
    /// feedforward term cannot wind up the integrator. Compute $u_{\text{ff}}$ with
    /// [`Feedforward`](crate::loops::Feedforward) or your own model.
    /// [`update`](Controller::update) is this method with $u_{\text{ff}} = 0$, and
    /// [`track_with_feedforward`](Self::track_with_feedforward) is its manual-mode counterpart.
    ///
    /// # Arguments
    ///
    /// * `setpoint` - The reference $r_k$.
    /// * `measurement` - The measurement $y_k$.
    /// * `feedforward` - The feedforward command $u_{\text{ff}, k}$.
    /// * `time_step` - The time $\Delta t_k$ since the previous update, in seconds.
    ///
    /// # Returns
    ///
    /// The bounded command $u_k$.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if an input is NaN or $\pm\infty$ or the result would be, and
    /// [`ControlError::InvalidParameter`] if `time_step` is not positive. The state is unchanged
    /// on error.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::pid::{Gains, Pid};
    /// use regulate::{ControlError, OutputLimits};
    ///
    /// let mut pid = Pid::new(Gains::parallel(1.0, 0.0, 0.0)?, OutputLimits::symmetric(2.0)?);
    /// assert_eq!(pid.update_with_feedforward(1.0, 0.5, 1.0, 0.01)?, 1.5);
    /// assert_eq!(pid.update_with_feedforward(1.0, 0.5, 5.0, 0.01)?, 2.0); // saturated
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn update_with_feedforward(
        &mut self,
        setpoint: T,
        measurement: T,
        feedforward: T,
        time_step: T,
    ) -> Result<T, ControlError> {
        check_inputs(setpoint, measurement, time_step)?;
        check_finite(&[feedforward])?;
        let mut terms = self.terms(setpoint, measurement, time_step);
        terms.non_integral += feedforward;
        let step = self.integrate(&terms, time_step);
        let Step { integral, output, .. } = step;
        check_finite(&[
            // Clamping can bring an overflowed integrator back into range, but not this.
            step.requested,
            terms.non_integral + integral,
            integral,
            output,
            terms.filtered_derivative,
        ])?;
        // Judged on what the law asked for, before anti-windup took any of it back.
        let saturation = Saturation::from_commands(step.requested, output);
        self.commit(integral, &terms, measurement, output, saturation);
        Ok(output)
    }

    /// Returns the error and the proportional and derivative terms of step $k$.
    fn terms(&self, setpoint: T, measurement: T, time_step: T) -> Terms<T> {
        let error = setpoint - measurement;
        let filtered_derivative = self.filtered_derivative(measurement, time_step);
        Terms {
            error,
            non_integral: self.gains.proportional * error - self.gains.derivative * filtered_derivative,
            filtered_derivative,
        }
    }

    /// Returns $D_k$, the filtered derivative of the measurement.
    fn filtered_derivative(&self, measurement: T, time_step: T) -> T {
        let Some(previous) = self.state.previous_measurement else {
            return T::ZERO;
        };
        let filter = self.derivative_filter;
        (filter * self.state.filtered_derivative + (measurement - previous)) / (filter + time_step)
    }

    /// Applies the rate limit around $u_{k-1}$, then the output limits.
    fn saturate(&self, unsaturated: T, time_step: T) -> T {
        let rate_limited = match (self.rate_limit, self.state.previous_output) {
            (Some(max_rate), Some(previous)) => {
                let max_change = max_rate * time_step;
                Real::clamp(unsaturated, previous - max_change, previous + max_change)
            }
            _ => unsaturated,
        };
        self.limits.clamp(rate_limited)
    }

    /// Returns the integrator $I_k$ and command $u_k$ after any inhibition and anti-windup, with
    /// the command $v_k$ the law asked for.
    fn integrate(&self, terms: &Terms<T>, time_step: T) -> Step<T> {
        let increment = self.gains.integral * terms.error * time_step;
        let inhibited = match self.state.inhibited {
            Saturation::Upper => increment > T::ZERO,
            Saturation::Lower => increment < T::ZERO,
            Saturation::Unsaturated => false,
        };
        let integral = if inhibited {
            self.state.integral
        } else {
            self.state.integral + increment
        };
        let unsaturated = terms.non_integral + integral;
        let output = self.saturate(unsaturated, time_step);
        match self.anti_windup {
            AntiWindup::Clamping => {
                let excess = unsaturated - output;
                let winding_up = self.gains.integral * terms.error * excess > T::ZERO;
                let integral = if winding_up {
                    // Integrate only as far as the command reaches the limit, and never back.
                    let reaching = output - terms.non_integral;
                    let previous = self.state.integral;
                    if excess > T::ZERO {
                        Real::min(Real::max(reaching, previous), integral)
                    } else {
                        Real::max(Real::min(reaching, previous), integral)
                    }
                } else {
                    integral
                };
                Step {
                    integral,
                    output,
                    requested: unsaturated,
                }
            }
            AntiWindup::BackCalculation { tracking_time } => {
                let bleed = if self.gains.integral == T::ZERO {
                    // Nothing winds up without integral action, and nothing would undo the bleed.
                    T::ZERO
                } else {
                    (output - unsaturated) * time_step / (tracking_time + time_step)
                };
                Step {
                    integral: integral + bleed,
                    output,
                    requested: unsaturated,
                }
            }
        }
    }

    /// Writes the new state and lifts any inhibition. Call only after every check has passed.
    const fn commit(&mut self, integral: T, terms: &Terms<T>, measurement: T, output: T, saturation: Saturation) {
        self.state = State {
            integral,
            filtered_derivative: terms.filtered_derivative,
            previous_measurement: Some(measurement),
            previous_output: Some(output),
            saturation,
            inhibited: Saturation::Unsaturated,
        };
    }
}

/// Checks that the inputs to an update are finite and the time step is positive.
fn check_inputs<T: Real>(setpoint: T, measurement: T, time_step: T) -> Result<(), ControlError> {
    check_finite(&[setpoint, measurement, time_step])?;
    if time_step <= T::ZERO {
        return Err(ControlError::InvalidParameter);
    }
    Ok(())
}

/// Returns [`ControlError::NonFinite`] if any value is NaN or $\pm\infty$.
fn check_finite<T: Real>(values: &[T]) -> Result<(), ControlError> {
    if values.iter().all(|value| value.is_finite()) {
        Ok(())
    } else {
        Err(ControlError::NonFinite)
    }
}

impl<T: Real> Controller for Pid<T> {
    type Scalar = T;
    type Setpoint = T;
    type Measurement = T;
    type Output = T;

    fn update(&mut self, setpoint: &T, measurement: &T, time_step: T) -> Result<T, ControlError> {
        self.update_with_feedforward(*setpoint, *measurement, T::ZERO, time_step)
    }

    fn reset(&mut self) {
        self.state = State::default();
    }
}

impl<T: Real> Saturating for Pid<T> {
    fn saturation(&self) -> Saturation {
        self.state.saturation
    }
}

impl<T: Real> Inhibit for Pid<T> {
    fn inhibit(&mut self, direction: Saturation) {
        self.state.inhibited = direction;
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

    fn saturating(scheme: AntiWindup<f64>) -> Pid<f64> {
        let gains = Gains::parallel(1.0, 1.0, 0.0).unwrap();
        let limits = OutputLimits::symmetric(1.0).unwrap();
        Pid::builder(gains, limits).anti_windup(scheme).build().unwrap()
    }

    #[test]
    fn rate_limit_bounds_each_change() {
        let gains = Gains::parallel(10.0, 0.0, 0.0).unwrap();
        let mut controller = Pid::builder(gains, limits()).rate_limit(5.0).build().unwrap();
        // The first update has no previous command, so only the output limits apply.
        assert_eq!(controller.update(&1.0, &0.0, 0.1).unwrap(), 10.0);
        let down = controller.update(&-1.0, &0.0, 0.1).unwrap();
        assert!((down - 9.5).abs() < 1e-12);
        let down = controller.update(&-1.0, &0.0, 0.2).unwrap();
        assert!((down - 8.5).abs() < 1e-12);
    }

    #[test]
    fn clamping_holds_the_integrator_while_saturated() {
        let mut controller = saturating(AntiWindup::Clamping);
        for _ in 0..100 {
            assert_eq!(controller.update(&5.0, &0.0, 0.1).unwrap(), 1.0);
        }
        assert_eq!(controller.state.integral, 0.0);
        // Error reverses: the output leaves saturation at once.
        let command = controller.update(&-0.5, &0.0, 0.1).unwrap();
        assert!((command + 0.55).abs() < 1e-12);
    }

    #[test]
    fn clamping_integrates_out_of_saturation() {
        let mut controller = saturating(AntiWindup::Clamping);
        controller.state.integral = 0.9;
        // Saturated high, but the error is negative, so integrating unwinds and is allowed.
        controller.update(&-0.2, &0.0, 0.1).unwrap();
        assert!((controller.state.integral - 0.88).abs() < 1e-12);
    }

    #[test]
    fn back_calculation_bounds_the_integrator() {
        let mut controller = saturating(AntiWindup::BackCalculation { tracking_time: 0.5 });
        for _ in 0..1_000 {
            assert_eq!(controller.update(&5.0, &0.0, 0.01).unwrap(), 1.0);
        }
        // Steady state: k_i e dt = (v - u) dt / (T_t + dt) with v = k_p e + I + k_i e dt, so
        // I = u + T_t k_i e - k_p e = 1 + 2.5 - 5.
        assert!((controller.state.integral + 1.5).abs() < 1e-6);
    }

    #[test]
    fn slow_back_calculation_lets_the_integrator_grow() {
        // Control for the test above: with T_t huge, the integrator approaches the raw sum, 50.
        let mut controller = saturating(AntiWindup::BackCalculation { tracking_time: 1e6 });
        for _ in 0..1_000 {
            controller.update(&5.0, &0.0, 0.01).unwrap();
        }
        assert!(controller.state.integral > 40.0);
    }

    #[test]
    fn track_makes_the_switch_bumpless() {
        let gains = Gains::parallel(2.0, 0.5, 0.3).unwrap();
        let mut controller = Pid::builder(gains, limits()).derivative_filter(0.05).build().unwrap();
        let mut measurement = 0.0;
        for _ in 0..50 {
            measurement += 0.01;
            controller.track(1.0, measurement, 4.0, 0.1).unwrap();
        }
        // The measurement keeps ramping, so the filtered derivative has converged. The first
        // automatic command moves from 4 only by the proportional change k_p (-0.01) and the
        // new integral increment k_i e dt: no bump.
        measurement += 0.01;
        let command = controller.update(&1.0, &measurement, 0.1).unwrap();
        let expected = 4.0 + 2.0 * -0.01 + 0.5 * (1.0 - measurement) * 0.1;
        assert!((command - expected).abs() < 1e-12);
    }

    #[test]
    fn track_clamps_and_validates() {
        let mut controller = pid(1.0, 1.0, 0.0);
        controller.track(0.0, 0.0, 500.0, 0.1).unwrap();
        assert_eq!(controller.state.previous_output, Some(100.0));
        let before = controller;
        assert_eq!(controller.track(0.0, 0.0, f64::NAN, 0.1), Err(ControlError::NonFinite));
        assert_eq!(
            controller.track(0.0, 0.0, 1.0, 0.0),
            Err(ControlError::InvalidParameter)
        );
        assert_eq!(controller, before);
    }

    #[test]
    fn track_without_integral_action_leaves_a_fixed_bias() {
        let mut controller = pid(2.0, 0.0, 0.0);
        controller.track(1.0, 0.0, 5.0, 0.1).unwrap();
        // I = 5 - 2·1 = 3, and with k_i = 0 it stays: u = k_p e + 3 from here on.
        for (setpoint, expected) in [(1.0, 5.0), (0.0, 3.0), (-1.0, 1.0)] {
            assert_eq!(controller.update(&setpoint, &0.0, 0.1).unwrap(), expected);
        }
        controller.reset();
        assert_eq!(controller.update(&1.0, &0.0, 0.1).unwrap(), 2.0);
    }

    #[test]
    fn builder_validates_rate_and_tracking_time() {
        let gains = Gains::parallel(1.0, 1.0, 0.0).unwrap();
        let builder = Pid::builder(gains, limits());
        assert_eq!(builder.rate_limit(0.0).build(), Err(ControlError::InvalidParameter));
        assert_eq!(builder.rate_limit(f64::INFINITY).build(), Err(ControlError::NonFinite));
        let scheme = AntiWindup::BackCalculation {
            tracking_time: f64::NAN,
        };
        assert_eq!(builder.anti_windup(scheme).build(), Err(ControlError::NonFinite));
    }

    #[test]
    fn gains_interpolate_and_set_gains_is_bumpless() {
        let low = Gains::parallel(1.0, 2.0, 0.0).unwrap();
        let high = Gains::parallel(3.0, 4.0, 2.0).unwrap();
        assert_eq!(
            low.interpolate(&high, 0.5).unwrap(),
            Gains::parallel(2.0, 3.0, 1.0).unwrap()
        );
        let mut controller = pid(0.0, 1.0, 0.0);
        controller.update(&1.0, &1.0, 0.1).unwrap();
        controller.state.integral = 0.7;
        controller.set_gains(Gains::parallel(0.0, 9.0, 0.0).unwrap());
        assert_eq!(controller.state.integral, 0.7);
        assert_eq!(controller.update(&1.0, &1.0, 0.1).unwrap(), 0.7);
    }

    #[test]
    fn feedforward_is_saturated_with_the_law() {
        let gains = Gains::parallel(0.0, 1.0, 0.0).unwrap();
        let mut controller = Pid::new(gains, OutputLimits::symmetric(1.0).unwrap());
        // Feedforward alone saturates: clamping must hold the integrator.
        for _ in 0..50 {
            assert_eq!(controller.update_with_feedforward(1.0, 0.0, 2.0, 0.1).unwrap(), 1.0);
        }
        assert_eq!(controller.state.integral, 0.0);
        let before = controller;
        assert_eq!(
            controller.update_with_feedforward(1.0, 0.0, f64::NAN, 0.1),
            Err(ControlError::NonFinite)
        );
        assert_eq!(controller, before);
    }

    #[test]
    fn track_with_feedforward_makes_the_switch_bumpless() {
        let gains = Gains::parallel(2.0, 0.5, 0.0).unwrap();
        let (feedforward, applied) = (3.0, 4.0);
        let mut with = Pid::new(gains, limits());
        let mut without = with;
        with.track_with_feedforward(1.0, 0.25, feedforward, applied, 0.1)
            .unwrap();
        without.track(1.0, 0.25, applied, 0.1).unwrap();
        // Resuming with feedforward: the first command moves from 4 only by k_i e dt.
        let expected = applied + 0.5 * 0.75 * 0.1;
        let command = with.update_with_feedforward(1.0, 0.25, feedforward, 0.1).unwrap();
        assert!((command - expected).abs() < 1e-12);
        // Plain track would have bumped it by the feedforward.
        let bumped = without.update_with_feedforward(1.0, 0.25, feedforward, 0.1).unwrap();
        assert!((bumped - (expected + feedforward)).abs() < 1e-12);
        // Errors leave the state alone.
        let before = with;
        assert_eq!(
            with.track_with_feedforward(1.0, 0.25, f64::NAN, applied, 0.1),
            Err(ControlError::NonFinite)
        );
        assert_eq!(
            with.track_with_feedforward(1.0, 0.25, feedforward, applied, 0.0),
            Err(ControlError::InvalidParameter)
        );
        assert_eq!(with, before);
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

    #[test]
    fn saturation_accessors_and_zero_tracking_time() {
        let gains = Gains::parallel(1.0, 1.0, 0.0).unwrap();
        let controller = Pid::builder(gains, limits()).rate_limit(3.0).build().unwrap();
        assert_eq!(controller.rate_limit(), Some(3.0));
        assert_eq!(controller.anti_windup(), AntiWindup::Clamping);
        let scheme = AntiWindup::BackCalculation { tracking_time: 0.0 };
        let built = Pid::builder(gains, limits()).anti_windup(scheme).build();
        assert_eq!(built, Err(ControlError::InvalidParameter));
    }
    #[test]
    fn reports_saturation_from_limits_rate_limit_and_track() {
        let mut controller = saturating(AntiWindup::Clamping);
        assert_eq!(controller.saturation(), Saturation::Unsaturated);
        controller.update(&5.0, &0.0, 0.1).unwrap();
        assert_eq!(controller.saturation(), Saturation::Upper);
        controller.update(&-5.0, &0.0, 0.1).unwrap();
        assert_eq!(controller.saturation(), Saturation::Lower);
        controller.update(&0.0, &0.0, 0.1).unwrap();
        assert_eq!(controller.saturation(), Saturation::Unsaturated);
        // An error leaves the report as it was.
        controller.update(&5.0, &0.0, 0.1).unwrap();
        assert!(controller.update(&f64::NAN, &0.0, 0.1).is_err());
        assert_eq!(controller.saturation(), Saturation::Upper);
        controller.reset();
        assert_eq!(controller.saturation(), Saturation::Unsaturated);

        // A command held back by the rate limit is below what the law asked for.
        let gains = Gains::parallel(10.0, 0.0, 0.0).unwrap();
        let mut limited = Pid::builder(gains, limits()).rate_limit(5.0).build().unwrap();
        limited.update(&0.0, &0.0, 0.1).unwrap();
        limited.update(&1.0, &0.0, 0.1).unwrap();
        assert_eq!(limited.saturation(), Saturation::Upper);

        // Tracking reports whether the applied command was outside the limits.
        let mut tracking = saturating(AntiWindup::Clamping);
        tracking.track(0.0, 0.0, -3.0, 0.1).unwrap();
        assert_eq!(tracking.saturation(), Saturation::Lower);
        tracking.track(0.0, 0.0, 0.5, 0.1).unwrap();
        assert_eq!(tracking.saturation(), Saturation::Unsaturated);
    }

    #[test]
    fn inhibit_holds_the_integrator_in_one_direction_for_one_update() {
        for scheme in [AntiWindup::Clamping, AntiWindup::BackCalculation { tracking_time: 1.0 }] {
            let mut controller = Pid::builder(Gains::parallel(0.0, 1.0, 0.0).unwrap(), limits())
                .anti_windup(scheme)
                .build()
                .unwrap();
            controller.inhibit(Saturation::Upper);
            assert_eq!(controller.update(&1.0, &0.0, 0.1).unwrap(), 0.0);
            assert_eq!(controller.state.integral, 0.0);
            assert_eq!(controller.state.inhibited, Saturation::Unsaturated);
            // Lapsed: integrates again.
            assert!((controller.update(&1.0, &0.0, 0.1).unwrap() - 0.1).abs() < 1e-12);
            // An upper hold allows integration downward.
            controller.inhibit(Saturation::Upper);
            assert!(controller.update(&-1.0, &0.0, 0.1).unwrap().abs() < 1e-12);
            // A lower hold is the mirror image.
            controller.inhibit(Saturation::Lower);
            assert!(controller.update(&-1.0, &0.0, 0.1).unwrap().abs() < 1e-12);
            controller.inhibit(Saturation::Lower);
            assert!((controller.update(&1.0, &0.0, 0.1).unwrap() - 0.1).abs() < 1e-12);
            // Unsaturated lifts a pending hold.
            controller.inhibit(Saturation::Upper);
            controller.inhibit(Saturation::Unsaturated);
            assert!((controller.update(&1.0, &0.0, 0.1).unwrap() - 0.2).abs() < 1e-12);
        }
    }

    #[test]
    fn inhibit_survives_an_error_and_is_cleared_by_reset_and_track() {
        let mut controller = pid(0.0, 1.0, 0.0);
        controller.inhibit(Saturation::Upper);
        let before = controller;
        assert!(controller.update(&1.0, &0.0, -0.1).is_err());
        assert_eq!(controller, before);
        assert_eq!(controller.update(&1.0, &0.0, 0.1).unwrap(), 0.0);
        controller.inhibit(Saturation::Upper);
        controller.reset();
        assert_eq!(controller.state.inhibited, Saturation::Unsaturated);
        controller.inhibit(Saturation::Upper);
        controller.track(1.0, 0.0, 0.5, 0.1).unwrap();
        assert_eq!(controller.state.inhibited, Saturation::Unsaturated);
    }
}
