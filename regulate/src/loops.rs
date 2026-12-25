//! Loop structures (tier 1): cascaded loops, a heading loop, feedforward and gain scheduling.
//!
//! Each is built from small blocks that call each other, not a monolithic controller.
//!
//! A [`Cascade`] connects an outer controller's command to an inner controller's setpoint, such
//! as a position loop driving a speed loop. The inner loop reports its saturation
//! ([`Saturating`]) and the outer loop stops integrating in the direction the inner loop cannot
//! follow ([`Inhibit`]), so the outer integrator does not wind up while the inner loop is
//! saturated. The two loops share no types beyond the [`Saturation`] they exchange.
//!
//! A [`HeadingLoop`] is an outer loop for an angle: it turns the short way round, across ±180° too.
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
//! A position loop driving a speed loop, which drives the motor voltage:
//!
//! ```
//! use regulate::loops::Cascade;
//! use regulate::pid::{Gains, Pid};
//! use regulate::{ControlError, Controller, OutputLimits};
//!
//! let position = Pid::new(Gains::parallel(20.0_f64, 0.0, 0.0)?, OutputLimits::symmetric(400.0)?);
//! let speed = Pid::new(Gains::parallel(0.1, 1.0, 0.0)?, OutputLimits::symmetric(12.0)?);
//! let mut servo = Cascade::new(position, speed);
//! // Measurements are (angle, speed). A 1 rad error asks for 20 rad/s, then 0.1·20 + 1·20·0.001.
//! let voltage = servo.update(&1.0, &(0.0, 0.0), 1e-3)?;
//! assert!((voltage - 2.02).abs() < 1e-12);
//! # Ok::<(), ControlError>(())
//! ```
//!
//! A gain schedule:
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

use crate::limits::{Saturating, Saturation};
use crate::{ControlError, Controller, OutputLimits, Real};

/// A controller whose integral action can be held in one direction, as a cascade's outer loop.
///
/// While the inner loop of a cascade is saturated, the outer loop must not keep integrating
/// toward a setpoint the inner loop cannot follow. [`Cascade`] calls
/// [`inhibit`](Self::inhibit) with the inner loop's [`Saturation`] before each outer update; to
/// cascade by hand, make the same call.
///
/// # For implementors
///
/// The hold applies to the next successful update only. An update that returns `Err` leaves it
/// pending, like the rest of the state.
///
/// # Examples
///
/// ```
/// use regulate::limits::Saturation;
/// use regulate::loops::Inhibit;
/// use regulate::pid::{Gains, Pid};
/// use regulate::{ControlError, Controller, OutputLimits};
///
/// let mut pid = Pid::new(Gains::parallel(0.0_f64, 1.0, 0.0)?, OutputLimits::symmetric(10.0)?);
/// pid.inhibit(Saturation::Upper);
/// // A positive error would raise the integral, so this update holds it at zero.
/// assert_eq!(pid.update(&1.0, &0.0, 0.1)?, 0.0);
/// // The hold has lapsed: k_i e Δt = 0.1.
/// assert!((pid.update(&1.0, &0.0, 0.1)? - 0.1).abs() < 1e-12);
/// # Ok::<(), ControlError>(())
/// ```
pub trait Inhibit {
    /// Holds the integral action in one direction for the next update.
    ///
    /// # Arguments
    ///
    /// * `direction` - [`Saturation::Upper`] holds any integration that would raise the
    ///   command, [`Saturation::Lower`] any that would lower it, and
    ///   [`Saturation::Unsaturated`] lifts a pending hold.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::limits::Saturation;
    /// use regulate::loops::Inhibit;
    /// use regulate::pid::{Gains, Pid};
    /// use regulate::{ControlError, Controller, OutputLimits};
    ///
    /// let mut pid = Pid::new(Gains::parallel(0.0_f64, 1.0, 0.0)?, OutputLimits::symmetric(10.0)?);
    /// pid.inhibit(Saturation::Upper);
    /// // A negative error lowers the integral, which an upper hold allows: k_i e Δt = -0.1.
    /// assert!((pid.update(&-1.0, &0.0, 0.1)? + 0.1).abs() < 1e-12);
    /// # Ok::<(), ControlError>(())
    /// ```
    fn inhibit(&mut self, direction: Saturation);
}

/// Two controllers in series: the outer loop's command is the inner loop's setpoint.
///
/// ```math
/// r^{\text{in}}_k = \kappa_{\text{out}}\left(r_k, y^{\text{out}}_k\right), \qquad
/// u_k = \kappa_{\text{in}}\left(r^{\text{in}}_k, y^{\text{in}}_k\right)
/// ```
///
/// The measurement is the pair $(y^{\text{out}}, y^{\text{in}})$ and the output is the inner
/// loop's command. Before each outer update the cascade passes the inner loop's saturation from
/// its previous update to [`Inhibit::inhibit`], so the outer integrator stops winding up while
/// the inner loop cannot follow. Both loops run at the same rate; for a slower outer loop, make
/// the same calls by hand at its rate.
///
/// A cascade is itself [`Saturating`] and [`Inhibit`], so cascades nest: a position loop can
/// drive a cascaded speed and current loop. An `update` that returns `Err` leaves both loops
/// unchanged.
///
/// # Invariant
///
/// The inner loop is direct-acting: raising its setpoint raises its command, as it does for a
/// [`Pid`](crate::pid::Pid) with non-negative gains. For a reverse-acting inner loop, the outer
/// integrator would be held in the wrong direction.
///
/// # Examples
///
/// ```
/// use regulate::loops::Cascade;
/// use regulate::pid::{Gains, Pid};
/// use regulate::{ControlError, Controller, OutputLimits};
///
/// // An outer loop on position commands a speed, and an inner loop on speed commands a force.
/// let outer = Pid::new(Gains::parallel(2.0_f64, 0.0, 0.0)?, OutputLimits::symmetric(5.0)?);
/// let inner = Pid::new(Gains::parallel(3.0, 0.0, 0.0)?, OutputLimits::symmetric(1.0)?);
/// let mut cascade = Cascade::new(outer, inner);
/// // A position error of 0.25 asks for speed 0.5; at speed 0.2 that asks for force 3·0.3.
/// let force = cascade.update(&1.0, &(0.75, 0.2), 0.01)?;
/// assert!((force - 0.9).abs() < 1e-12);
/// # Ok::<(), ControlError>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Cascade<Outer, Inner> {
    outer: Outer,
    inner: Inner,
    /// A hold requested through [`Inhibit::inhibit`] for the next update.
    inhibited: Saturation,
}

impl<Outer, Inner> Cascade<Outer, Inner> {
    /// Connects an outer controller's command to an inner controller's setpoint.
    ///
    /// # Arguments
    ///
    /// * `outer` - The outer controller $\kappa_{\text{out}}$, whose command is the inner setpoint.
    /// * `inner` - The inner controller $\kappa_{\text{in}}$, whose command is the output.
    ///
    /// # Returns
    ///
    /// The cascade, with both controllers as given.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::loops::Cascade;
    /// use regulate::pid::{Gains, Pid};
    /// use regulate::{ControlError, OutputLimits};
    ///
    /// let outer = Pid::new(Gains::parallel(2.0, 0.0, 0.0)?, OutputLimits::symmetric(5.0)?);
    /// let inner = Pid::new(Gains::parallel(3.0, 0.0, 0.0)?, OutputLimits::symmetric(1.0)?);
    /// let cascade = Cascade::new(outer, inner);
    /// assert_eq!(cascade.inner(), &inner);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn new(outer: Outer, inner: Inner) -> Self {
        Self {
            outer,
            inner,
            inhibited: Saturation::Unsaturated,
        }
    }

    /// Returns the outer controller.
    ///
    /// # Returns
    ///
    /// The outer controller $\kappa_{\text{out}}$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::loops::Cascade;
    /// use regulate::pid::{Gains, Pid};
    /// use regulate::{ControlError, OutputLimits};
    ///
    /// let outer = Pid::new(Gains::parallel(2.0, 0.0, 0.0)?, OutputLimits::symmetric(5.0)?);
    /// let inner = Pid::new(Gains::parallel(3.0, 0.0, 0.0)?, OutputLimits::symmetric(1.0)?);
    /// assert_eq!(Cascade::new(outer, inner).outer().gains().proportional(), 2.0);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn outer(&self) -> &Outer {
        &self.outer
    }

    /// Returns the inner controller.
    ///
    /// # Returns
    ///
    /// The inner controller $\kappa_{\text{in}}$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::loops::Cascade;
    /// use regulate::pid::{Gains, Pid};
    /// use regulate::{ControlError, OutputLimits};
    ///
    /// let outer = Pid::new(Gains::parallel(2.0, 0.0, 0.0)?, OutputLimits::symmetric(5.0)?);
    /// let inner = Pid::new(Gains::parallel(3.0, 0.0, 0.0)?, OutputLimits::symmetric(1.0)?);
    /// assert_eq!(Cascade::new(outer, inner).inner().limits().upper(), 1.0);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn inner(&self) -> &Inner {
        &self.inner
    }

    /// Returns the outer controller for changes such as new gains.
    ///
    /// # Returns
    ///
    /// The outer controller, mutably.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::loops::Cascade;
    /// use regulate::pid::{Gains, Pid};
    /// use regulate::{ControlError, OutputLimits};
    ///
    /// let outer = Pid::new(Gains::parallel(2.0, 0.0, 0.0)?, OutputLimits::symmetric(5.0)?);
    /// let inner = Pid::new(Gains::parallel(3.0, 0.0, 0.0)?, OutputLimits::symmetric(1.0)?);
    /// let mut cascade = Cascade::new(outer, inner);
    /// cascade.outer_mut().set_gains(Gains::parallel(4.0, 0.0, 0.0)?);
    /// assert_eq!(cascade.outer().gains().proportional(), 4.0);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn outer_mut(&mut self) -> &mut Outer {
        &mut self.outer
    }

    /// Returns the inner controller for changes such as new gains.
    ///
    /// # Returns
    ///
    /// The inner controller, mutably.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::loops::Cascade;
    /// use regulate::pid::{Gains, Pid};
    /// use regulate::{ControlError, OutputLimits};
    ///
    /// let outer = Pid::new(Gains::parallel(2.0, 0.0, 0.0)?, OutputLimits::symmetric(5.0)?);
    /// let inner = Pid::new(Gains::parallel(3.0, 0.0, 0.0)?, OutputLimits::symmetric(1.0)?);
    /// let mut cascade = Cascade::new(outer, inner);
    /// cascade.inner_mut().set_gains(Gains::parallel(1.0, 0.5, 0.0)?);
    /// assert_eq!(cascade.inner().gains().integral(), 0.5);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn inner_mut(&mut self) -> &mut Inner {
        &mut self.inner
    }
}

impl<Outer, Inner> Controller for Cascade<Outer, Inner>
where
    Outer: Controller + Inhibit + Clone,
    Inner: Controller<Scalar = Outer::Scalar, Setpoint = Outer::Output> + Saturating,
{
    type Scalar = Outer::Scalar;
    type Setpoint = Outer::Setpoint;
    type Measurement = (Outer::Measurement, Inner::Measurement);
    type Output = Inner::Output;

    fn update(
        &mut self,
        setpoint: &Self::Setpoint,
        measurement: &Self::Measurement,
        time_step: Self::Scalar,
    ) -> Result<Self::Output, ControlError> {
        let (outer_measurement, inner_measurement) = measurement;
        // Step a copy of the outer loop and commit it only once the inner loop has succeeded.
        let mut outer = self.outer.clone();
        outer.inhibit(self.inner.saturation().or(self.inhibited));
        let inner_setpoint = outer.update(setpoint, outer_measurement, time_step)?;
        let output = self.inner.update(&inner_setpoint, inner_measurement, time_step)?;
        self.outer = outer;
        self.inhibited = Saturation::Unsaturated;
        Ok(output)
    }

    fn reset(&mut self) {
        self.outer.reset();
        self.inner.reset();
        self.inhibited = Saturation::Unsaturated;
    }
}

/// The cascade is held when its inner loop is, or when its outer loop's own limits hold the
/// inner setpoint: either way, raising the cascade's setpoint cannot raise its command.
impl<Outer: Saturating, Inner: Saturating> Saturating for Cascade<Outer, Inner> {
    fn saturation(&self) -> Saturation {
        self.inner.saturation().or(self.outer.saturation())
    }
}

/// Holds the inner loop's integrator, and the outer loop's in the same direction, since a
/// higher inner setpoint would raise the command too.
impl<Outer, Inner: Inhibit> Inhibit for Cascade<Outer, Inner> {
    fn inhibit(&mut self, direction: Saturation) {
        self.inner.inhibit(direction);
        self.inhibited = direction;
    }
}

/// A proportional loop from a heading to a turn rate, which turns the short way round.
///
/// ```math
/// e = \operatorname{wrap}(r - y) \in (-\pi, \pi], \qquad
/// \omega = \operatorname{clamp}\left(k e + \omega_{\text{ff}},\ \omega_{\min},\ \omega_{\max}\right)
/// ```
///
/// The heading may be any angle about one axis, in radians, and need not be wrapped. The turn rate
/// is positive in the direction in which the heading grows, so the loop works in NED and in ENU
/// alike.
///
/// It is the outer loop of a [`Cascade`] whose inner loop holds the turn rate. It has no integral
/// action: an integral in the inner loop removes a steady disturbance such as a crosswind, and
/// $1 / k$ should be a few times as long as the inner loop takes to follow.
///
/// Near a half turn, noise can change which way is shorter. The vehicle starts to turn all the
/// same, and the choice is settled once it has.
///
/// # Examples
///
/// From 175° to -175° is 10° forward, not 350° back:
///
/// ```
/// use regulate::loops::HeadingLoop;
/// use regulate::{ControlError, Controller, OutputLimits};
///
/// let mut heading = HeadingLoop::new(0.5_f64, OutputLimits::symmetric(0.3)?)?;
/// let turn_rate = heading.update(&(-175.0_f64).to_radians(), &175.0_f64.to_radians(), 0.01)?;
/// assert!((turn_rate - 0.5 * 10.0_f64.to_radians()).abs() < 1e-12);
/// # Ok::<(), ControlError>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HeadingLoop<T: Real> {
    gain: T,
    limits: OutputLimits<T>,
    saturation: Saturation,
}

impl<T: Real> HeadingLoop<T> {
    /// Creates a heading loop.
    ///
    /// # Arguments
    ///
    /// * `gain` - $k$, in 1/s; positive. Its inverse is the time constant of the heading.
    /// * `limits` - The turn rates $[\omega_{\min}, \omega_{\max}]$ it may ask for, in rad/s.
    ///
    /// # Returns
    ///
    /// The loop.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if the gain is NaN or $\pm\infty$, and
    /// [`ControlError::InvalidParameter`] if it is not positive.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::loops::HeadingLoop;
    /// use regulate::{ControlError, OutputLimits};
    ///
    /// let limits = OutputLimits::symmetric(0.3)?;
    /// assert_eq!(HeadingLoop::new(0.0, limits), Err(ControlError::InvalidParameter));
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn new(gain: T, limits: OutputLimits<T>) -> Result<Self, ControlError> {
        if !gain.is_finite() {
            return Err(ControlError::NonFinite);
        }
        if gain <= T::ZERO {
            return Err(ControlError::InvalidParameter);
        }
        Ok(Self {
            gain,
            limits,
            saturation: Saturation::Unsaturated,
        })
    }

    /// Returns the gain $k$, in 1/s.
    ///
    /// # Returns
    ///
    /// $k$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::loops::HeadingLoop;
    /// # use regulate::{ControlError, OutputLimits};
    ///
    /// assert_eq!(HeadingLoop::new(0.5, OutputLimits::symmetric(0.3)?)?.gain(), 0.5);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn gain(&self) -> T {
        self.gain
    }

    /// Returns the limits of the turn rate, in rad/s.
    ///
    /// # Returns
    ///
    /// $[\omega_{\min}, \omega_{\max}]$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::loops::HeadingLoop;
    /// # use regulate::{ControlError, OutputLimits};
    ///
    /// assert_eq!(HeadingLoop::new(0.5, OutputLimits::symmetric(0.3)?)?.limits().upper(), 0.3);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn limits(&self) -> OutputLimits<T> {
        self.limits
    }

    /// Advances the loop with the turn rate of a heading setpoint that itself turns.
    ///
    /// Without it the vehicle trails such a setpoint by $\dot{r} / k$.
    /// [`update`](Controller::update) is this method with $\omega_{\text{ff}} = 0$.
    ///
    /// # Arguments
    ///
    /// * `setpoint` - The heading setpoint $r$, in radians.
    /// * `measurement` - The measured heading $y$, in radians.
    /// * `turn_rate` - The feedforward $\omega_{\text{ff}} = \dot{r}$, in rad/s.
    /// * `time_step` - The sample period, in seconds; only checked, since the law is static.
    ///
    /// # Returns
    ///
    /// The turn rate $\omega$ to hold, in rad/s.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if an input is NaN or $\pm\infty$ or the turn rate would be, and
    /// [`ControlError::InvalidParameter`] if `time_step` is not positive. The state is unchanged
    /// on error.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::loops::HeadingLoop;
    /// use regulate::{ControlError, OutputLimits};
    ///
    /// let mut heading = HeadingLoop::new(0.5, OutputLimits::symmetric(0.3)?)?;
    /// // On the setpoint, which turns at 0.1 rad/s.
    /// assert_eq!(heading.update_with_feedforward(1.0, 1.0, 0.1, 0.01)?, 0.1);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn update_with_feedforward(
        &mut self,
        setpoint: T,
        measurement: T,
        turn_rate: T,
        time_step: T,
    ) -> Result<T, ControlError> {
        let requested = self.gain * wrapped(setpoint - measurement) + turn_rate;
        if !requested.is_finite() || !time_step.is_finite() {
            return Err(ControlError::NonFinite);
        }
        if time_step <= T::ZERO {
            return Err(ControlError::InvalidParameter);
        }
        let commanded = self.limits.clamp(requested);
        self.saturation = Saturation::from_commands(requested, commanded);
        Ok(commanded)
    }
}

/// Returns the same angle in $(-\pi, \pi]$, or NaN if it is not finite.
fn wrapped<T: Real>(angle: T) -> T {
    let full_turn = T::PI + T::PI;
    let remainder = angle % full_turn;
    if remainder > T::PI {
        remainder - full_turn
    } else if remainder <= -T::PI {
        remainder + full_turn
    } else {
        remainder
    }
}

impl<T: Real> Controller for HeadingLoop<T> {
    type Scalar = T;
    type Setpoint = T;
    type Measurement = T;
    type Output = T;

    fn update(&mut self, setpoint: &T, measurement: &T, time_step: T) -> Result<T, ControlError> {
        self.update_with_feedforward(*setpoint, *measurement, T::ZERO, time_step)
    }

    fn reset(&mut self) {
        self.saturation = Saturation::Unsaturated;
    }
}

impl<T: Real> Saturating for HeadingLoop<T> {
    fn saturation(&self) -> Saturation {
        self.saturation
    }
}

/// Does nothing: there is no integral action to hold. It lets the loop be the outer one of a
/// [`Cascade`].
impl<T: Real> Inhibit for HeadingLoop<T> {
    fn inhibit(&mut self, _direction: Saturation) {}
}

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
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "serde",
    serde(try_from = "FeedforwardFields<T>", bound(deserialize = "T: serde::Deserialize<'de>"))
)]
pub struct Feedforward<T: Real> {
    setpoint_gain: T,
    rate_gain: T,
}

/// The serialized fields of [`Feedforward`], checked by its constructor on the way in.
#[cfg(feature = "serde")]
#[derive(serde::Deserialize)]
struct FeedforwardFields<T> {
    setpoint_gain: T,
    rate_gain: T,
}

#[cfg(feature = "serde")]
impl<T: Real> TryFrom<FeedforwardFields<T>> for Feedforward<T> {
    type Error = ControlError;

    fn try_from(fields: FeedforwardFields<T>) -> Result<Self, ControlError> {
        Self::new(fields.setpoint_gain, fields.rate_gain)
    }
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
                // Halved when the breakpoints are so far apart that their difference overflows.
                let scale = if (*upper - *lower).is_finite() { T::ONE } else { T::HALF };
                let (low, high) = (*lower * scale, *upper * scale);
                let fraction = Real::max(variable * scale - low, T::ZERO) / (high - low);
                return start.interpolate(end, fraction);
            }
        }
        self.values.last().copied().ok_or(ControlError::InvalidParameter)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn heading_loop() -> HeadingLoop<f64> {
        HeadingLoop::new(0.5, OutputLimits::new(-0.2, 0.4).unwrap()).unwrap()
    }

    #[test]
    fn a_heading_turns_the_short_way_from_anywhere() {
        let mut heading = HeadingLoop::new(1.0, OutputLimits::symmetric(10.0).unwrap()).unwrap();
        for start in -36..=36 {
            for turn in -17..=17 {
                for whole_turns in [-2.0, 0.0, 3.0] {
                    let start = f64::from(start) * 10.0;
                    let end = start + f64::from(turn) * 10.0 + whole_turns * 360.0;
                    let turn_rate = heading.update(&end.to_radians(), &start.to_radians(), 0.1).unwrap();
                    assert!((turn_rate.to_degrees() - f64::from(turn) * 10.0).abs() < 1e-9);
                }
            }
        }
    }

    #[test]
    fn a_half_turn_is_wrapped_to_one_side() {
        let half = core::f64::consts::PI;
        for angle in [half, -half] {
            assert_eq!(wrapped(angle), half);
        }
        assert_eq!(wrapped(core::f32::consts::PI), core::f32::consts::PI);
        assert_eq!(wrapped(0.0), 0.0);
    }

    #[test]
    fn a_turn_rate_is_limited_and_says_so() {
        let mut heading = heading_loop();
        assert_eq!(heading.update(&3.0, &0.0, 0.1), Ok(0.4));
        assert_eq!(heading.saturation(), Saturation::Upper);
        assert_eq!(heading.update(&-3.0, &0.0, 0.1), Ok(-0.2));
        assert_eq!(heading.saturation(), Saturation::Lower);
        heading.reset();
        assert_eq!(heading, heading_loop());
    }

    #[test]
    fn a_heading_loop_rejects_bad_inputs_unchanged() {
        let limits = OutputLimits::symmetric(1.0).unwrap();
        assert_eq!(HeadingLoop::new(f64::NAN, limits), Err(ControlError::NonFinite));
        assert_eq!(HeadingLoop::new(-1.0, limits), Err(ControlError::InvalidParameter));
        let mut heading = heading_loop();
        heading.update(&3.0, &0.0, 0.1).unwrap();
        let before = heading;
        for (setpoint, measurement, turn_rate, time_step, error) in [
            (f64::NAN, 0.0, 0.0, 0.1, ControlError::NonFinite),
            (0.0, f64::INFINITY, 0.0, 0.1, ControlError::NonFinite),
            (f64::MAX, -f64::MAX, 0.0, 0.1, ControlError::NonFinite),
            (0.0, 0.0, f64::NAN, 0.1, ControlError::NonFinite),
            (0.0, 0.0, 0.0, f64::NAN, ControlError::NonFinite),
            (0.0, 0.0, 0.0, 0.0, ControlError::InvalidParameter),
        ] {
            let command = heading.update_with_feedforward(setpoint, measurement, turn_rate, time_step);
            assert_eq!(command, Err(error));
        }
        assert_eq!(heading, before);
    }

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

    use crate::OutputLimits;
    use crate::pid::{Gains, Pid};

    fn controller(proportional: f64, integral: f64, limit: f64) -> Pid<f64> {
        Pid::new(
            Gains::parallel(proportional, integral, 0.0).unwrap(),
            OutputLimits::symmetric(limit).unwrap(),
        )
    }

    /// Drives a double integrator (position, velocity) to 10 from rest for 60 s and returns the
    /// peak and final positions. `inhibit` chooses whether the outer loop hears about the inner
    /// saturation.
    fn step_response(inhibit: bool) -> (f64, f64) {
        let (mut outer, mut inner) = (controller(1.0, 0.5, 100.0), controller(5.0, 0.0, 1.0));
        let (mut position, mut velocity, mut peak) = (0.0_f64, 0.0_f64, 0.0_f64);
        let time_step = 0.01;
        for _ in 0..6_000 {
            if inhibit {
                outer.inhibit(inner.saturation());
            }
            let velocity_setpoint = outer.update(&10.0, &position, time_step).unwrap();
            let force = inner.update(&velocity_setpoint, &velocity, time_step).unwrap();
            velocity += force * time_step;
            position += velocity * time_step;
            peak = peak.max(position);
        }
        (peak, position)
    }

    #[test]
    fn saturation_feedback_stops_the_outer_integrator_winding_up() {
        let (with, settled) = step_response(true);
        assert!((settled - 10.0).abs() < 1e-3, "settles at the setpoint, not {settled}");
        assert!(with < 14.0, "overshoot to {with}");
        // Without it, the wound-up outer integrator drives a growing oscillation.
        let (without, _) = step_response(false);
        assert!(without > 100.0, "peak {without}");
    }

    #[test]
    fn cascade_matches_the_calls_made_by_hand() {
        let (outer, inner) = (controller(1.0, 0.5, 100.0), controller(5.0, 0.0, 1.0));
        let mut cascade = Cascade::new(outer, inner);
        let (mut by_hand_outer, mut by_hand_inner) = (outer, inner);
        let inputs = [(10.0, 0.0, 0.0), (10.0, 0.5, 2.0), (-3.0, 1.0, -0.5), (0.0, 0.0, 0.0)];
        for (setpoint, position, velocity) in inputs {
            let command = cascade.update(&setpoint, &(position, velocity), 0.01).unwrap();
            by_hand_outer.inhibit(by_hand_inner.saturation());
            let velocity_setpoint = by_hand_outer.update(&setpoint, &position, 0.01).unwrap();
            let by_hand = by_hand_inner.update(&velocity_setpoint, &velocity, 0.01).unwrap();
            assert_eq!(command, by_hand);
            assert_eq!((cascade.outer(), cascade.inner()), (&by_hand_outer, &by_hand_inner));
        }
    }

    #[test]
    fn errors_leave_both_loops_unchanged() {
        let mut cascade = Cascade::new(controller(1.0, 0.5, 100.0), controller(5.0, 0.0, 1.0));
        cascade.update(&10.0, &(0.0, 0.0), 0.01).unwrap();
        cascade.inhibit(Saturation::Lower);
        let before = cascade;
        // The outer loop succeeds here and the inner loop fails, so the outer step is dropped.
        assert_eq!(
            cascade.update(&10.0, &(0.0, f64::NAN), 0.01),
            Err(ControlError::NonFinite)
        );
        assert_eq!(cascade, before);
        assert_eq!(
            cascade.update(&10.0, &(f64::NAN, 0.0), 0.01),
            Err(ControlError::NonFinite)
        );
        assert_eq!(cascade, before);
        assert_eq!(
            cascade.update(&10.0, &(0.0, 0.0), 0.0),
            Err(ControlError::InvalidParameter)
        );
        assert_eq!(cascade, before);
    }

    #[test]
    fn reset_clears_both_loops() {
        let (outer, inner) = (controller(1.0, 0.5, 100.0), controller(5.0, 1.0, 1.0));
        let mut cascade = Cascade::new(outer, inner);
        cascade.update(&10.0, &(0.0, 0.0), 0.01).unwrap();
        cascade.inhibit(Saturation::Upper);
        cascade.reset();
        assert_eq!(cascade, Cascade::new(outer, inner));
    }

    #[test]
    fn cascades_nest_and_forward_saturation_and_inhibit() {
        // Position drives speed, which drives current, which drives voltage.
        let inner = Cascade::new(controller(2.0, 0.0, 50.0), controller(1.0, 0.0, 1.0));
        let mut servo = Cascade::new(controller(3.0, 1.0, 100.0), inner);
        assert_eq!(servo.saturation(), Saturation::Unsaturated);
        let voltage = servo.update(&10.0, &(0.0, (0.0, 0.0)), 0.01).unwrap();
        assert_eq!(voltage, 1.0);
        assert_eq!(servo.inner().saturation(), Saturation::Upper);
        assert_eq!(servo.saturation(), Saturation::Upper);
        // The voltage saturated, so the next update holds the outermost integrator: by hand, an
        // ordinary first update, then an update with an upper hold.
        servo.update(&10.0, &(0.0, (0.0, 0.0)), 0.01).unwrap();
        let mut by_hand = controller(3.0, 1.0, 100.0);
        by_hand.update(&10.0, &0.0, 0.01).unwrap();
        let mut unheld = by_hand;
        by_hand.inhibit(Saturation::Upper);
        by_hand.update(&10.0, &0.0, 0.01).unwrap();
        unheld.update(&10.0, &0.0, 0.01).unwrap();
        assert_eq!(servo.outer(), &by_hand);
        assert_ne!(servo.outer(), &unheld);
        // An outer loop's own limit counts as the cascade's saturation too.
        let mut held = Cascade::new(controller(1.0, 0.0, 0.5), controller(1.0, 0.0, 10.0));
        held.update(&10.0, &(0.0, 0.0), 0.01).unwrap();
        assert_eq!(held.inner().saturation(), Saturation::Unsaturated);
        assert_eq!(held.saturation(), Saturation::Upper);
        // Inhibiting a cascade holds both of its loops.
        let mut both = Cascade::new(controller(0.0, 1.0, 100.0), controller(1.0, 1.0, 100.0));
        both.inhibit(Saturation::Upper);
        assert_eq!(both.update(&1.0, &(0.0, 0.0), 0.1).unwrap(), 0.0);
    }
}
