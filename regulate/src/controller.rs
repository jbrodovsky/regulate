//! The [`Controller`] trait every feedback law implements.
//!
//! A controller is a discrete-time law that maps a setpoint $r_k$, a measurement $y_k$ and the
//! time step $\Delta t_k$ to a bounded command $u_k$, updating its internal state as it goes:
//!
//! ```math
//! u_k = \kappa(r_k, y_k, \Delta t_k;\ \text{state}_{k-1})
//! ```
//!
//! Generic code (cascades, gain schedules, closed-loop simulations) is written against this trait
//! with static dispatch; there is no `dyn Controller`.
//!
//! # Examples
//!
//! A proportional controller $u = k_p (r - y)$ driven through the trait:
//!
//! ```
//! use regulate::{ControlError, Controller};
//!
//! struct Proportional {
//!     gain: f64,
//! }
//!
//! impl Controller for Proportional {
//!     type Scalar = f64;
//!     type Setpoint = f64;
//!     type Measurement = f64;
//!     type Output = f64;
//!
//!     fn update(&mut self, setpoint: &f64, measurement: &f64, _time_step: f64) -> Result<f64, ControlError> {
//!         let command = self.gain * (setpoint - measurement);
//!         if command.is_finite() { Ok(command) } else { Err(ControlError::NonFinite) }
//!     }
//!
//!     fn reset(&mut self) {}
//! }
//!
//! fn run<C: Controller<Scalar = f64, Setpoint = f64, Measurement = f64>>(
//!     controller: &mut C,
//! ) -> Result<C::Output, ControlError> {
//!     controller.update(&1.0, &0.25, 0.01)
//! }
//!
//! assert_eq!(run(&mut Proportional { gain: 2.0 })?, 1.5);
//! # Ok::<(), ControlError>(())
//! ```

use crate::{ControlError, Real};

/// A discrete-time feedback law: setpoint and measurement in, bounded command out.
///
/// # Contract
///
/// - **Explicit time.** [`update`](Controller::update) takes the time step on every call. A
///   non-positive time step is [`ControlError::InvalidParameter`], a NaN or $\pm\infty$ one is
///   [`ControlError::NonFinite`].
/// - **Bounded, finite output.** An `Ok` command is finite and within the controller's limits.
/// - **Unchanged on error.** If `update` returns `Err`, the controller's state is bit-identical
///   to what it was before the call.
///
/// # For implementors
///
/// `Setpoint` and `Measurement` are separate types because they often differ: an attitude
/// controller takes a desired rotation and a measured rotation plus body rate, and an LQR takes a
/// reference state and an estimate. Scalar controllers set both to `Self::Scalar`. Each
/// controller has exactly one scalar type, so it is an associated type, not a parameter.
///
/// The trait is frozen for 1.0 (design decision 18): its associated types and required methods
/// will not change, and anything added later is a provided method, so implementations written
/// today keep compiling.
///
/// # Examples
///
/// Code generic over any scalar controller:
///
/// ```
/// use regulate::{ControlError, Controller, Real};
///
/// /// Runs one step against a fixed measurement.
/// fn command<C, T>(controller: &mut C, setpoint: T, measurement: T, time_step: T) -> Result<T, ControlError>
/// where
///     T: Real,
///     C: Controller<Scalar = T, Setpoint = T, Measurement = T, Output = T>,
/// {
///     controller.update(&setpoint, &measurement, time_step)
/// }
/// # struct Hold;
/// # impl Controller for Hold {
/// #     type Scalar = f32; type Setpoint = f32; type Measurement = f32; type Output = f32;
/// #     fn update(&mut self, setpoint: &f32, _: &f32, _: f32) -> Result<f32, ControlError> { Ok(*setpoint) }
/// #     fn reset(&mut self) {}
/// # }
///
/// assert_eq!(command(&mut Hold, 0.5_f32, 0.0, 0.01)?, 0.5);
/// # Ok::<(), ControlError>(())
/// ```
pub trait Controller {
    /// The real scalar, [`f32`] or [`f64`], used for gains, time and (in tier 1) signals.
    type Scalar: Real;
    /// The reference $r_k$ the controller tracks.
    type Setpoint;
    /// What the controller observes, $y_k$: a raw sensor value or a state estimate.
    type Measurement;
    /// The command $u_k$ sent to the actuator, always finite and bounded.
    type Output;

    /// Advances the control law by one time step and returns the command.
    ///
    /// # Arguments
    ///
    /// * `setpoint` - The reference $r_k$.
    /// * `measurement` - The measurement or state estimate $y_k$.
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
    /// use regulate::{ControlError, Controller};
    /// # struct Hold;
    /// # impl Controller for Hold {
    /// #     type Scalar = f64; type Setpoint = f64; type Measurement = f64; type Output = f64;
    /// #     fn update(&mut self, setpoint: &f64, _: &f64, time_step: f64) -> Result<f64, ControlError> {
    /// #         if time_step > 0.0 { Ok(*setpoint) } else { Err(ControlError::InvalidParameter) }
    /// #     }
    /// #     fn reset(&mut self) {}
    /// # }
    ///
    /// let mut controller = Hold;
    /// assert_eq!(controller.update(&1.0, &0.0, 0.01)?, 1.0);
    /// assert_eq!(controller.update(&1.0, &0.0, 0.0), Err(ControlError::InvalidParameter));
    /// # Ok::<(), ControlError>(())
    /// ```
    fn update(
        &mut self,
        setpoint: &Self::Setpoint,
        measurement: &Self::Measurement,
        time_step: Self::Scalar,
    ) -> Result<Self::Output, ControlError>;

    /// Clears the internal state (integrator, filter memory, previous values) to its initial value.
    ///
    /// Gains and limits are kept. Use it on a mode switch or after a fault.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::{ControlError, Controller};
    /// # struct Counter { steps: u32 }
    /// # impl Controller for Counter {
    /// #     type Scalar = f64; type Setpoint = f64; type Measurement = f64; type Output = f64;
    /// #     fn update(&mut self, _: &f64, _: &f64, _: f64) -> Result<f64, ControlError> {
    /// #         self.steps = self.steps.saturating_add(1);
    /// #         Ok(f64::from(self.steps))
    /// #     }
    /// #     fn reset(&mut self) { self.steps = 0; }
    /// # }
    ///
    /// let mut controller = Counter { steps: 0 };
    /// controller.update(&0.0, &0.0, 0.01)?;
    /// controller.reset();
    /// assert_eq!(controller.update(&0.0, &0.0, 0.01)?, 1.0);
    /// # Ok::<(), ControlError>(())
    /// ```
    fn reset(&mut self);
}
