//! Nonlinear and robust control (tier 3): sliding mode control, with INDI planned.
//!
//! Sliding mode control drives a sliding surface $s(x) = 0$ in finite time with a boundary layer
//! to limit chattering. Incremental nonlinear dynamic inversion (INDI) commands an increment
//! $\Delta u = G^{-1}(\nu - \dot{x}_0)$ from measured acceleration, which makes it robust to
//! model error.
//!
//! # Examples
//!
//! Sliding mode control of a double integrator $\ddot{y} = u + d$ with an unknown, bounded
//! disturbance $|d| \le 0.5$:
//!
//! ```
//! use regulate::nonlinear::{PhaseState, SlidingMode, SlidingModeConfig};
//! use regulate::{ControlError, Controller, OutputLimits};
//!
//! let config = SlidingModeConfig { surface_slope: 2.0, switching_gain: 1.0, boundary_layer: 0.05 };
//! let mut controller = SlidingMode::new(config, OutputLimits::symmetric(5.0)?)?;
//! let target = PhaseState { value: 1.0, rate: 0.0 };
//! let (mut position, mut velocity, time_step) = (0.0_f64, 0.0_f64, 0.001);
//! for _ in 0..10_000 {
//!     let command = controller.update(&target, &PhaseState { value: position, rate: velocity }, time_step)?;
//!     velocity += (command + 0.5) * time_step;
//!     position += velocity * time_step;
//! }
//! assert!((position - 1.0).abs() < 0.05);
//! # Ok::<(), ControlError>(())
//! ```

use crate::{ControlError, Controller, OutputLimits, Real};

/// A signal value and its time derivative, in SI units: $(y, \dot{y})$.
///
/// Plain data shared by setpoints and measurements of second-order loops.
///
/// # Examples
///
/// ```
/// use regulate::nonlinear::PhaseState;
///
/// let hover = PhaseState { value: 10.0_f64, rate: 0.0 };
/// assert_eq!(hover.rate, 0.0);
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct PhaseState<T: Real> {
    /// The value $y$.
    pub value: T,
    /// The rate $\dot{y}$, in units of `value` per second.
    pub rate: T,
}

impl<T: Real> PhaseState<T> {
    /// Returns `true` if both fields are finite.
    fn is_finite(&self) -> bool {
        self.value.is_finite() && self.rate.is_finite()
    }
}

/// Tuning of a [`SlidingMode`] controller.
///
/// # Examples
///
/// ```
/// use regulate::nonlinear::SlidingModeConfig;
///
/// let config = SlidingModeConfig { surface_slope: 2.0_f64, switching_gain: 1.5, boundary_layer: 0.05 };
/// assert!(config.boundary_layer > 0.0);
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SlidingModeConfig<T: Real> {
    /// The surface slope $\lambda > 0$, in 1/s; on the surface the error decays as $e^{-\lambda t}$.
    pub surface_slope: T,
    /// The switching gain $k > 0$; must exceed the bound on the unmodeled dynamics.
    pub switching_gain: T,
    /// The boundary-layer half-width $\phi > 0$, in units of $s$.
    ///
    /// Trades chattering for a small steady-state band $|s| \le \phi$.
    pub boundary_layer: T,
}

/// Sliding mode control with a boundary layer for second-order error dynamics.
///
/// With $e = r - y$, the surface and law are
///
/// ```math
/// s = \dot{e} + \lambda e, \qquad
/// u = \operatorname{sat}_{\text{out}}\left(u_{\text{eq}} + k \operatorname{sat}\left(\frac{s}{\phi}\right)\right)
/// ```
///
/// where $\operatorname{sat}(\cdot)$ clips to $[-1, 1]$ and $u_{\text{eq}}$ is an optional
/// model-based equivalent control (see [`SlidingMode::update_with_equivalent`]). Stateless.
///
/// # Examples
///
/// ```
/// use regulate::nonlinear::{PhaseState, SlidingMode, SlidingModeConfig};
/// use regulate::{ControlError, Controller, OutputLimits};
///
/// let config = SlidingModeConfig { surface_slope: 1.0, switching_gain: 2.0, boundary_layer: 0.1 };
/// let mut controller = SlidingMode::new(config, OutputLimits::symmetric(10.0)?)?;
/// let target = PhaseState { value: 0.0, rate: 0.0 };
/// // s = -0.04, inside the boundary layer: u = 2 * (-0.04 / 0.1).
/// let command = controller.update(&target, &PhaseState { value: 0.02, rate: 0.02 }, 0.01)?;
/// assert!((command + 0.8_f64).abs() < 1e-12);
/// # Ok::<(), ControlError>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SlidingMode<T: Real> {
    config: SlidingModeConfig<T>,
    limits: OutputLimits<T>,
}

impl<T: Real> SlidingMode<T> {
    /// Creates a sliding mode controller.
    ///
    /// # Arguments
    ///
    /// * `config` - The tuning $(\lambda, k, \phi)$.
    /// * `limits` - The output limits.
    ///
    /// # Returns
    ///
    /// The controller.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if a parameter is NaN or $\pm\infty$, and
    /// [`ControlError::InvalidParameter`] unless $\lambda$, $k$ and $\phi$ are positive.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::nonlinear::{SlidingMode, SlidingModeConfig};
    /// use regulate::{ControlError, OutputLimits};
    ///
    /// let config = SlidingModeConfig { surface_slope: 1.0, switching_gain: 2.0, boundary_layer: 0.0 };
    /// assert_eq!(
    ///     SlidingMode::new(config, OutputLimits::symmetric(1.0)?),
    ///     Err(ControlError::InvalidParameter)
    /// );
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn new(config: SlidingModeConfig<T>, limits: OutputLimits<T>) -> Result<Self, ControlError> {
        let parameters = [config.surface_slope, config.switching_gain, config.boundary_layer];
        if parameters.iter().any(|parameter| !parameter.is_finite()) {
            return Err(ControlError::NonFinite);
        }
        if parameters.iter().any(|parameter| *parameter <= T::ZERO) {
            return Err(ControlError::InvalidParameter);
        }
        Ok(Self { config, limits })
    }

    /// Returns the tuning.
    ///
    /// # Returns
    ///
    /// The [`SlidingModeConfig`].
    ///
    /// # Examples
    ///
    /// ```
    /// # use regulate::nonlinear::{SlidingMode, SlidingModeConfig};
    /// # use regulate::{ControlError, OutputLimits};
    /// let config = SlidingModeConfig { surface_slope: 1.0, switching_gain: 2.0, boundary_layer: 0.1 };
    /// let controller = SlidingMode::new(config, OutputLimits::symmetric(1.0)?)?;
    /// assert_eq!(controller.config(), &config);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn config(&self) -> &SlidingModeConfig<T> {
        &self.config
    }

    /// Returns the sliding variable $s = \dot{e} + \lambda e$.
    ///
    /// # Arguments
    ///
    /// * `setpoint` - The reference $(r, \dot{r})$.
    /// * `measurement` - The measured $(y, \dot{y})$.
    ///
    /// # Returns
    ///
    /// $s$; zero on the sliding surface.
    ///
    /// # Examples
    ///
    /// ```
    /// # use regulate::nonlinear::{PhaseState, SlidingMode, SlidingModeConfig};
    /// # use regulate::{ControlError, OutputLimits};
    /// let config = SlidingModeConfig { surface_slope: 2.0, switching_gain: 1.0, boundary_layer: 0.1 };
    /// let controller = SlidingMode::new(config, OutputLimits::symmetric(1.0)?)?;
    /// let surface = controller.surface(&PhaseState { value: 1.0, rate: 0.0 }, &PhaseState { value: 0.0, rate: 0.5 });
    /// assert_eq!(surface, 1.5);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn surface(&self, setpoint: &PhaseState<T>, measurement: &PhaseState<T>) -> T {
        let error = setpoint.value - measurement.value;
        let error_rate = setpoint.rate - measurement.rate;
        error_rate + self.config.surface_slope * error
    }

    /// Computes the law with an equivalent-control term $u_{\text{eq}}$ added before saturation.
    ///
    /// ```math
    /// u = \operatorname{sat}_{\text{out}}\left(u_{\text{eq}} + k \operatorname{sat}(s / \phi)\right)
    /// ```
    ///
    /// # Arguments
    ///
    /// * `setpoint` - The reference $(r, \dot{r})$.
    /// * `measurement` - The measured $(y, \dot{y})$.
    /// * `equivalent` - The model-based equivalent control $u_{\text{eq}}$ that holds $\dot{s} = 0$.
    /// * `time_step` - The sample period, in seconds; only checked, since the law is static.
    ///
    /// # Returns
    ///
    /// The saturated command $u$.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if an input is NaN or $\pm\infty$, and
    /// [`ControlError::InvalidParameter`] if `time_step` is not positive.
    ///
    /// # Examples
    ///
    /// ```
    /// # use regulate::nonlinear::{PhaseState, SlidingMode, SlidingModeConfig};
    /// # use regulate::{ControlError, OutputLimits};
    /// let config = SlidingModeConfig { surface_slope: 1.0, switching_gain: 2.0, boundary_layer: 0.1 };
    /// let mut controller = SlidingMode::new(config, OutputLimits::symmetric(3.0)?)?;
    /// let on_target = PhaseState { value: 0.0, rate: 0.0 };
    /// assert_eq!(controller.update_with_equivalent(&on_target, &on_target, 0.5, 0.01)?, 0.5);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn update_with_equivalent(
        &mut self,
        setpoint: &PhaseState<T>,
        measurement: &PhaseState<T>,
        equivalent: T,
        time_step: T,
    ) -> Result<T, ControlError> {
        if !(setpoint.is_finite() && measurement.is_finite() && equivalent.is_finite() && time_step.is_finite()) {
            return Err(ControlError::NonFinite);
        }
        if time_step <= T::ZERO {
            return Err(ControlError::InvalidParameter);
        }
        let surface = self.surface(setpoint, measurement);
        let switching = (surface / self.config.boundary_layer).clamp(-T::ONE, T::ONE);
        let command = equivalent + self.config.switching_gain * switching;
        if command.is_finite() {
            Ok(self.limits.clamp(command))
        } else {
            Err(ControlError::NonFinite)
        }
    }
}

impl<T: Real> Controller for SlidingMode<T> {
    type Scalar = T;
    type Setpoint = PhaseState<T>;
    type Measurement = PhaseState<T>;
    type Output = T;

    /// Computes $u = \operatorname{sat}_{\text{out}}(k \operatorname{sat}(s / \phi))$, with no
    /// equivalent control.
    ///
    /// # Arguments
    ///
    /// * `setpoint` - The reference $(r, \dot{r})$.
    /// * `measurement` - The measured $(y, \dot{y})$.
    /// * `time_step` - The sample period, in seconds; only checked.
    ///
    /// # Returns
    ///
    /// The saturated command $u$.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if an input is NaN or $\pm\infty$, and
    /// [`ControlError::InvalidParameter`] if `time_step` is not positive.
    ///
    /// # Examples
    ///
    /// ```
    /// # use regulate::nonlinear::{PhaseState, SlidingMode, SlidingModeConfig};
    /// # use regulate::{ControlError, Controller, OutputLimits};
    /// let config = SlidingModeConfig { surface_slope: 1.0, switching_gain: 2.0, boundary_layer: 0.1 };
    /// let mut controller = SlidingMode::new(config, OutputLimits::symmetric(3.0)?)?;
    /// let far = PhaseState { value: -5.0, rate: 0.0 };
    /// assert_eq!(controller.update(&PhaseState::default(), &far, 0.01)?, 2.0);
    /// # Ok::<(), ControlError>(())
    /// ```
    fn update(
        &mut self,
        setpoint: &PhaseState<T>,
        measurement: &PhaseState<T>,
        time_step: T,
    ) -> Result<T, ControlError> {
        self.update_with_equivalent(setpoint, measurement, T::ZERO, time_step)
    }

    /// Does nothing: the law is static.
    ///
    /// # Examples
    ///
    /// ```
    /// # use regulate::nonlinear::{SlidingMode, SlidingModeConfig};
    /// # use regulate::{ControlError, Controller, OutputLimits};
    /// let config = SlidingModeConfig { surface_slope: 1.0, switching_gain: 2.0, boundary_layer: 0.1 };
    /// let mut controller = SlidingMode::new(config, OutputLimits::symmetric(3.0)?)?;
    /// controller.reset();
    /// # Ok::<(), ControlError>(())
    /// ```
    fn reset(&mut self) {}
}

#[cfg(test)]
mod tests {
    use super::*;

    fn controller() -> SlidingMode<f64> {
        let config = SlidingModeConfig {
            surface_slope: 1.0,
            switching_gain: 2.0,
            boundary_layer: 0.1,
        };
        SlidingMode::new(config, OutputLimits::new(-1.0, 3.0).unwrap()).unwrap()
    }

    #[test]
    fn switching_term_saturates_outside_the_boundary_layer_and_output_is_limited() {
        let mut sliding = controller();
        let origin = PhaseState::default();
        assert_eq!(
            sliding.update(&PhaseState { value: 10.0, rate: 0.0 }, &origin, 0.1),
            Ok(2.0)
        );
        assert_eq!(
            sliding.update(&origin, &PhaseState { value: 10.0, rate: 0.0 }, 0.1),
            Ok(-1.0)
        );
        assert_eq!(
            sliding.update_with_equivalent(&PhaseState { value: 10.0, rate: 0.0 }, &origin, 5.0, 0.1),
            Ok(3.0)
        );
    }

    #[test]
    fn rejects_bad_parameters_and_inputs() {
        let limits = OutputLimits::symmetric(1.0).unwrap();
        let nan = SlidingModeConfig {
            surface_slope: f64::NAN,
            switching_gain: 1.0,
            boundary_layer: 0.1,
        };
        assert_eq!(SlidingMode::new(nan, limits), Err(ControlError::NonFinite));
        let negative = SlidingModeConfig {
            surface_slope: 1.0,
            switching_gain: -1.0,
            boundary_layer: 0.1,
        };
        assert_eq!(SlidingMode::new(negative, limits), Err(ControlError::InvalidParameter));
        let mut sliding = controller();
        let origin = PhaseState::default();
        let bad = PhaseState {
            value: 0.0,
            rate: f64::INFINITY,
        };
        assert_eq!(sliding.update(&origin, &bad, 0.1), Err(ControlError::NonFinite));
        assert_eq!(
            sliding.update(&origin, &origin, 0.0),
            Err(ControlError::InvalidParameter)
        );
        assert_eq!(
            sliding.update_with_equivalent(&origin, &origin, f64::NAN, 0.1),
            Err(ControlError::NonFinite)
        );
        assert_eq!(sliding.config().switching_gain, 2.0);
        sliding.reset();
    }
}
