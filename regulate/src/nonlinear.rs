//! Nonlinear and robust control (tier 3): sliding mode control and INDI.
//!
//! Sliding mode control drives a sliding surface $s(x) = 0$ in finite time with a boundary layer
//! to limit chattering. Incremental nonlinear dynamic inversion (INDI) commands an increment
//! $\Delta u = G^{-1}(\nu - \dot{x}_0)$ from measured acceleration, which makes it robust to
//! model error. INDI needs the `std` or `libm` feature.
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
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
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
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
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

    /// Returns the limits of the output.
    ///
    /// # Returns
    ///
    /// $[u_{\min}, u_{\max}]$.
    ///
    /// # Examples
    ///
    /// ```
    /// # use regulate::nonlinear::{SlidingMode, SlidingModeConfig};
    /// # use regulate::{ControlError, OutputLimits};
    /// let config = SlidingModeConfig { surface_slope: 1.0, switching_gain: 2.0, boundary_layer: 0.1 };
    /// let controller = SlidingMode::new(config, OutputLimits::symmetric(1.0)?)?;
    /// assert_eq!(controller.limits().upper(), 1.0);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn limits(&self) -> OutputLimits<T> {
        self.limits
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
    /// [`ControlError::NonFinite`] if an input is NaN or $\pm\infty$ or the command would be, and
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
        // Checked here because clamping would turn a NaN into -1.
        if !surface.is_finite() {
            return Err(ControlError::NonFinite);
        }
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
    /// [`ControlError::NonFinite`] if an input is NaN or $\pm\infty$ or the command would be, and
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

#[cfg(any(feature = "std", feature = "libm"))]
pub use indi::{Indi, IndiMeasurement};

/// INDI needs matrix inversion, so nalgebra's `RealField` (available with `std` or `libm`).
#[cfg(any(feature = "std", feature = "libm"))]
mod indi {
    use nalgebra::{RealField, SMatrix, SVector};

    use crate::linear::{check_finite, regular_inverse};
    use crate::{ControlError, Controller, OutputLimits, Real};

    /// What an [`Indi`] controller measures each step: plain data.
    ///
    /// # Examples
    ///
    /// ```
    /// use nalgebra::Vector1;
    /// use regulate::nonlinear::IndiMeasurement;
    ///
    /// let measured = IndiMeasurement { acceleration: Vector1::new(0.2_f64), actuator: Vector1::new(0.4) };
    /// assert_eq!(measured.actuator[0], 0.4);
    /// ```
    #[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
    #[derive(Debug, Clone, Copy, PartialEq)]
    pub struct IndiMeasurement<T: Real + RealField, const N: usize> {
        /// The measured (usually filtered) acceleration $\dot{x}_0$, in SI units of the controlled axes.
        pub acceleration: SVector<T, N>,
        /// The measured actuator positions $u_0$, filtered with the same delay as `acceleration`.
        pub actuator: SVector<T, N>,
    }

    /// Incremental nonlinear dynamic inversion for $\dot{x} = f(x) + G u$ with $N$ axes and $N$
    /// actuators.
    ///
    /// Commands an increment on the measured actuator position from the measured acceleration,
    /// so $f(x)$ never has to be modeled:
    ///
    /// ```math
    /// u = \operatorname{sat}\left(u_0 + G^{-1} (\nu - \dot{x}_0)\right)
    /// ```
    ///
    /// where $\nu$ is the desired acceleration (the setpoint), usually from an outer linear loop.
    /// $\dot{x}_0$ and $u_0$ must be filtered alike, or the increment is biased. Stateless. For
    /// more actuators than axes, invert with the [`allocation`](crate::allocation) module instead.
    ///
    /// # Examples
    ///
    /// ```
    /// use nalgebra::{Matrix1, Vector1};
    /// use regulate::nonlinear::{Indi, IndiMeasurement};
    /// use regulate::{ControlError, Controller, OutputLimits};
    ///
    /// let mut controller = Indi::new(Matrix1::new(2.0), [OutputLimits::symmetric(1.0)?])?;
    /// let measured = IndiMeasurement { acceleration: Vector1::new(0.2), actuator: Vector1::new(0.1) };
    /// // u = 0.1 + (1.0 - 0.2) / 2.
    /// let command = controller.update(&Vector1::new(1.0), &measured, 0.002)?;
    /// assert!((command[0] - 0.5_f64).abs() < 1e-12);
    /// # Ok::<(), ControlError>(())
    /// ```
    #[derive(Debug, Clone, Copy, PartialEq)]
    pub struct Indi<T: Real + RealField, const N: usize> {
        inverse_effectiveness: SMatrix<T, N, N>,
        limits: [OutputLimits<T>; N],
    }

    impl<T: Real + RealField, const N: usize> Indi<T, N> {
        /// Creates an INDI controller from the control effectiveness $G$.
        ///
        /// # Arguments
        ///
        /// * `effectiveness` - The control effectiveness $G = \partial \dot{x} / \partial u$.
        /// * `limits` - The limits of each actuator.
        ///
        /// # Returns
        ///
        /// The controller.
        ///
        /// # Errors
        ///
        /// [`ControlError::NonFinite`] if an entry of $G$ is NaN or $\pm\infty$, and
        /// [`ControlError::InvalidParameter`] if $G$ is singular.
        ///
        /// # Examples
        ///
        /// ```
        /// use nalgebra::Matrix2;
        /// use regulate::nonlinear::Indi;
        /// use regulate::{ControlError, OutputLimits};
        ///
        /// let limits = [OutputLimits::symmetric(1.0)?; 2];
        /// let singular = Matrix2::new(1.0, 2.0, 2.0, 4.0);
        /// assert_eq!(Indi::new(singular, limits), Err(ControlError::InvalidParameter));
        /// # Ok::<(), ControlError>(())
        /// ```
        pub fn new(effectiveness: SMatrix<T, N, N>, limits: [OutputLimits<T>; N]) -> Result<Self, ControlError> {
            check_finite(&effectiveness)?;
            let inverse_effectiveness = regular_inverse(&effectiveness).ok_or(ControlError::InvalidParameter)?;
            Ok(Self {
                inverse_effectiveness,
                limits,
            })
        }

        /// Returns $G^{-1}$.
        ///
        /// # Returns
        ///
        /// The inverse control effectiveness.
        ///
        /// # Examples
        ///
        /// ```
        /// # use nalgebra::Matrix1;
        /// # use regulate::nonlinear::Indi;
        /// # use regulate::{ControlError, OutputLimits};
        /// let controller = Indi::new(Matrix1::new(4.0), [OutputLimits::symmetric(1.0)?])?;
        /// assert_eq!(controller.inverse_effectiveness(), &Matrix1::new(0.25));
        /// # Ok::<(), ControlError>(())
        /// ```
        pub const fn inverse_effectiveness(&self) -> &SMatrix<T, N, N> {
            &self.inverse_effectiveness
        }

        /// Returns the limits of each actuator.
        ///
        /// # Returns
        ///
        /// The $N$ limits.
        ///
        /// # Examples
        ///
        /// ```
        /// # use nalgebra::Matrix1;
        /// # use regulate::nonlinear::Indi;
        /// # use regulate::{ControlError, OutputLimits};
        /// let controller = Indi::new(Matrix1::new(4.0), [OutputLimits::symmetric(2.0)?])?;
        /// assert!(controller.limits().iter().all(|limits| limits.upper() == 2.0));
        /// # Ok::<(), ControlError>(())
        /// ```
        pub const fn limits(&self) -> &[OutputLimits<T>; N] {
            &self.limits
        }
    }

    impl<T: Real + RealField, const N: usize> Controller for Indi<T, N> {
        type Scalar = T;
        type Setpoint = SVector<T, N>;
        type Measurement = IndiMeasurement<T, N>;
        type Output = SVector<T, N>;

        /// Computes $u = \operatorname{sat}(u_0 + G^{-1} (\nu - \dot{x}_0))$.
        ///
        /// # Arguments
        ///
        /// * `setpoint` - The desired acceleration $\nu$.
        /// * `measurement` - The measured acceleration $\dot{x}_0$ and actuator positions $u_0$.
        /// * `time_step` - The sample period, in seconds; only checked.
        ///
        /// # Returns
        ///
        /// The saturated actuator command $u$.
        ///
        /// # Errors
        ///
        /// [`ControlError::NonFinite`] if an input is NaN or $\pm\infty$, and
        /// [`ControlError::InvalidParameter`] if `time_step` is not positive.
        ///
        /// # Examples
        ///
        /// ```
        /// # use nalgebra::{Matrix1, Vector1};
        /// # use regulate::nonlinear::{Indi, IndiMeasurement};
        /// # use regulate::{ControlError, Controller, OutputLimits};
        /// let mut controller = Indi::new(Matrix1::new(1.0), [OutputLimits::symmetric(1.0)?])?;
        /// let measured = IndiMeasurement { acceleration: Vector1::new(0.0), actuator: Vector1::new(0.9) };
        /// assert_eq!(controller.update(&Vector1::new(5.0), &measured, 0.002)?, Vector1::new(1.0));
        /// # Ok::<(), ControlError>(())
        /// ```
        fn update(
            &mut self,
            setpoint: &SVector<T, N>,
            measurement: &IndiMeasurement<T, N>,
            time_step: T,
        ) -> Result<SVector<T, N>, ControlError> {
            if !time_step.is_finite() {
                return Err(ControlError::NonFinite);
            }
            if time_step <= T::ZERO {
                return Err(ControlError::InvalidParameter);
            }
            check_finite(setpoint)?;
            check_finite(&measurement.acceleration)?;
            check_finite(&measurement.actuator)?;
            let mut command = measurement.actuator + self.inverse_effectiveness * (setpoint - measurement.acceleration);
            check_finite(&command)?;
            for (channel, channel_limits) in command.iter_mut().zip(self.limits.iter()) {
                *channel = channel_limits.clamp(*channel);
            }
            Ok(command)
        }

        /// Does nothing: INDI keeps no state between steps.
        ///
        /// # Examples
        ///
        /// ```
        /// # use nalgebra::Matrix1;
        /// # use regulate::nonlinear::Indi;
        /// # use regulate::{ControlError, Controller, OutputLimits};
        /// let mut controller = Indi::new(Matrix1::new(1.0), [OutputLimits::symmetric(1.0)?])?;
        /// controller.reset();
        /// # Ok::<(), ControlError>(())
        /// ```
        fn reset(&mut self) {}
    }

    #[cfg(test)]
    mod tests {
        use super::*;
        use nalgebra::{Matrix2, Vector2};

        #[test]
        fn indi_inverts_a_coupled_effectiveness_and_rejects_bad_inputs() {
            let limits = [OutputLimits::symmetric(10.0).unwrap(); 2];
            let effectiveness = Matrix2::new(2.0, 1.0, 0.0, 1.0);
            let mut controller = Indi::new(effectiveness, limits).unwrap();
            let measured = IndiMeasurement {
                acceleration: Vector2::new(0.5, -0.5),
                actuator: Vector2::new(1.0, 1.0),
            };
            let desired = Vector2::new(1.5, 0.5);
            let command = controller.update(&desired, &measured, 0.01).unwrap();
            // The increment reproduces the acceleration error: G (u - u0) = nu - x0'.
            let increment = effectiveness * (command - measured.actuator);
            assert!((increment - (desired - measured.acceleration)).abs().max() < 1e-12);
            assert_eq!(
                controller.update(&desired, &measured, 0.0),
                Err(ControlError::InvalidParameter)
            );
            assert_eq!(
                controller.update(&desired, &measured, f64::NAN),
                Err(ControlError::NonFinite)
            );
            let bad = IndiMeasurement {
                acceleration: Vector2::new(f64::NAN, 0.0),
                actuator: Vector2::zeros(),
            };
            assert_eq!(controller.update(&desired, &bad, 0.01), Err(ControlError::NonFinite));
            assert_eq!(
                Indi::new(Matrix2::new(f64::INFINITY, 0.0, 0.0, 1.0), limits),
                Err(ControlError::NonFinite)
            );
            controller.reset();
        }
    }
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
