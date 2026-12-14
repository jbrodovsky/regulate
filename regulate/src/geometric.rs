//! Geometric control on SO(3) and SE(3) (tier 3).
//!
//! Attitude and pose tracking defined on the manifold rather than in Euler angles or local
//! coordinates, so the errors are global and singularity-free. The laws follow Lee, Leok and
//! McClamroch, "Geometric tracking control of a quadrotor UAV on SE(3)" (CDC 2010), for a rigid
//! body with inertia $J$:
//!
//! ```math
//! J \dot{\Omega} + \Omega \times J \Omega = M
//! ```
//!
//! Conventions match `estimate`'s Lie groups:
//!
//! - An attitude is a [`UnitQuaternion`] $R$ that maps body-frame vectors to the world frame.
//! - Angular velocity $\Omega$ is in the body frame, so $\dot{R} = R \hat{\Omega}$, and torques
//!   $M$ and body forces are in the body frame too.
//! - The attitude error is a right (body-frame) perturbation of the reference. For a rotation
//!   $\varphi = R \boxminus R_d = \operatorname{Log}(R_d^\top R)$,
//!   $e_R = \frac{\sin\lVert\varphi\rVert}{\lVert\varphi\rVert} \varphi$, which is $\varphi$ to
//!   first order.
//!
//! Positions, velocities and accelerations are in the world frame, in SI units. The laws are
//! static, so the controllers keep no state and `reset` does nothing. nalgebra implements
//! `RealField` for floats only with `std` or `libm`, so this module needs one of them.
//!
//! # Examples
//!
//! A half-turn slew of a spacecraft back to its reference attitude:
//!
//! ```
//! use nalgebra::{Matrix3, UnitQuaternion, Vector3};
//! use regulate::geometric::{AttitudeController, AttitudeGains, AttitudeReference, AttitudeState};
//! use regulate::{ControlError, Controller, OutputLimits};
//!
//! let inertia = Matrix3::from_diagonal(&Vector3::new(0.02, 0.02, 0.04));
//! let gains = AttitudeGains { attitude: 0.5, rate: 0.2 };
//! let mut controller = AttitudeController::new(gains, inertia, [OutputLimits::symmetric(1.0)?; 3])?;
//! let reference = AttitudeReference::constant(UnitQuaternion::identity());
//! let mut state = AttitudeState {
//!     attitude: UnitQuaternion::from_scaled_axis(Vector3::new(0.0, 2.5, 0.0)),
//!     angular_velocity: Vector3::zeros(),
//! };
//! let time_step = 1e-3;
//! for _ in 0..10_000 {
//!     let torque = controller.update(&reference, &state, time_step)?;
//!     // J Ω' = M - Ω × J Ω, and R' = R Ω^ (body-frame rate, so a right product).
//!     let gyroscopic = state.angular_velocity.cross(&(inertia * state.angular_velocity));
//!     let acceleration = inertia.try_inverse().unwrap_or_default() * (torque - gyroscopic);
//!     state.angular_velocity += acceleration * time_step;
//!     state.attitude *= UnitQuaternion::from_scaled_axis(state.angular_velocity * time_step);
//! }
//! assert!(state.attitude.angle() < 1e-6);
//! # Ok::<(), ControlError>(())
//! ```

use nalgebra::{Cholesky, Matrix3, RealField, UnitQuaternion, Vector3};

use crate::linear::{check_finite, check_symmetric};
use crate::{ControlError, Controller, OutputLimits, Real};

/// Returns $m^\vee$, the vector of a skew-symmetric matrix $m = \hat{v}$, so that $\hat{v} a = v \times a$.
fn vee<T: Real + RealField>(matrix: &Matrix3<T>) -> Vector3<T> {
    Vector3::new(matrix.m32, matrix.m13, matrix.m21)
}

/// Returns `Ok(())` if every coordinate of the quaternion is finite.
fn check_attitude<T: Real + RealField>(attitude: &UnitQuaternion<T>) -> Result<(), ControlError> {
    check_finite(&attitude.as_ref().coords)
}

/// Returns `Ok(())` if a gain is finite and strictly positive.
fn check_positive<T: Real>(gain: T) -> Result<(), ControlError> {
    if !gain.is_finite() {
        Err(ControlError::NonFinite)
    } else if gain > T::ZERO {
        Ok(())
    } else {
        Err(ControlError::InvalidParameter)
    }
}

/// Returns `Ok(())` if a time step is finite and positive. The laws are static, so it is only checked.
fn check_time_step<T: Real>(time_step: T) -> Result<(), ControlError> {
    if !time_step.is_finite() {
        Err(ControlError::NonFinite)
    } else if time_step > T::ZERO {
        Ok(())
    } else {
        Err(ControlError::InvalidParameter)
    }
}

/// Clamps each axis of a vector to its limits.
fn saturate<T: Real + RealField>(vector: &Vector3<T>, limits: &[OutputLimits<T>; 3]) -> Vector3<T> {
    let mut saturated = *vector;
    for (entry, axis_limits) in saturated.iter_mut().zip(limits.iter()) {
        *entry = axis_limits.clamp(*entry);
    }
    saturated
}

/// Returns the attitude error $e_R$ of an attitude $R$ from a reference $R_d$.
///
/// ```math
/// e_R = \tfrac{1}{2} \left( R_d^\top R - R^\top R_d \right)^\vee
/// ```
///
/// It is zero when $R = R_d$, equals $\sin\theta$ times the body-frame axis for an error of
/// $\theta$ about that axis, and vanishes again at $\theta = \pi$, the one unstable equilibrium
/// of the attitude law.
///
/// # Arguments
///
/// * `reference` - The reference attitude $R_d$.
/// * `attitude` - The attitude $R$.
///
/// # Returns
///
/// $e_R$, in the body frame.
///
/// # Examples
///
/// ```
/// use nalgebra::{UnitQuaternion, Vector3};
/// use regulate::geometric::attitude_error;
///
/// let attitude = UnitQuaternion::from_scaled_axis(Vector3::new(0.0, 0.0, 0.3_f64));
/// let error = attitude_error(&UnitQuaternion::identity(), &attitude);
/// assert!((error - Vector3::new(0.0, 0.0, 0.3_f64.sin())).norm() < 1e-15);
/// ```
pub fn attitude_error<T: Real + RealField>(reference: &UnitQuaternion<T>, attitude: &UnitQuaternion<T>) -> Vector3<T> {
    let actual = attitude.to_rotation_matrix().into_inner();
    let desired = reference.to_rotation_matrix().into_inner();
    let relative = desired.transpose() * actual;
    vee(&(relative - relative.transpose())) * T::HALF
}

/// The measured attitude and body angular velocity of a rigid body.
///
/// # Examples
///
/// ```
/// use nalgebra::{UnitQuaternion, Vector3};
/// use regulate::geometric::AttitudeState;
///
/// let state = AttitudeState { attitude: UnitQuaternion::identity(), angular_velocity: Vector3::new(0.0, 0.0, 1.0_f64) };
/// assert_eq!(state.angular_velocity.z, 1.0);
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct AttitudeState<T: Real + RealField> {
    /// The attitude $R$, mapping body-frame vectors to the world frame.
    pub attitude: UnitQuaternion<T>,
    /// The angular velocity $\Omega$ in the body frame, in rad/s.
    pub angular_velocity: Vector3<T>,
}

/// A reference attitude trajectory: $R_d$ and its body-frame rate and acceleration.
///
/// The rates are those of the reference frame itself, $\dot{R}_d = R_d \hat{\Omega}_d$.
///
/// # Examples
///
/// ```
/// use nalgebra::{UnitQuaternion, Vector3};
/// use regulate::geometric::AttitudeReference;
///
/// let spin = AttitudeReference {
///     attitude: UnitQuaternion::identity(),
///     angular_velocity: Vector3::new(0.0, 0.0, 0.5_f64),
///     angular_acceleration: Vector3::zeros(),
/// };
/// assert_eq!(spin.angular_velocity.z, 0.5);
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct AttitudeReference<T: Real + RealField> {
    /// The reference attitude $R_d$.
    pub attitude: UnitQuaternion<T>,
    /// The reference angular velocity $\Omega_d$, in the reference frame, in rad/s.
    pub angular_velocity: Vector3<T>,
    /// The reference angular acceleration $\dot{\Omega}_d$, in the reference frame, in rad/s².
    pub angular_acceleration: Vector3<T>,
}

impl<T: Real + RealField> AttitudeReference<T> {
    /// Creates a constant reference attitude, with zero rate and acceleration.
    ///
    /// # Arguments
    ///
    /// * `attitude` - The reference attitude $R_d$.
    ///
    /// # Returns
    ///
    /// The reference $(R_d, 0, 0)$.
    ///
    /// # Examples
    ///
    /// ```
    /// use nalgebra::UnitQuaternion;
    /// use regulate::geometric::AttitudeReference;
    ///
    /// let hold = AttitudeReference::<f64>::constant(UnitQuaternion::identity());
    /// assert_eq!(hold.angular_velocity.norm(), 0.0);
    /// ```
    pub fn constant(attitude: UnitQuaternion<T>) -> Self {
        Self {
            attitude,
            angular_velocity: Vector3::zeros(),
            angular_acceleration: Vector3::zeros(),
        }
    }
}

/// The gains of an [`AttitudeController`]: $k_R$ on attitude error and $k_\Omega$ on rate error.
///
/// Any positive pair gives almost-global exponential stability. For a principal inertia $J_i$,
/// $k_R \approx J_i \omega_n^2$ and $k_\Omega \approx 2 \zeta J_i \omega_n$ set the small-angle
/// natural frequency $\omega_n$ and damping $\zeta$ about that axis.
///
/// # Examples
///
/// ```
/// use regulate::geometric::AttitudeGains;
///
/// // J = 0.02 kg·m², ω_n = 5 rad/s, ζ = 1.
/// let gains = AttitudeGains { attitude: 0.02 * 25.0, rate: 2.0 * 0.02 * 5.0_f64 };
/// assert!((gains.rate - 0.2).abs() < 1e-12);
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct AttitudeGains<T: Real> {
    /// The attitude gain $k_R > 0$, in N·m (per unit of $e_R$).
    pub attitude: T,
    /// The rate gain $k_\Omega > 0$, in N·m·s/rad.
    pub rate: T,
}

/// Geometric attitude tracking on SO(3) for a rigid body with inertia $J$.
///
/// ```math
/// \begin{aligned}
/// e_R &= \tfrac{1}{2} \left( R_d^\top R - R^\top R_d \right)^\vee, \qquad
/// e_\Omega = \Omega - R^\top R_d \Omega_d \\
/// M &= \operatorname{sat}\left( -k_R e_R - k_\Omega e_\Omega + \Omega \times J \Omega
///   - J \left( \hat{\Omega} R^\top R_d \Omega_d - R^\top R_d \dot{\Omega}_d \right) \right)
/// \end{aligned}
/// ```
///
/// Unsaturated, the tracking error converges exponentially from every attitude error below a
/// half turn, and from almost every attitude: only the set where $R_d^\top R$ is a rotation by
/// exactly $\pi$ does not converge. The torque is saturated per body axis.
///
/// # Examples
///
/// ```
/// use nalgebra::{Matrix3, UnitQuaternion, Vector3};
/// use regulate::geometric::{AttitudeController, AttitudeGains, AttitudeReference, AttitudeState};
/// use regulate::{ControlError, Controller, OutputLimits};
///
/// let gains = AttitudeGains { attitude: 2.0, rate: 1.0 };
/// let mut controller = AttitudeController::new(gains, Matrix3::identity(), [OutputLimits::symmetric(10.0)?; 3])?;
/// let reference = AttitudeReference::constant(UnitQuaternion::identity());
/// // A small roll error and no rate: M = -k_R sin(0.1) about x.
/// let state = AttitudeState {
///     attitude: UnitQuaternion::from_scaled_axis(Vector3::new(0.1, 0.0, 0.0)),
///     angular_velocity: Vector3::zeros(),
/// };
/// let torque = controller.update(&reference, &state, 0.01)?;
/// assert!((torque - Vector3::new(-2.0 * 0.1_f64.sin(), 0.0, 0.0)).norm() < 1e-12);
/// # Ok::<(), ControlError>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AttitudeController<T: Real + RealField> {
    gains: AttitudeGains<T>,
    inertia: Matrix3<T>,
    limits: [OutputLimits<T>; 3],
}

impl<T: Real + RealField> AttitudeController<T> {
    /// Creates an attitude controller.
    ///
    /// # Arguments
    ///
    /// * `gains` - The gains $k_R$ and $k_\Omega$.
    /// * `inertia` - The body-frame inertia $J$, in kg·m², symmetric positive definite.
    /// * `limits` - The torque limits about each body axis, in N·m.
    ///
    /// # Returns
    ///
    /// The controller.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if a gain or an entry of $J$ is NaN or $\pm\infty$, and
    /// [`ControlError::InvalidParameter`] if a gain is not positive or $J$ is not symmetric
    /// positive definite.
    ///
    /// # Examples
    ///
    /// ```
    /// use nalgebra::Matrix3;
    /// use regulate::geometric::{AttitudeController, AttitudeGains};
    /// use regulate::{ControlError, OutputLimits};
    ///
    /// let gains = AttitudeGains { attitude: 1.0, rate: 0.5 };
    /// let limits = [OutputLimits::symmetric(1.0)?; 3];
    /// assert!(AttitudeController::new(gains, Matrix3::identity(), limits).is_ok());
    /// assert_eq!(
    ///     AttitudeController::new(gains, -Matrix3::identity(), limits),
    ///     Err(ControlError::InvalidParameter)
    /// );
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn new(
        gains: AttitudeGains<T>,
        inertia: Matrix3<T>,
        limits: [OutputLimits<T>; 3],
    ) -> Result<Self, ControlError> {
        check_positive(gains.attitude)?;
        check_positive(gains.rate)?;
        check_finite(&inertia)?;
        check_symmetric(&inertia)?;
        if Cholesky::new(inertia).is_none() {
            return Err(ControlError::InvalidParameter);
        }
        Ok(Self { gains, inertia, limits })
    }

    /// Returns the gains.
    ///
    /// # Returns
    ///
    /// $k_R$ and $k_\Omega$.
    ///
    /// # Examples
    ///
    /// ```
    /// use nalgebra::Matrix3;
    /// use regulate::geometric::{AttitudeController, AttitudeGains};
    /// use regulate::{ControlError, OutputLimits};
    ///
    /// let gains = AttitudeGains { attitude: 1.0, rate: 0.5 };
    /// let controller = AttitudeController::new(gains, Matrix3::<f64>::identity(), [OutputLimits::symmetric(1.0)?; 3])?;
    /// assert_eq!(controller.gains(), &gains);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn gains(&self) -> &AttitudeGains<T> {
        &self.gains
    }

    /// Returns the inertia $J$.
    ///
    /// # Returns
    ///
    /// $J$, in kg·m².
    ///
    /// # Examples
    ///
    /// ```
    /// use nalgebra::Matrix3;
    /// use regulate::geometric::{AttitudeController, AttitudeGains};
    /// use regulate::{ControlError, OutputLimits};
    ///
    /// let gains = AttitudeGains { attitude: 1.0, rate: 0.5 };
    /// let controller = AttitudeController::new(gains, Matrix3::<f64>::identity(), [OutputLimits::symmetric(1.0)?; 3])?;
    /// assert_eq!(controller.inertia(), &Matrix3::identity());
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn inertia(&self) -> &Matrix3<T> {
        &self.inertia
    }

    /// Returns the torque limits about each body axis.
    ///
    /// # Returns
    ///
    /// The limits, in N·m.
    ///
    /// # Examples
    ///
    /// ```
    /// use nalgebra::Matrix3;
    /// use regulate::geometric::{AttitudeController, AttitudeGains};
    /// use regulate::{ControlError, OutputLimits};
    ///
    /// let gains = AttitudeGains { attitude: 1.0, rate: 0.5 };
    /// let controller = AttitudeController::new(gains, Matrix3::<f64>::identity(), [OutputLimits::symmetric(2.0)?; 3])?;
    /// assert_eq!(controller.limits()[2].upper(), 2.0);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn limits(&self) -> &[OutputLimits<T>; 3] {
        &self.limits
    }

    /// Computes the unsaturated torque after every input has been checked.
    fn torque(&self, reference: &AttitudeReference<T>, state: &AttitudeState<T>) -> Result<Vector3<T>, ControlError> {
        check_attitude(&reference.attitude)?;
        check_finite(&reference.angular_velocity)?;
        check_finite(&reference.angular_acceleration)?;
        check_attitude(&state.attitude)?;
        check_finite(&state.angular_velocity)?;
        let actual = state.attitude.to_rotation_matrix().into_inner();
        let desired = reference.attitude.to_rotation_matrix().into_inner();
        // R^T R_d carries reference-frame vectors into the body frame.
        let to_body = actual.transpose() * desired;
        let attitude_error = vee(&(to_body.transpose() - to_body)) * T::HALF;
        let reference_rate = to_body * reference.angular_velocity;
        let rate = state.angular_velocity;
        let rate_error = rate - reference_rate;
        let gyroscopic = rate.cross(&(self.inertia * rate));
        let reference_acceleration = rate.cross(&reference_rate) - to_body * reference.angular_acceleration;
        let torque = -attitude_error * self.gains.attitude - rate_error * self.gains.rate + gyroscopic
            - self.inertia * reference_acceleration;
        check_finite(&torque)?;
        Ok(torque)
    }
}

impl<T: Real + RealField> Controller for AttitudeController<T> {
    type Scalar = T;
    type Setpoint = AttitudeReference<T>;
    type Measurement = AttitudeState<T>;
    type Output = Vector3<T>;

    /// Computes the saturated body torque $M$. `time_step` is only checked, since the law is
    /// static.
    fn update(
        &mut self,
        setpoint: &AttitudeReference<T>,
        measurement: &AttitudeState<T>,
        time_step: T,
    ) -> Result<Vector3<T>, ControlError> {
        check_time_step(time_step)?;
        let torque = self.torque(setpoint, measurement)?;
        Ok(saturate(&torque, &self.limits))
    }

    /// Does nothing: the law is static.
    fn reset(&mut self) {}
}

/// The measured pose and velocities of a rigid body.
///
/// # Examples
///
/// ```
/// use nalgebra::{UnitQuaternion, Vector3};
/// use regulate::geometric::{AttitudeState, PoseState};
///
/// let at_rest = PoseState {
///     position: Vector3::new(1.0, 2.0, 3.0_f64),
///     velocity: Vector3::zeros(),
///     attitude: AttitudeState { attitude: UnitQuaternion::identity(), angular_velocity: Vector3::zeros() },
/// };
/// assert_eq!(at_rest.position.z, 3.0);
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct PoseState<T: Real + RealField> {
    /// The position $x$ in the world frame, in m.
    pub position: Vector3<T>,
    /// The velocity $v = \dot{x}$ in the world frame, in m/s.
    pub velocity: Vector3<T>,
    /// The attitude and body angular velocity.
    pub attitude: AttitudeState<T>,
}

/// A reference pose trajectory: position, velocity and acceleration, and an attitude reference.
///
/// # Examples
///
/// ```
/// use nalgebra::{UnitQuaternion, Vector3};
/// use regulate::geometric::PoseReference;
///
/// let hover = PoseReference::constant(Vector3::new(0.0, 0.0, 10.0_f64), UnitQuaternion::identity());
/// assert_eq!(hover.acceleration.norm(), 0.0);
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct PoseReference<T: Real + RealField> {
    /// The reference position $x_d$ in the world frame, in m.
    pub position: Vector3<T>,
    /// The reference velocity $\dot{x}_d$ in the world frame, in m/s.
    pub velocity: Vector3<T>,
    /// The reference acceleration $\ddot{x}_d$ in the world frame, in m/s².
    pub acceleration: Vector3<T>,
    /// The reference attitude trajectory.
    pub attitude: AttitudeReference<T>,
}

impl<T: Real + RealField> PoseReference<T> {
    /// Creates a constant reference pose, with zero velocities and accelerations.
    ///
    /// # Arguments
    ///
    /// * `position` - The reference position $x_d$, in m.
    /// * `attitude` - The reference attitude $R_d$.
    ///
    /// # Returns
    ///
    /// The reference.
    ///
    /// # Examples
    ///
    /// ```
    /// use nalgebra::{UnitQuaternion, Vector3};
    /// use regulate::geometric::PoseReference;
    ///
    /// let target = PoseReference::constant(Vector3::new(1.0_f64, 0.0, 0.0), UnitQuaternion::identity());
    /// assert_eq!(target.velocity.norm(), 0.0);
    /// ```
    pub fn constant(position: Vector3<T>, attitude: UnitQuaternion<T>) -> Self {
        Self {
            position,
            velocity: Vector3::zeros(),
            acceleration: Vector3::zeros(),
            attitude: AttitudeReference::constant(attitude),
        }
    }
}

/// The translational gains $k_x$ on position and $k_v$ on velocity, of a
/// [`TranslationController`] or a [`PoseController`].
///
/// For a mass $m$, $k_x = m \omega_n^2$ and $k_v = 2 \zeta m \omega_n$ set the natural frequency
/// $\omega_n$ and damping $\zeta$ of each axis exactly, since the translational error dynamics
/// are linear.
///
/// # Examples
///
/// ```
/// use regulate::geometric::PositionGains;
///
/// // m = 2 kg, ω_n = 1 rad/s, ζ = 1.
/// let gains = PositionGains { position: 2.0_f64, velocity: 4.0 };
/// assert_eq!(gains.velocity, 2.0 * gains.position);
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct PositionGains<T: Real> {
    /// The position gain $k_x > 0$, in N/m.
    pub position: T,
    /// The velocity gain $k_v > 0$, in N·s/m.
    pub velocity: T,
}

/// A reference translational trajectory: position, velocity and acceleration in the world frame.
///
/// # Examples
///
/// ```
/// use nalgebra::Vector3;
/// use regulate::geometric::TranslationReference;
///
/// let hover = TranslationReference::constant(Vector3::new(0.0, 0.0, 10.0_f64));
/// assert_eq!(hover.velocity.norm(), 0.0);
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct TranslationReference<T: Real + RealField> {
    /// The reference position $x_d$ in the world frame, in m.
    pub position: Vector3<T>,
    /// The reference velocity $\dot{x}_d$ in the world frame, in m/s.
    pub velocity: Vector3<T>,
    /// The reference acceleration $\ddot{x}_d$ in the world frame, in m/s².
    pub acceleration: Vector3<T>,
}

impl<T: Real + RealField> TranslationReference<T> {
    /// Creates a constant reference position, with zero velocity and acceleration.
    ///
    /// # Arguments
    ///
    /// * `position` - The reference position $x_d$, in m.
    ///
    /// # Returns
    ///
    /// The reference.
    ///
    /// # Examples
    ///
    /// ```
    /// use nalgebra::Vector3;
    /// use regulate::geometric::TranslationReference;
    ///
    /// let target = TranslationReference::constant(Vector3::new(1.0_f64, 0.0, 0.0));
    /// assert_eq!(target.acceleration.norm(), 0.0);
    /// ```
    pub fn constant(position: Vector3<T>) -> Self {
        Self {
            position,
            velocity: Vector3::zeros(),
            acceleration: Vector3::zeros(),
        }
    }
}

/// The measured position and velocity of a body in the world frame.
///
/// # Examples
///
/// ```
/// use nalgebra::Vector3;
/// use regulate::geometric::TranslationState;
///
/// let at_rest = TranslationState { position: Vector3::new(1.0, 2.0, 3.0_f64), velocity: Vector3::zeros() };
/// assert_eq!(at_rest.position.y, 2.0);
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct TranslationState<T: Real + RealField> {
    /// The position $x$ in the world frame, in m.
    pub position: Vector3<T>,
    /// The velocity $v = \dot{x}$ in the world frame, in m/s.
    pub velocity: Vector3<T>,
}

/// Returns the unsaturated world-frame force that drives a mass along a reference trajectory.
///
/// ```math
/// F = m (\ddot{x}_d - g) - k_x (x - x_d) - k_v (v - \dot{x}_d)
/// ```
fn translational_force<T: Real + RealField>(
    gains: &PositionGains<T>,
    mass: T,
    gravity: &Vector3<T>,
    reference: &TranslationReference<T>,
    state: &TranslationState<T>,
) -> Result<Vector3<T>, ControlError> {
    check_finite(&reference.position)?;
    check_finite(&reference.velocity)?;
    check_finite(&reference.acceleration)?;
    check_finite(&state.position)?;
    check_finite(&state.velocity)?;
    let position_error = state.position - reference.position;
    let velocity_error = state.velocity - reference.velocity;
    let force =
        (reference.acceleration - gravity) * mass - position_error * gains.position - velocity_error * gains.velocity;
    check_finite(&force)?;
    Ok(force)
}

/// Translational tracking of a point mass $m$, returning the world-frame force to apply.
///
/// The dynamics are $m \ddot{x} = F + m g$, with $g$ the gravitational acceleration in the world
/// frame. The force cancels gravity, feeds the reference acceleration forward and closes a PD
/// loop, and is saturated per world axis:
///
/// ```math
/// e_x = x - x_d, \quad e_v = v - \dot{x}_d, \qquad
/// F = \operatorname{sat}\left( m (\ddot{x}_d - g) - k_x e_x - k_v e_v \right)
/// ```
///
/// Unsaturated, each axis of the error obeys $m \ddot{e}_x + k_v \dot{e}_x + k_x e_x = 0$. It is
/// the outer loop of pose control: a fully actuated body rotates $F$ into its body frame (as
/// [`PoseController`] does), and a body that thrusts along one axis points that axis along $F$.
/// The law is static, so it keeps no state and `reset` does nothing.
///
/// # Examples
///
/// ```
/// use nalgebra::Vector3;
/// use regulate::geometric::{PositionGains, TranslationController, TranslationReference, TranslationState};
/// use regulate::{ControlError, Controller, OutputLimits};
///
/// let gains = PositionGains { position: 2.0, velocity: 4.0 };
/// let gravity = Vector3::new(0.0, 0.0, -9.81);
/// let mut controller = TranslationController::new(gains, 2.0, gravity, [OutputLimits::symmetric(50.0)?; 3])?;
/// // On the reference, the force only holds the 2 kg body up against gravity.
/// let reference = TranslationReference::constant(Vector3::new(0.0, 0.0, 5.0));
/// let state = TranslationState { position: Vector3::new(0.0, 0.0, 5.0), velocity: Vector3::zeros() };
/// let force = controller.update(&reference, &state, 0.01)?;
/// assert!((force - Vector3::new(0.0, 0.0, 19.62)).norm() < 1e-12);
/// # Ok::<(), ControlError>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TranslationController<T: Real + RealField> {
    gains: PositionGains<T>,
    mass: T,
    gravity: Vector3<T>,
    limits: [OutputLimits<T>; 3],
}

impl<T: Real + RealField> TranslationController<T> {
    /// Creates a translational controller.
    ///
    /// # Arguments
    ///
    /// * `gains` - The gains $k_x$ and $k_v$.
    /// * `mass` - The mass $m$, in kg.
    /// * `gravity` - The gravitational acceleration $g$ in the world frame, in m/s², for
    ///   example $(0, 0, -9.81)$ with $z$ up. Zero in orbit or for a body that floats.
    /// * `limits` - The force limits along each world axis, in N.
    ///
    /// # Returns
    ///
    /// The controller.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if a gain, the mass or gravity is NaN or $\pm\infty$, and
    /// [`ControlError::InvalidParameter`] if a gain or the mass is not positive.
    ///
    /// # Examples
    ///
    /// ```
    /// use nalgebra::Vector3;
    /// use regulate::geometric::{PositionGains, TranslationController};
    /// use regulate::{ControlError, OutputLimits};
    ///
    /// let gains = PositionGains { position: 2.0, velocity: -4.0 };
    /// assert_eq!(
    ///     TranslationController::new(gains, 1.0, Vector3::zeros(), [OutputLimits::symmetric(10.0)?; 3]),
    ///     Err(ControlError::InvalidParameter)
    /// );
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn new(
        gains: PositionGains<T>,
        mass: T,
        gravity: Vector3<T>,
        limits: [OutputLimits<T>; 3],
    ) -> Result<Self, ControlError> {
        check_positive(gains.position)?;
        check_positive(gains.velocity)?;
        check_positive(mass)?;
        check_finite(&gravity)?;
        Ok(Self {
            gains,
            mass,
            gravity,
            limits,
        })
    }

    /// Returns the gains.
    ///
    /// # Returns
    ///
    /// $k_x$ and $k_v$.
    ///
    /// # Examples
    ///
    /// ```
    /// # use nalgebra::Vector3;
    /// # use regulate::geometric::{PositionGains, TranslationController};
    /// # use regulate::{ControlError, OutputLimits};
    /// let gains = PositionGains { position: 2.0, velocity: 4.0 };
    /// let controller = TranslationController::new(gains, 1.0, Vector3::zeros(), [OutputLimits::symmetric(10.0)?; 3])?;
    /// assert_eq!(controller.gains(), &gains);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn gains(&self) -> &PositionGains<T> {
        &self.gains
    }

    /// Returns the mass $m$.
    ///
    /// # Returns
    ///
    /// $m$, in kg.
    ///
    /// # Examples
    ///
    /// ```
    /// # use nalgebra::Vector3;
    /// # use regulate::geometric::{PositionGains, TranslationController};
    /// # use regulate::{ControlError, OutputLimits};
    /// # let gains = PositionGains { position: 2.0, velocity: 4.0 };
    /// let controller = TranslationController::new(gains, 1.5, Vector3::zeros(), [OutputLimits::symmetric(10.0)?; 3])?;
    /// assert_eq!(controller.mass(), 1.5);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn mass(&self) -> T {
        self.mass
    }

    /// Returns the gravitational acceleration $g$ in the world frame.
    ///
    /// # Returns
    ///
    /// $g$, in m/s².
    ///
    /// # Examples
    ///
    /// ```
    /// # use nalgebra::Vector3;
    /// # use regulate::geometric::{PositionGains, TranslationController};
    /// # use regulate::{ControlError, OutputLimits};
    /// # let gains = PositionGains { position: 2.0, velocity: 4.0 };
    /// let gravity = Vector3::new(0.0, 0.0, -9.81);
    /// let controller = TranslationController::new(gains, 1.0, gravity, [OutputLimits::symmetric(10.0)?; 3])?;
    /// assert_eq!(controller.gravity(), &gravity);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn gravity(&self) -> &Vector3<T> {
        &self.gravity
    }

    /// Returns the force limits along each world axis.
    ///
    /// # Returns
    ///
    /// The limits on $F_x$, $F_y$ and $F_z$, in N.
    ///
    /// # Examples
    ///
    /// ```
    /// # use nalgebra::Vector3;
    /// # use regulate::geometric::{PositionGains, TranslationController};
    /// # use regulate::{ControlError, OutputLimits};
    /// # let gains = PositionGains { position: 2.0, velocity: 4.0 };
    /// let controller = TranslationController::new(gains, 1.0, Vector3::zeros(), [OutputLimits::symmetric(10.0)?; 3])?;
    /// assert!(controller.limits().iter().all(|limits| limits.upper() == 10.0));
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn limits(&self) -> &[OutputLimits<T>; 3] {
        &self.limits
    }
}

impl<T: Real + RealField> Controller for TranslationController<T> {
    type Scalar = T;
    type Setpoint = TranslationReference<T>;
    type Measurement = TranslationState<T>;
    type Output = Vector3<T>;

    fn update(
        &mut self,
        setpoint: &TranslationReference<T>,
        measurement: &TranslationState<T>,
        time_step: T,
    ) -> Result<Vector3<T>, ControlError> {
        check_time_step(time_step)?;
        let force = translational_force(&self.gains, self.mass, &self.gravity, setpoint, measurement)?;
        Ok(saturate(&force, &self.limits))
    }

    fn reset(&mut self) {}
}

/// A body-frame force and torque.
///
/// # Examples
///
/// ```
/// use nalgebra::Vector3;
/// use regulate::geometric::Wrench;
///
/// let wrench = Wrench { force: Vector3::new(0.0, 0.0, 9.81_f64), torque: Vector3::zeros() };
/// assert_eq!(wrench.torque.norm(), 0.0);
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Wrench<T: Real + RealField> {
    /// The force $f$ in the body frame, in N.
    pub force: Vector3<T>,
    /// The torque $M$ in the body frame, in N·m.
    pub torque: Vector3<T>,
}

/// Geometric pose tracking on SE(3) for a fully actuated rigid body of mass $m$.
///
/// The translational dynamics are $m \ddot{x} = R f + m g$, with $f$ the body-frame force and
/// $g$ the gravitational acceleration in the world frame. The force cancels gravity, feeds the
/// reference acceleration forward and closes a PD loop in the world frame, then is rotated into
/// the body frame; the torque comes from the [`AttitudeController`]:
///
/// ```math
/// \begin{aligned}
/// e_x &= x - x_d, \qquad e_v = v - \dot{x}_d \\
/// f &= \operatorname{sat}\left( R^\top \left( m (\ddot{x}_d - g) - k_x e_x - k_v e_v \right) \right)
/// \end{aligned}
/// ```
///
/// Unsaturated, each axis of the position error obeys $m \ddot{e}_x + k_v \dot{e}_x + k_x e_x = 0$
/// whatever the attitude, so it converges exponentially; the attitude converges as in
/// [`AttitudeController`]. A vehicle that can only thrust along one body axis, such as a
/// multirotor, needs the reference attitude chosen from the desired force, which this
/// controller does not do.
///
/// # Examples
///
/// ```
/// use nalgebra::{Matrix3, UnitQuaternion, Vector3};
/// use regulate::geometric::{
///     AttitudeController, AttitudeGains, AttitudeState, PoseController, PoseReference, PoseState, PositionGains,
/// };
/// use regulate::{ControlError, Controller, OutputLimits};
///
/// let attitude = AttitudeController::new(
///     AttitudeGains { attitude: 1.0, rate: 0.5 },
///     Matrix3::identity(),
///     [OutputLimits::symmetric(1.0)?; 3],
/// )?;
/// let gravity = Vector3::new(0.0, 0.0, -9.81);
/// let gains = PositionGains { position: 2.0, velocity: 4.0 };
/// let mut controller = PoseController::new(gains, 2.0, gravity, [OutputLimits::symmetric(50.0)?; 3], attitude)?;
/// // On the reference, the force only holds the 2 kg body up against gravity.
/// let reference = PoseReference::constant(Vector3::zeros(), UnitQuaternion::identity());
/// let state = PoseState {
///     position: Vector3::zeros(),
///     velocity: Vector3::zeros(),
///     attitude: AttitudeState { attitude: UnitQuaternion::identity(), angular_velocity: Vector3::zeros() },
/// };
/// let wrench = controller.update(&reference, &state, 0.01)?;
/// assert!((wrench.force - Vector3::new(0.0, 0.0, 19.62)).norm() < 1e-12);
/// # Ok::<(), ControlError>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PoseController<T: Real + RealField> {
    gains: PositionGains<T>,
    mass: T,
    gravity: Vector3<T>,
    force_limits: [OutputLimits<T>; 3],
    attitude: AttitudeController<T>,
}

impl<T: Real + RealField> PoseController<T> {
    /// Creates a pose controller from its translational loop and an attitude controller.
    ///
    /// # Arguments
    ///
    /// * `gains` - The translational gains $k_x$ and $k_v$.
    /// * `mass` - The mass $m$, in kg.
    /// * `gravity` - The gravitational acceleration $g$ in the world frame, in m/s², for
    ///   example $(0, 0, -9.81)$ with $z$ up. Zero in orbit or for a body that floats.
    /// * `force_limits` - The force limits along each body axis, in N.
    /// * `attitude` - The attitude controller that computes the torque.
    ///
    /// # Returns
    ///
    /// The controller.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if a gain, the mass or gravity is NaN or $\pm\infty$, and
    /// [`ControlError::InvalidParameter`] if a gain or the mass is not positive.
    ///
    /// # Examples
    ///
    /// ```
    /// use nalgebra::{Matrix3, Vector3};
    /// use regulate::geometric::{AttitudeController, AttitudeGains, PoseController, PositionGains};
    /// use regulate::{ControlError, OutputLimits};
    ///
    /// let attitude = AttitudeController::new(
    ///     AttitudeGains { attitude: 1.0, rate: 0.5 },
    ///     Matrix3::identity(),
    ///     [OutputLimits::symmetric(1.0)?; 3],
    /// )?;
    /// let gains = PositionGains { position: 2.0, velocity: 4.0 };
    /// let limits = [OutputLimits::symmetric(10.0)?; 3];
    /// assert_eq!(
    ///     PoseController::new(gains, 0.0, Vector3::zeros(), limits, attitude),
    ///     Err(ControlError::InvalidParameter)
    /// );
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn new(
        gains: PositionGains<T>,
        mass: T,
        gravity: Vector3<T>,
        force_limits: [OutputLimits<T>; 3],
        attitude: AttitudeController<T>,
    ) -> Result<Self, ControlError> {
        check_positive(gains.position)?;
        check_positive(gains.velocity)?;
        check_positive(mass)?;
        check_finite(&gravity)?;
        Ok(Self {
            gains,
            mass,
            gravity,
            force_limits,
            attitude,
        })
    }

    /// Returns the translational gains.
    ///
    /// # Returns
    ///
    /// $k_x$ and $k_v$.
    ///
    /// # Examples
    ///
    /// ```
    /// # use nalgebra::{Matrix3, Vector3};
    /// # use regulate::geometric::{AttitudeController, AttitudeGains, PoseController, PositionGains};
    /// # use regulate::{ControlError, OutputLimits};
    /// # let attitude = AttitudeController::new(AttitudeGains { attitude: 1.0, rate: 0.5 }, Matrix3::<f64>::identity(), [OutputLimits::symmetric(1.0)?; 3])?;
    /// let gains = PositionGains { position: 2.0, velocity: 4.0 };
    /// let controller = PoseController::new(gains, 1.0, Vector3::zeros(), [OutputLimits::symmetric(10.0)?; 3], attitude)?;
    /// assert_eq!(controller.gains(), &gains);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn gains(&self) -> &PositionGains<T> {
        &self.gains
    }

    /// Returns the mass $m$.
    ///
    /// # Returns
    ///
    /// $m$, in kg.
    ///
    /// # Examples
    ///
    /// ```
    /// # use nalgebra::{Matrix3, Vector3};
    /// # use regulate::geometric::{AttitudeController, AttitudeGains, PoseController, PositionGains};
    /// # use regulate::{ControlError, OutputLimits};
    /// # let attitude = AttitudeController::new(AttitudeGains { attitude: 1.0, rate: 0.5 }, Matrix3::<f64>::identity(), [OutputLimits::symmetric(1.0)?; 3])?;
    /// # let gains = PositionGains { position: 2.0, velocity: 4.0 };
    /// let controller = PoseController::new(gains, 1.5, Vector3::zeros(), [OutputLimits::symmetric(10.0)?; 3], attitude)?;
    /// assert_eq!(controller.mass(), 1.5);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn mass(&self) -> T {
        self.mass
    }

    /// Returns the gravitational acceleration $g$ in the world frame.
    ///
    /// # Returns
    ///
    /// $g$, in m/s².
    ///
    /// # Examples
    ///
    /// ```
    /// # use nalgebra::{Matrix3, Vector3};
    /// # use regulate::geometric::{AttitudeController, AttitudeGains, PoseController, PositionGains};
    /// # use regulate::{ControlError, OutputLimits};
    /// # let attitude = AttitudeController::new(AttitudeGains { attitude: 1.0, rate: 0.5 }, Matrix3::<f64>::identity(), [OutputLimits::symmetric(1.0)?; 3])?;
    /// # let gains = PositionGains { position: 2.0, velocity: 4.0 };
    /// let gravity = Vector3::new(0.0, 0.0, -9.81);
    /// let controller = PoseController::new(gains, 1.0, gravity, [OutputLimits::symmetric(10.0)?; 3], attitude)?;
    /// assert_eq!(controller.gravity(), &gravity);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn gravity(&self) -> &Vector3<T> {
        &self.gravity
    }

    /// Returns the attitude controller.
    ///
    /// # Returns
    ///
    /// The [`AttitudeController`] that computes the torque.
    ///
    /// # Examples
    ///
    /// ```
    /// # use nalgebra::{Matrix3, Vector3};
    /// # use regulate::geometric::{AttitudeController, AttitudeGains, PoseController, PositionGains};
    /// # use regulate::{ControlError, OutputLimits};
    /// let attitude = AttitudeController::new(AttitudeGains { attitude: 1.0, rate: 0.5 }, Matrix3::<f64>::identity(), [OutputLimits::symmetric(1.0)?; 3])?;
    /// # let gains = PositionGains { position: 2.0, velocity: 4.0 };
    /// let controller = PoseController::new(gains, 1.0, Vector3::zeros(), [OutputLimits::symmetric(10.0)?; 3], attitude)?;
    /// assert_eq!(controller.attitude(), &attitude);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn attitude(&self) -> &AttitudeController<T> {
        &self.attitude
    }
}

impl<T: Real + RealField> Controller for PoseController<T> {
    type Scalar = T;
    type Setpoint = PoseReference<T>;
    type Measurement = PoseState<T>;
    type Output = Wrench<T>;

    /// Computes the saturated body wrench $(f, M)$. `time_step` is only checked, since the law
    /// is static.
    fn update(
        &mut self,
        setpoint: &PoseReference<T>,
        measurement: &PoseState<T>,
        time_step: T,
    ) -> Result<Wrench<T>, ControlError> {
        check_time_step(time_step)?;
        let translation_reference = TranslationReference {
            position: setpoint.position,
            velocity: setpoint.velocity,
            acceleration: setpoint.acceleration,
        };
        let translation_state = TranslationState {
            position: measurement.position,
            velocity: measurement.velocity,
        };
        let world_force = translational_force(
            &self.gains,
            self.mass,
            &self.gravity,
            &translation_reference,
            &translation_state,
        )?;
        let torque = self.attitude.torque(&setpoint.attitude, &measurement.attitude)?;
        let body_force = measurement.attitude.attitude.inverse_transform_vector(&world_force);
        check_finite(&body_force)?;
        Ok(Wrench {
            force: saturate(&body_force, &self.force_limits),
            torque: saturate(&torque, self.attitude.limits()),
        })
    }

    /// Does nothing: the law is static.
    fn reset(&mut self) {}
}

#[cfg(test)]
mod tests {
    use super::*;

    fn inertia() -> Matrix3<f64> {
        Matrix3::new(0.02, 0.001, 0.0, 0.001, 0.03, 0.0, 0.0, 0.0, 0.04)
    }

    fn controller(limit: f64) -> AttitudeController<f64> {
        let gains = AttitudeGains {
            attitude: 0.5,
            rate: 0.25,
        };
        AttitudeController::new(gains, inertia(), [OutputLimits::symmetric(limit).unwrap(); 3]).unwrap()
    }

    /// Advances $J \dot\Omega + \Omega \times J \Omega = M$ and $\dot R = R \hat\Omega$ by one step.
    fn rotate(state: &mut AttitudeState<f64>, torque: &Vector3<f64>, inertia: &Matrix3<f64>, time_step: f64) {
        let rate = state.angular_velocity;
        let acceleration = inertia.try_inverse().unwrap() * (torque - rate.cross(&(inertia * rate)));
        state.angular_velocity += acceleration * time_step;
        state.attitude *= UnitQuaternion::from_scaled_axis(state.angular_velocity * time_step);
    }

    #[test]
    fn attitude_error_is_sine_of_the_angle_and_first_order_log() {
        let axis = Vector3::new(1.0, -2.0, 0.5).normalize();
        let reference = UnitQuaternion::from_scaled_axis(Vector3::new(0.3, 0.1, -0.2));
        for angle in [0.0, 1e-4, 0.7, 2.0] {
            let attitude = reference * UnitQuaternion::from_scaled_axis(axis * angle);
            let error = attitude_error(&reference, &attitude);
            assert!((error - axis * f64::sin(angle)).norm() < 1e-14, "angle {angle}");
        }
        // Vanishes at a half turn: the unstable equilibrium.
        let flipped = reference * UnitQuaternion::from_scaled_axis(axis * core::f64::consts::PI);
        assert!(attitude_error(&reference, &flipped).norm() < 1e-15);
    }

    #[test]
    fn large_slew_converges_to_a_constant_reference() {
        let mut attitude = controller(10.0);
        let reference = AttitudeReference::constant(UnitQuaternion::from_scaled_axis(Vector3::new(0.0, 0.0, 1.0)));
        let mut state = AttitudeState {
            attitude: UnitQuaternion::from_scaled_axis(Vector3::new(2.0, 1.5, 0.0)),
            angular_velocity: Vector3::new(0.5, -0.3, 0.2),
        };
        for _ in 0..20_000 {
            let torque = attitude.update(&reference, &state, 1e-3).unwrap();
            rotate(&mut state, &torque, &inertia(), 1e-3);
        }
        assert!(state.attitude.angle_to(&reference.attitude) < 1e-6);
        assert!(state.angular_velocity.norm() < 1e-6);
    }

    #[test]
    fn tracks_a_spinning_reference_with_feedforward() {
        let mut attitude = controller(10.0);
        let spin = Vector3::new(0.3, -0.2, 1.0);
        let time_step = 1e-3;
        let mut reference = AttitudeReference {
            attitude: UnitQuaternion::identity(),
            angular_velocity: spin,
            angular_acceleration: Vector3::zeros(),
        };
        let mut state = AttitudeState {
            attitude: UnitQuaternion::from_scaled_axis(Vector3::new(0.0, 1.0, 0.0)),
            angular_velocity: Vector3::zeros(),
        };
        for _ in 0..20_000 {
            let torque = attitude.update(&reference, &state, time_step).unwrap();
            rotate(&mut state, &torque, &inertia(), time_step);
            reference.attitude *= UnitQuaternion::from_scaled_axis(spin * time_step);
        }
        assert!(state.attitude.angle_to(&reference.attitude) < 1e-9);
        let body_spin = state.attitude.inverse() * reference.attitude * spin;
        assert!((state.angular_velocity - body_spin).norm() < 1e-9);
    }

    #[test]
    fn torque_saturates_per_axis_and_errors_are_checked() {
        let mut attitude = controller(0.01);
        let reference = AttitudeReference::constant(UnitQuaternion::identity());
        let state = AttitudeState {
            attitude: UnitQuaternion::from_scaled_axis(Vector3::new(1.0, -1.0, 0.5)),
            angular_velocity: Vector3::zeros(),
        };
        let torque = attitude.update(&reference, &state, 0.01).unwrap();
        assert_eq!(torque.abs().max(), 0.01);
        assert_eq!(
            attitude.update(&reference, &state, 0.0),
            Err(ControlError::InvalidParameter)
        );
        assert_eq!(
            attitude.update(&reference, &state, f64::NAN),
            Err(ControlError::NonFinite)
        );
        let spinning = AttitudeState {
            angular_velocity: Vector3::new(f64::INFINITY, 0.0, 0.0),
            ..state
        };
        assert_eq!(
            attitude.update(&reference, &spinning, 0.01),
            Err(ControlError::NonFinite)
        );
        let bad_reference = AttitudeReference {
            angular_acceleration: Vector3::new(0.0, f64::NAN, 0.0),
            ..reference
        };
        assert_eq!(
            attitude.update(&bad_reference, &state, 0.01),
            Err(ControlError::NonFinite)
        );
        let nan_attitude = AttitudeState {
            attitude: UnitQuaternion::new_unchecked(nalgebra::Quaternion::new(f64::NAN, 0.0, 0.0, 0.0)),
            ..state
        };
        assert_eq!(
            attitude.update(&reference, &nan_attitude, 0.01),
            Err(ControlError::NonFinite)
        );
        attitude.reset();
    }

    #[test]
    fn constructors_validate() {
        let limits = [OutputLimits::symmetric(1.0).unwrap(); 3];
        let gains = AttitudeGains {
            attitude: 1.0,
            rate: 1.0,
        };
        let asymmetric = Matrix3::new(1.0, 0.5, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0);
        assert_eq!(
            AttitudeController::new(gains, asymmetric, limits),
            Err(ControlError::InvalidParameter)
        );
        assert_eq!(
            AttitudeController::new(
                AttitudeGains {
                    attitude: 0.0,
                    rate: 1.0
                },
                inertia(),
                limits
            ),
            Err(ControlError::InvalidParameter)
        );
        assert_eq!(
            AttitudeController::new(
                AttitudeGains {
                    attitude: 1.0,
                    rate: f64::NAN
                },
                inertia(),
                limits
            ),
            Err(ControlError::NonFinite)
        );
        let attitude = controller(1.0);
        let position = PositionGains {
            position: 1.0,
            velocity: 1.0,
        };
        assert_eq!(
            PoseController::new(position, 1.0, Vector3::new(0.0, f64::NAN, 0.0), limits, attitude),
            Err(ControlError::NonFinite)
        );
        assert_eq!(
            PoseController::new(
                PositionGains {
                    position: -1.0,
                    velocity: 1.0
                },
                1.0,
                Vector3::zeros(),
                limits,
                attitude
            ),
            Err(ControlError::InvalidParameter)
        );
    }

    fn pose_controller() -> PoseController<f64> {
        let gains = PositionGains {
            position: 2.0,
            velocity: 4.0,
        };
        let limits = [OutputLimits::symmetric(100.0).unwrap(); 3];
        PoseController::new(gains, 2.0, Vector3::new(0.0, 0.0, -9.81), limits, controller(10.0)).unwrap()
    }

    #[test]
    fn force_is_rotated_into_the_body_frame() {
        let mut pose = pose_controller();
        // Yawed a quarter turn: a world +x correction is a body -y force.
        let yawed = UnitQuaternion::from_scaled_axis(Vector3::new(0.0, 0.0, core::f64::consts::FRAC_PI_2));
        let reference = PoseReference::constant(Vector3::new(1.0, 0.0, 0.0), yawed);
        let state = PoseState {
            position: Vector3::zeros(),
            velocity: Vector3::zeros(),
            attitude: AttitudeState {
                attitude: yawed,
                angular_velocity: Vector3::zeros(),
            },
        };
        let wrench = pose.update(&reference, &state, 0.01).unwrap();
        assert!((wrench.force - Vector3::new(0.0, -2.0, 19.62)).norm() < 1e-12);
        assert!(wrench.torque.norm() < 1e-15);
        pose.reset();
    }

    #[test]
    fn pose_converges_from_a_tumbling_offset_start() {
        let mut pose = pose_controller();
        let gravity = Vector3::new(0.0, 0.0, -9.81);
        let reference = PoseReference::constant(
            Vector3::new(1.0, -2.0, 3.0),
            UnitQuaternion::from_scaled_axis(Vector3::new(0.0, 0.5, 0.0)),
        );
        let mut state = PoseState {
            position: Vector3::zeros(),
            velocity: Vector3::new(0.5, 0.0, -1.0),
            attitude: AttitudeState {
                attitude: UnitQuaternion::from_scaled_axis(Vector3::new(2.5, 0.0, 0.0)),
                angular_velocity: Vector3::new(1.0, 1.0, 0.0),
            },
        };
        let time_step = 1e-3;
        for _ in 0..30_000 {
            let wrench = pose.update(&reference, &state, time_step).unwrap();
            let acceleration = state.attitude.attitude * wrench.force / 2.0 + gravity;
            state.velocity += acceleration * time_step;
            state.position += state.velocity * time_step;
            rotate(&mut state.attitude, &wrench.torque, &inertia(), time_step);
        }
        assert!((state.position - reference.position).norm() < 1e-6);
        assert!(state.attitude.attitude.angle_to(&reference.attitude.attitude) < 1e-6);
    }

    #[test]
    fn pose_rejects_bad_inputs_and_saturates_force() {
        let gains = PositionGains {
            position: 2.0,
            velocity: 4.0,
        };
        let limits = [OutputLimits::symmetric(5.0).unwrap(); 3];
        let mut pose =
            PoseController::new(gains, 2.0, Vector3::new(0.0, 0.0, -9.81), limits, controller(10.0)).unwrap();
        let reference = PoseReference::constant(Vector3::new(100.0, 0.0, 0.0), UnitQuaternion::identity());
        let state = PoseState {
            position: Vector3::zeros(),
            velocity: Vector3::zeros(),
            attitude: AttitudeState {
                attitude: UnitQuaternion::identity(),
                angular_velocity: Vector3::zeros(),
            },
        };
        let wrench = pose.update(&reference, &state, 0.01).unwrap();
        assert_eq!(wrench.force, Vector3::new(5.0, 0.0, 5.0));
        let lost = PoseState {
            velocity: Vector3::new(f64::NAN, 0.0, 0.0),
            ..state
        };
        assert_eq!(pose.update(&reference, &lost, 0.01), Err(ControlError::NonFinite));
        assert_eq!(
            pose.update(&reference, &state, -1.0),
            Err(ControlError::InvalidParameter)
        );
        assert_eq!(
            (
                pose.mass(),
                pose.gravity().z,
                pose.gains().velocity,
                pose.attitude().gains().rate
            ),
            (2.0, -9.81, 4.0, 0.25)
        );
    }

    fn translation_controller(limit: f64) -> TranslationController<f64> {
        // m = 2 kg, ω_n = 2 rad/s, ζ = 0.7: k_x = m ω_n², k_v = 2 ζ m ω_n.
        let gains = PositionGains {
            position: 8.0,
            velocity: 5.6,
        };
        let limits = [OutputLimits::symmetric(limit).unwrap(); 3];
        TranslationController::new(gains, 2.0, Vector3::new(0.0, 0.0, -9.81), limits).unwrap()
    }

    #[test]
    fn translation_error_follows_the_designed_second_order_response() {
        let mut translation = translation_controller(1e3);
        let (mass, natural_frequency, damping) = (2.0, 2.0, 0.7);
        let gravity = Vector3::new(0.0, 0.0, -9.81);
        let target = Vector3::new(3.0, -1.0, 10.0);
        let initial_error = Vector3::new(1.0, -0.5, 2.0);
        let reference = TranslationReference::constant(target);
        let mut state = TranslationState {
            position: target + initial_error,
            velocity: Vector3::zeros(),
        };
        let time_step = 1e-4;
        for _ in 0..10_000 {
            let force = translation.update(&reference, &state, time_step).unwrap();
            state.velocity += (force / mass + gravity) * time_step;
            state.position += state.velocity * time_step;
        }
        // e(t) = e₀ e^{-ζω_n t} (cos ω_d t + ζ/√(1-ζ²) sin ω_d t) at t = 1 s.
        let damped = natural_frequency * f64::sqrt(1.0 - damping * damping);
        let decay = f64::exp(-damping * natural_frequency)
            * (f64::cos(damped) + damping / f64::sqrt(1.0 - damping * damping) * f64::sin(damped));
        let error = state.position - target;
        assert!(
            (error - initial_error * decay).norm() < 1e-3 * initial_error.norm(),
            "{error} vs {}",
            initial_error * decay
        );
    }

    #[test]
    fn translation_saturates_per_world_axis_and_validates() {
        let mut translation = translation_controller(5.0);
        let reference = TranslationReference::constant(Vector3::new(100.0, 0.0, 0.0));
        let state = TranslationState {
            position: Vector3::zeros(),
            velocity: Vector3::zeros(),
        };
        assert_eq!(
            translation.update(&reference, &state, 0.01).unwrap(),
            Vector3::new(5.0, 0.0, 5.0)
        );
        let lost = TranslationState {
            velocity: Vector3::new(f64::NAN, 0.0, 0.0),
            ..state
        };
        assert_eq!(
            translation.update(&reference, &lost, 0.01),
            Err(ControlError::NonFinite)
        );
        let bad_reference = TranslationReference {
            acceleration: Vector3::new(0.0, f64::INFINITY, 0.0),
            ..reference
        };
        assert_eq!(
            translation.update(&bad_reference, &state, 0.01),
            Err(ControlError::NonFinite)
        );
        assert_eq!(
            translation.update(&reference, &state, 0.0),
            Err(ControlError::InvalidParameter)
        );
        let gains = *translation.gains();
        let limits = *translation.limits();
        assert_eq!(
            TranslationController::new(gains, 0.0, Vector3::zeros(), limits),
            Err(ControlError::InvalidParameter)
        );
        assert_eq!(
            TranslationController::new(gains, 1.0, Vector3::new(f64::NAN, 0.0, 0.0), limits),
            Err(ControlError::NonFinite)
        );
        assert_eq!(
            (
                translation.mass(),
                translation.gravity().z,
                gains.velocity,
                limits[0].upper()
            ),
            (2.0, -9.81, 5.6, 5.0)
        );
        translation.reset();
    }

    #[test]
    fn pose_force_is_the_rotated_translational_force() {
        let mut translation = translation_controller(1e3);
        let attitude = controller(10.0);
        let mut pose = PoseController::new(
            *translation.gains(),
            translation.mass(),
            *translation.gravity(),
            *translation.limits(),
            attitude,
        )
        .unwrap();
        let tilted = UnitQuaternion::from_scaled_axis(Vector3::new(0.4, -0.7, 1.2));
        let reference = PoseReference {
            position: Vector3::new(1.0, 2.0, 3.0),
            velocity: Vector3::new(0.5, 0.0, -0.2),
            acceleration: Vector3::new(0.1, -0.3, 0.0),
            attitude: AttitudeReference::constant(UnitQuaternion::identity()),
        };
        let state = PoseState {
            position: Vector3::new(-1.0, 0.5, 2.0),
            velocity: Vector3::new(0.0, 0.3, 0.1),
            attitude: AttitudeState {
                attitude: tilted,
                angular_velocity: Vector3::zeros(),
            },
        };
        let world_force = translation
            .update(
                &TranslationReference {
                    position: reference.position,
                    velocity: reference.velocity,
                    acceleration: reference.acceleration,
                },
                &TranslationState {
                    position: state.position,
                    velocity: state.velocity,
                },
                0.01,
            )
            .unwrap();
        let wrench = pose.update(&reference, &state, 0.01).unwrap();
        assert!((wrench.force - tilted.inverse_transform_vector(&world_force)).norm() < 1e-12);
    }

    #[test]
    fn works_with_f32() {
        let gains = AttitudeGains {
            attitude: 1.0_f32,
            rate: 0.5,
        };
        let mut attitude =
            AttitudeController::new(gains, Matrix3::identity(), [OutputLimits::symmetric(1.0).unwrap(); 3]).unwrap();
        let reference = AttitudeReference::constant(UnitQuaternion::identity());
        let state = AttitudeState {
            attitude: UnitQuaternion::from_scaled_axis(Vector3::new(0.0, 0.2, 0.0)),
            angular_velocity: Vector3::zeros(),
        };
        let torque = attitude.update(&reference, &state, 0.01).unwrap();
        assert!((torque.y + 0.2_f32.sin()).abs() < 1e-6);
    }
}
