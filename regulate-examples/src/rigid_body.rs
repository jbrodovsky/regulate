//! A rigid body in free flight: the plant of the attitude, pose, pointing and quadrotor examples.
//!
//! # Examples
//!
//! ```
//! use nalgebra::{Matrix3, UnitQuaternion, Vector3};
//! use regulate_examples::rigid_body::RigidBody;
//!
//! // A 2 kg body pushed with 2 N for a second moves half a metre.
//! let mut body = RigidBody::at_rest(2.0, Matrix3::identity(), UnitQuaternion::identity())?;
//! for _ in 0..1_000 {
//!     body.step(&Vector3::new(2.0, 0.0, 0.0), &Vector3::zeros(), 1e-3);
//! }
//! assert!((body.state.position.x - 0.5).abs() < 1e-9);
//! # Ok::<(), regulate::ControlError>(())
//! ```

use nalgebra::{Matrix3, UnitQuaternion, Vector3};
use regulate::ControlError;
use regulate::geometric::{AttitudeState, PoseState};

/// A rigid body with a mass and an inertia, and where it is.
///
/// ```math
/// m \ddot{x} = F, \qquad
/// J \dot{\Omega} + \Omega \times J \Omega = M, \qquad
/// \dot{R} = R \hat{\Omega}
/// ```
///
/// $R$ maps body-frame vectors to the world frame, as in [`regulate::geometric`].
///
/// # Examples
///
/// ```
/// use nalgebra::{Matrix3, UnitQuaternion, Vector3};
/// use regulate_examples::rigid_body::RigidBody;
///
/// let mut body = RigidBody::at_rest(1.0, Matrix3::identity(), UnitQuaternion::identity())?;
/// body.step(&Vector3::zeros(), &Vector3::new(0.0, 0.0, 1.0), 0.1);
/// assert!((body.state.attitude.angular_velocity.z - 0.1).abs() < 1e-12);
/// # Ok::<(), regulate::ControlError>(())
/// ```
#[derive(Debug, Clone, Copy)]
pub struct RigidBody {
    /// The position $x$, velocity $\dot{x}$, attitude $R$ and body rate $\Omega$.
    pub state: PoseState<f64>,
    /// The mass $m$, in kg.
    mass: f64,
    /// The inertia $J$ in the body frame, in kg·m².
    inertia: Matrix3<f64>,
    /// The inverse inertia $J^{-1}$.
    inverse_inertia: Matrix3<f64>,
}

impl RigidBody {
    /// Creates a body at rest at the origin.
    ///
    /// # Arguments
    ///
    /// * `mass` - The mass $m$, in kg.
    /// * `inertia` - The inertia $J$ in the body frame, in kg·m².
    /// * `attitude` - The initial attitude $R$.
    ///
    /// # Returns
    ///
    /// The body, with zero position, velocity and body rate.
    ///
    /// # Errors
    ///
    /// [`ControlError::InvalidParameter`] if the mass is not positive or the inertia is singular.
    ///
    /// # Examples
    ///
    /// ```
    /// use nalgebra::{Matrix3, UnitQuaternion};
    /// use regulate::ControlError;
    /// use regulate_examples::rigid_body::RigidBody;
    ///
    /// let flat = Matrix3::zeros();
    /// assert!(matches!(
    ///     RigidBody::at_rest(1.0, flat, UnitQuaternion::identity()),
    ///     Err(ControlError::InvalidParameter)
    /// ));
    /// ```
    pub fn at_rest(mass: f64, inertia: Matrix3<f64>, attitude: UnitQuaternion<f64>) -> Result<Self, ControlError> {
        if mass.is_nan() || mass <= 0.0 {
            return Err(ControlError::InvalidParameter);
        }
        Ok(Self {
            state: PoseState {
                position: Vector3::zeros(),
                velocity: Vector3::zeros(),
                attitude: AttitudeState {
                    attitude,
                    angular_velocity: Vector3::zeros(),
                },
            },
            mass,
            inertia,
            inverse_inertia: inertia.try_inverse().ok_or(ControlError::InvalidParameter)?,
        })
    }

    /// Advances the body by one period with the force $F$ and torque $M$ held.
    ///
    /// The translation is exact for the held acceleration $a = F / m$:
    /// $x \leftarrow x + \dot{x} \Delta t + a \Delta t^2 / 2$, then
    /// $\dot{x} \leftarrow \dot{x} + a \Delta t$. Semi-implicit Euler here would leave the velocity
    /// half a step behind, an offset that velocity feedback turns into a position error on a curved
    /// path. The rotation is semi-implicit Euler: the body rate first, then the attitude from the
    /// new rate.
    ///
    /// # Arguments
    ///
    /// * `force` - The total force $F$ in the world frame, gravity included, in N.
    /// * `torque` - The torque $M$ in the body frame, in N·m.
    /// * `time_step` - The period $\Delta t$, in seconds.
    ///
    /// # Examples
    ///
    /// ```
    /// use nalgebra::{Matrix3, UnitQuaternion, Vector3};
    /// use regulate_examples::rigid_body::RigidBody;
    ///
    /// let mut body = RigidBody::at_rest(1.0, Matrix3::identity(), UnitQuaternion::identity())?;
    /// body.step(&Vector3::new(0.0, 0.0, -9.81), &Vector3::zeros(), 1.0);
    /// assert!((body.state.position.z + 4.905).abs() < 1e-12);
    /// # Ok::<(), regulate::ControlError>(())
    /// ```
    pub fn step(&mut self, force: &Vector3<f64>, torque: &Vector3<f64>, time_step: f64) {
        let state = &mut self.state;
        let acceleration = force / self.mass;
        state.position += state.velocity * time_step + acceleration * (0.5 * time_step * time_step);
        state.velocity += acceleration * time_step;
        let rate = state.attitude.angular_velocity;
        let angular_acceleration = self.inverse_inertia * (torque - rate.cross(&(self.inertia * rate)));
        state.attitude.angular_velocity += angular_acceleration * time_step;
        state.attitude.attitude *= UnitQuaternion::from_scaled_axis(state.attitude.angular_velocity * time_step);
    }
}
