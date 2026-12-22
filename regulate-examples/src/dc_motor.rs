//! A small DC motor and the PI speed loop designed for it.
//!
//! The desktop examples use it in `f64` and the firmware in `f32`, so both run the same design.
//! With angular velocity $\omega$, current $i$ and applied voltage $V$:
//!
//! ```math
//! J \dot{\omega} = K_t i - b \omega, \qquad L \dot{i} = V - R i - K_t \omega
//! ```
//!
//! # Examples
//!
//! ```
//! use regulate_examples::dc_motor::HOBBY_MOTOR;
//! # use regulate::ControlError;
//!
//! // Neglecting the inductance, a 95 ms lag from voltage to speed.
//! assert!((HOBBY_MOTOR.mechanical_time_constant() - 0.095).abs() < 1e-3);
//! let gains = HOBBY_MOTOR.pi_gains(0.02)?;
//! assert!((gains.proportional() - 0.1).abs() < 1e-3);
//! # Ok::<(), ControlError>(())
//! ```

use regulate::pid::Gains;
use regulate::plants::DcMotor;
use regulate::{ControlError, Real};

/// The supply voltage of the hobby motor's drive, in volts: it can apply $\pm 12$ V and no more.
pub const SUPPLY_VOLTAGE: f64 = 12.0;

/// The physical parameters of a brushed DC motor, in SI units.
///
/// # Examples
///
/// ```
/// use regulate_examples::dc_motor::{HOBBY_MOTOR, MotorParameters};
///
/// let heavier = MotorParameters { inertia: 4e-5, ..HOBBY_MOTOR };
/// assert!(heavier.mechanical_time_constant() > HOBBY_MOTOR.mechanical_time_constant());
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MotorParameters<T: Real> {
    /// Rotor inertia $J$, in kg·m².
    pub inertia: T,
    /// Viscous friction $b$, in N·m·s.
    pub friction: T,
    /// Torque and back-EMF constant $K_t$, in N·m/A.
    pub motor_constant: T,
    /// Armature resistance $R$, in ohms.
    pub resistance: T,
    /// Armature inductance $L$, in henries.
    pub inductance: T,
}

/// A small hobby motor, in `f64` for the desktop examples.
pub const HOBBY_MOTOR: MotorParameters<f64> = MotorParameters {
    inertia: 2e-5,
    friction: 1e-5,
    motor_constant: 0.02,
    resistance: 2.0,
    inductance: 1e-3,
};

/// The same motor in `f32`, for the firmware.
pub const HOBBY_MOTOR_F32: MotorParameters<f32> = MotorParameters {
    inertia: 2e-5,
    friction: 1e-5,
    motor_constant: 0.02,
    resistance: 2.0,
    inductance: 1e-3,
};

impl<T: Real> MotorParameters<T> {
    /// Builds the motor's plant model.
    ///
    /// # Returns
    ///
    /// The plant, with state $x = [\omega, i]$, input $V$ and output $\omega$.
    ///
    /// # Errors
    ///
    /// The errors of [`DcMotor::new`]: a parameter that is not finite, or not positive where it
    /// has to be.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate_examples::dc_motor::HOBBY_MOTOR;
    /// # use regulate::ControlError;
    ///
    /// // 12 V spins the unloaded motor to about 570 rad/s.
    /// assert!((12.0 * HOBBY_MOTOR.plant()?.dc_gain() - 571.4).abs() < 0.1);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn plant(&self) -> Result<DcMotor<T>, ControlError> {
        DcMotor::new(
            self.inertia,
            self.friction,
            self.motor_constant,
            self.resistance,
            self.inductance,
        )
    }

    /// Returns the mechanical time constant, neglecting the inductance.
    ///
    /// ```math
    /// \tau_m = \frac{J R}{R b + K_t^2}
    /// ```
    ///
    /// # Returns
    ///
    /// $\tau_m$, in seconds.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate_examples::dc_motor::HOBBY_MOTOR;
    ///
    /// assert!((HOBBY_MOTOR.mechanical_time_constant() - 4e-5 / 4.2e-4).abs() < 1e-12);
    /// ```
    pub fn mechanical_time_constant(&self) -> T {
        self.inertia * self.resistance / (self.resistance * self.friction + self.motor_constant * self.motor_constant)
    }

    // --8<-- [start:pi_gains]
    /// Designs PI gains that cancel the motor's mechanical pole.
    ///
    /// Neglecting the armature inductance (its time constant $L / R$ is 0.5 ms), the motor is a
    /// first-order lag from voltage to speed with DC gain $K$ and time constant $\tau_m$. Placing
    /// the PI zero on its pole leaves a first-order closed loop with time constant $\tau_{cl}$:
    ///
    /// ```math
    /// k_p = \frac{\tau_m}{K \tau_{cl}}, \qquad k_i = \frac{k_p}{\tau_m}
    /// ```
    ///
    /// # Arguments
    ///
    /// * `closed_loop_time_constant` - The time constant $\tau_{cl}$ to design for, in seconds.
    ///
    /// # Returns
    ///
    /// The gains $k_p$, in V/(rad/s), and $k_i$, in V/rad.
    ///
    /// # Errors
    ///
    /// The errors of [`MotorParameters::plant`] and [`Gains::parallel`].
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate_examples::dc_motor::HOBBY_MOTOR;
    /// # use regulate::ControlError;
    ///
    /// let gains = HOBBY_MOTOR.pi_gains(0.02)?;
    /// assert!((gains.integral() - 1.05).abs() < 1e-3);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn pi_gains(&self, closed_loop_time_constant: T) -> Result<Gains<T>, ControlError> {
        let mechanical_time_constant = self.mechanical_time_constant();
        let proportional_gain = mechanical_time_constant / (self.plant()?.dc_gain() * closed_loop_time_constant);
        let integral_gain = proportional_gain / mechanical_time_constant;
        Gains::parallel(proportional_gain, integral_gain, T::ZERO)
    }
    // --8<-- [end:pi_gains]
}

#[cfg(test)]
mod tests {
    use super::{HOBBY_MOTOR, HOBBY_MOTOR_F32};

    #[test]
    fn both_precisions_are_the_same_motor() {
        assert_eq!(format!("{HOBBY_MOTOR:?}"), format!("{HOBBY_MOTOR_F32:?}"));
    }
}
