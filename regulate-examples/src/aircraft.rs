//! An aircraft's pitch axis, with a bending fuselage: the plants of the aircraft examples.
//!
//! # Examples
//!
//! ```
//! use regulate_examples::aircraft::Aerodynamics;
//!
//! // The elevator is four times as effective at twice the airspeed.
//! let airframe = Aerodynamics::AIRFRAME;
//! let slow = airframe.elevator_effectiveness(60.0);
//! assert!((airframe.elevator_effectiveness(120.0) / slow - 4.0).abs() < 1e-12);
//! ```

use regulate::plants::Plant;

/// The airspeed at which the coefficients are given, in m/s.
const REFERENCE_AIRSPEED: f64 = 60.0;

/// The short-period dynamics of an aircraft, about level trim.
///
/// With the angle of attack $\alpha$, the pitch rate $q$, the elevator $\delta$ (positive nose up)
/// and the airspeed relative to the reference, $v = V / 60$ m/s:
///
/// ```math
/// \dot{\alpha} = q - v Z_\alpha \alpha, \qquad
/// \dot{q} = -v^2 M_\alpha \alpha - v M_q q + v^2 M_\delta \delta
/// ```
///
/// # Examples
///
/// ```
/// use regulate_examples::aircraft::Aerodynamics;
///
/// // Weathercock stability: a positive angle of attack pitches the nose back down.
/// let [_, pitch_acceleration] = Aerodynamics::AIRFRAME.short_period(60.0, [0.1, 0.0], 0.0);
/// assert!(pitch_acceleration < 0.0);
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Aerodynamics {
    /// The lift curve $Z_\alpha$, in 1/s.
    pub lift: f64,
    /// The static stability $M_\alpha$, in 1/s².
    pub stability: f64,
    /// The pitch damping $M_q$, in 1/s.
    pub damping: f64,
    /// The elevator's effectiveness $M_\delta$, in 1/s² per radian.
    pub elevator: f64,
}

impl Aerodynamics {
    /// The aircraft of the examples.
    pub const AIRFRAME: Self = Self {
        lift: 1.2,
        stability: 6.0,
        damping: 1.5,
        elevator: 12.0,
    };

    /// Returns the elevator's effectiveness at an airspeed, $v^2 M_\delta$.
    ///
    /// # Arguments
    ///
    /// * `airspeed` - The airspeed $V$, in m/s.
    ///
    /// # Returns
    ///
    /// The pitch acceleration per radian of elevator, in 1/s².
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate_examples::aircraft::Aerodynamics;
    ///
    /// assert_eq!(Aerodynamics::AIRFRAME.elevator_effectiveness(60.0), 12.0);
    /// ```
    #[must_use]
    pub fn elevator_effectiveness(&self, airspeed: f64) -> f64 {
        let ratio = airspeed / REFERENCE_AIRSPEED;
        ratio * ratio * self.elevator
    }

    /// Returns the rates of the short-period states.
    ///
    /// # Arguments
    ///
    /// * `airspeed` - The airspeed $V$, in m/s.
    /// * `state` - The angle of attack and pitch rate $[\alpha, q]$, in rad and rad/s.
    /// * `control_acceleration` - The pitch acceleration from the control surfaces, in rad/s².
    ///
    /// # Returns
    ///
    /// $[\dot{\alpha}, \dot{q}]$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate_examples::aircraft::Aerodynamics;
    ///
    /// let [_, pitch_acceleration] = Aerodynamics::AIRFRAME.short_period(60.0, [0.0, 0.0], 2.0);
    /// assert_eq!(pitch_acceleration, 2.0);
    /// ```
    #[must_use]
    pub fn short_period(&self, airspeed: f64, state: [f64; 2], control_acceleration: f64) -> [f64; 2] {
        let ratio = airspeed / REFERENCE_AIRSPEED;
        let [angle_of_attack, pitch_rate] = state;
        [
            pitch_rate - ratio * self.lift * angle_of_attack,
            control_acceleration - ratio * ratio * self.stability * angle_of_attack - ratio * self.damping * pitch_rate,
        ]
    }
}

/// The pitch axis of an accelerating aircraft whose fuselage bends.
///
/// The state is $x = [\alpha, q, \delta, \eta, \dot{\eta}, V]$. An elevator with a 40 ms lag drives
/// the [short period](Aerodynamics) and a lightly damped bending mode at $\omega_b$. The rate gyro
/// sits where the fuselage's slope has the opposite sign, so it measures $y = q - \dot{\eta}$:
///
/// ```math
/// \ddot{\eta} + 2 \zeta_b \omega_b \dot{\eta} + \omega_b^2 \eta = \omega_b^2 k_b v^2 \delta
/// ```
///
/// # Examples
///
/// ```
/// use regulate::plants::Plant;
/// use regulate_examples::aircraft::FlexiblePitchAxis;
///
/// let axis = FlexiblePitchAxis { acceleration: 3.0 };
/// // The gyro sees the bending as well as the pitch rate.
/// assert!((axis.output(&[0.0, 0.10, 0.0, 0.0, 0.02, 60.0]) - 0.08).abs() < 1e-12);
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FlexiblePitchAxis {
    /// The aircraft's constant acceleration $\dot{V}$, in m/s².
    pub acceleration: f64,
}

impl FlexiblePitchAxis {
    /// The bending mode's frequency $\omega_b$, in rad/s.
    pub const BENDING_FREQUENCY: f64 = 35.0;
    /// The bending mode's damping ratio $\zeta_b$.
    const BENDING_DAMPING: f64 = 0.01;
    /// The bending per radian of elevator $k_b$ at the reference airspeed.
    const BENDING_GAIN: f64 = 0.012;
    /// The elevator's time constant, in seconds.
    const ELEVATOR_LAG: f64 = 0.04;
}

impl Plant<f64> for FlexiblePitchAxis {
    type State = [f64; 6];
    type Input = f64;
    type Output = f64;

    fn derivative(&self, state: &[f64; 6], command: &f64) -> [f64; 6] {
        let [angle_of_attack, pitch_rate, elevator, bending, bending_rate, airspeed] = *state;
        let airframe = Aerodynamics::AIRFRAME;
        let control = airframe.elevator_effectiveness(airspeed) * elevator;
        let [angle_rate, pitch_acceleration] = airframe.short_period(airspeed, [angle_of_attack, pitch_rate], control);
        let ratio = airspeed / REFERENCE_AIRSPEED;
        let forced_bending = Self::BENDING_GAIN * ratio * ratio * elevator;
        [
            angle_rate,
            pitch_acceleration,
            (command - elevator) / Self::ELEVATOR_LAG,
            bending_rate,
            Self::BENDING_FREQUENCY * Self::BENDING_FREQUENCY * (forced_bending - bending)
                - 2.0 * Self::BENDING_DAMPING * Self::BENDING_FREQUENCY * bending_rate,
            self.acceleration,
        ]
    }

    fn output(&self, state: &[f64; 6]) -> f64 {
        let [_, pitch_rate, _, _, bending_rate, _] = *state;
        pitch_rate - bending_rate
    }
}
