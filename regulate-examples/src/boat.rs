//! A small boat, pushed by two propellers side by side or by one with a rudder.
//!
//! It turns its nose to where it goes, and the water slows it down. A rover that steers by the
//! difference between its sides moves alike.
//!
//! # Examples
//!
//! ```
//! use regulate_examples::boat::Hull;
//!
//! // Twice the speed takes more than twice the thrust.
//! let hull = Hull::DINGHY;
//! assert!(hull.drag(2.0) > 2.0 * hull.drag(1.0));
//! ```

use regulate::plants::Plant;

/// How a boat moves in calm water, whatever pushes it.
///
/// With the turn rate $\omega$, the speed ahead $v$, and the torque $\tau$ and thrust $F$ that the
/// actuators give:
///
/// ```math
/// I \dot{\omega} = \tau - n \omega, \qquad
/// m \dot{v} = F - D(v), \qquad
/// D(v) = d_1 v + d_2 \lvert v \rvert v
/// ```
///
/// Angles grow to the right, as headings do. Drift to the side is left out.
///
/// # Examples
///
/// ```
/// use regulate_examples::boat::Hull;
///
/// let heavier = Hull { mass: 120.0, ..Hull::DINGHY };
/// assert_eq!(heavier.drag(1.0), Hull::DINGHY.drag(1.0));
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Hull {
    /// The mass $m$, in kg.
    pub mass: f64,
    /// The moment of inertia $I$ about the vertical axis, in kg·m².
    pub inertia: f64,
    /// The damping $n$ of a turn, in N·m·s.
    pub turn_damping: f64,
    /// The linear drag $d_1$, in N·s/m.
    pub linear_drag: f64,
    /// The quadratic drag $d_2$, in N·s²/m².
    pub quadratic_drag: f64,
}

impl Hull {
    /// The hull of the examples.
    pub const DINGHY: Self = Self {
        mass: 80.0,
        inertia: 60.0,
        turn_damping: 60.0,
        linear_drag: 5.0,
        quadratic_drag: 10.0,
    };

    /// Returns the drag at a speed, which is also the thrust that holds it.
    ///
    /// # Arguments
    ///
    /// * `speed` - The speed ahead $v$, in m/s.
    ///
    /// # Returns
    ///
    /// $D(v)$, in N.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate_examples::boat::Hull;
    ///
    /// assert_eq!(Hull::DINGHY.drag(2.0), 50.0);
    /// assert_eq!(Hull::DINGHY.drag(-2.0), -50.0);
    /// ```
    pub fn drag(&self, speed: f64) -> f64 {
        self.linear_drag * speed + self.quadratic_drag * speed.abs() * speed
    }

    /// Returns the derivatives of the turn rate and the speed under a torque and a thrust.
    fn accelerations(&self, turn_rate: f64, speed: f64, torque: f64, thrust: f64) -> (f64, f64) {
        (
            (torque - self.turn_damping * turn_rate) / self.inertia,
            (thrust - self.drag(speed)) / self.mass,
        )
    }
}

/// A boat with two propellers side by side, which answer at once.
///
/// The state is the heading, the turn rate and the speed. The input is the thrust of the left and
/// of the right propeller, in N, and the output is the heading.
///
/// # Examples
///
/// ```
/// use regulate::plants::Plant;
/// use regulate_examples::boat::TwinPropellerBoat;
///
/// // More thrust on the left turns it to the right.
/// let [_, turn, _] = TwinPropellerBoat::DINGHY.derivative(&[0.0; 3], &[10.0, 0.0]);
/// assert!(turn > 0.0);
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TwinPropellerBoat {
    /// The hull.
    pub hull: Hull,
    /// How far each propeller is from the middle, in m.
    pub arm: f64,
}

impl TwinPropellerBoat {
    /// The boat of the examples.
    pub const DINGHY: Self = Self {
        hull: Hull::DINGHY,
        arm: 0.4,
    };
}

impl Plant<f64> for TwinPropellerBoat {
    type State = [f64; 3];
    type Input = [f64; 2];
    type Output = f64;

    fn derivative(&self, state: &[f64; 3], input: &[f64; 2]) -> [f64; 3] {
        let ([_, turn_rate, speed], [left, right]) = (*state, *input);
        let (turning, speeding) = self
            .hull
            .accelerations(turn_rate, speed, self.arm * (left - right), left + right);
        [turn_rate, turning, speeding]
    }

    fn output(&self, state: &[f64; 3]) -> f64 {
        state[0]
    }
}

/// A boat with one propeller and, behind it, a rudder that follows its command slowly.
///
/// A rudder at the angle $\delta$ turns the boat with the water that flows past it, from the motion
/// and from the propeller:
///
/// ```math
/// \tau = k (v \lvert v \rvert + c F) \delta, \qquad T \dot{\delta} = \delta_{\text{cmd}} - \delta
/// ```
///
/// The state is the heading, the turn rate, the speed and the rudder's angle. The input is the
/// thrust, in N, and the rudder's command, in radians. The output is the heading.
///
/// # Examples
///
/// ```
/// use regulate_examples::boat::RudderBoat;
///
/// // At rest with the propeller stopped, a rudder does nothing.
/// assert_eq!(RudderBoat::DINGHY.rudder_effectiveness(0.0, 0.0), 0.0);
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RudderBoat {
    /// The hull.
    pub hull: Hull,
    /// The rudder's coefficient $k$, in N·m·s²/m² per radian.
    pub rudder_coefficient: f64,
    /// How much the propeller's thrust adds to the flow, $c$, in m²/s² per N.
    pub propeller_wash: f64,
    /// The rudder's time constant $T$, in seconds.
    pub rudder_time_constant: f64,
}

impl RudderBoat {
    /// The boat of the examples.
    pub const DINGHY: Self = Self {
        hull: Hull::DINGHY,
        rudder_coefficient: 12.0,
        propeller_wash: 0.03,
        rudder_time_constant: 1.0,
    };

    /// Returns the torque per radian of rudder, $k (v \lvert v \rvert + c F)$.
    ///
    /// # Arguments
    ///
    /// * `speed` - The speed ahead $v$, in m/s.
    /// * `thrust` - The propeller's thrust $F$, in N. Backwards, it sends no water past the rudder.
    ///
    /// # Returns
    ///
    /// The effectiveness, in N·m per radian.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate_examples::boat::RudderBoat;
    ///
    /// let boat = RudderBoat::DINGHY;
    /// assert_eq!(boat.rudder_effectiveness(2.0, 0.0), 48.0);
    /// assert!(boat.rudder_effectiveness(0.0, 50.0) > 0.0);
    /// ```
    pub fn rudder_effectiveness(&self, speed: f64, thrust: f64) -> f64 {
        self.rudder_coefficient * (speed * speed.abs() + self.propeller_wash * thrust.max(0.0))
    }
}

impl Plant<f64> for RudderBoat {
    type State = [f64; 4];
    type Input = [f64; 2];
    type Output = f64;

    fn derivative(&self, state: &[f64; 4], input: &[f64; 2]) -> [f64; 4] {
        let ([_, turn_rate, speed, rudder], [thrust, rudder_command]) = (*state, *input);
        let torque = self.rudder_effectiveness(speed, thrust) * rudder;
        let (turning, speeding) = self.hull.accelerations(turn_rate, speed, torque, thrust);
        [
            turn_rate,
            turning,
            speeding,
            (rudder_command - rudder) / self.rudder_time_constant,
        ]
    }

    fn output(&self, state: &[f64; 4]) -> f64 {
        state[0]
    }
}

#[cfg(test)]
mod tests {
    use super::{RudderBoat, TwinPropellerBoat};
    use crate::hold;

    #[test]
    fn the_thrust_that_equals_the_drag_holds_the_speed() {
        let boat = TwinPropellerBoat::DINGHY;
        let half = boat.hull.drag(1.5) / 2.0;
        let state = hold(&boat, &[0.3, 0.0, 1.5], &[half; 2], 10.0, 100);
        assert_eq!(state, [0.3, 0.0, 1.5]);
    }

    #[test]
    fn a_rudder_turns_the_boat_to_its_own_side_and_slowly() {
        let boat = RudderBoat::DINGHY;
        let input = [boat.hull.drag(2.0), 0.2];
        let [heading, turn_rate, _, rudder] = hold(&boat, &[0.0, 0.0, 2.0, 0.0], &input, 1.0, 100);
        assert!(heading > 0.0 && turn_rate > 0.0);
        // One time constant: 63% of the way.
        assert!((rudder / 0.2 - (1.0 - (-1.0_f64).exp())).abs() < 1e-6);
    }
}
