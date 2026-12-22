//! A pole balanced on a cart: the plant of the cart-pole examples.
//!
//! # Examples
//!
//! Left alone, the pole falls:
//!
//! ```
//! use regulate_examples::cart_pole::CartPole;
//! use regulate_examples::hold;
//!
//! let upright_ish = [0.0, 0.0, 0.01, 0.0];
//! let [_, _, angle, _] = hold(&CartPole::ON_THE_LEVEL, &upright_ish, &0.0, 0.5, 50);
//! assert!(angle > 0.05);
//! ```

use nalgebra::{Matrix1, Matrix4, RowVector4, Vector4};
use regulate::ControlError;
use regulate::linear::ContinuousStateSpace;
use regulate::plants::Plant;

/// Gravity $g$, in m/s².
const GRAVITY: f64 = 9.81;

/// A point mass on a light pole, hinged on a cart that a force pushes along a track.
///
/// The state is $x = [p, \dot{p}, \theta, \dot{\theta}]$: the cart's position, and the pole's angle
/// from the track's normal, positive toward $+p$. With the cart's mass $M$, the bob's mass $m$, the
/// pole's length $l$ and a track that climbs at an angle $\alpha$:
///
/// ```math
/// \begin{aligned}
/// \ddot{p} &= \frac{F + m \sin\theta \, (l \dot{\theta}^2 - g' \cos\theta)}{M + m \sin^2\theta}
///   - g \sin\alpha \\
/// \ddot{\theta} &= \frac{-F \cos\theta - m l \dot{\theta}^2 \sin\theta \cos\theta
///   + (M + m) g' \sin\theta}{l (M + m \sin^2\theta)}
/// \end{aligned}
/// \qquad g' = g \cos\alpha
/// ```
///
/// # Examples
///
/// ```
/// use regulate::plants::Plant;
/// use regulate_examples::cart_pole::CartPole;
///
/// // A push to the right tips the pole to the left.
/// let [_, acceleration, _, angular_acceleration] = CartPole::ON_THE_LEVEL.derivative(&[0.0; 4], &1.0);
/// assert!(acceleration > 0.0 && angular_acceleration < 0.0);
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CartPole {
    /// The cart's mass $M$, in kg.
    pub cart_mass: f64,
    /// The bob's mass $m$, in kg.
    pub bob_mass: f64,
    /// The pole's length $l$, in metres.
    pub length: f64,
    /// The angle $\alpha$ at which the track climbs toward $+p$, in radians.
    pub slope: f64,
}

impl CartPole {
    /// A 1 kg cart with 0.2 kg on a half-metre pole, on a level track.
    pub const ON_THE_LEVEL: Self = Self {
        cart_mass: 1.0,
        bob_mass: 0.2,
        length: 0.5,
        slope: 0.0,
    };

    // --8<-- [start:linear]
    /// Linearizes the level cart-pole about the upright pole, with the cart's position as output.
    ///
    /// ```math
    /// A = \begin{bmatrix}
    ///   0 & 1 & 0 & 0 \\
    ///   0 & 0 & -m g / M & 0 \\
    ///   0 & 0 & 0 & 1 \\
    ///   0 & 0 & (M + m) g / (M l) & 0
    /// \end{bmatrix}, \quad
    /// B = \begin{bmatrix} 0 \\ 1 / M \\ 0 \\ -1 / (M l) \end{bmatrix}, \quad
    /// C = \begin{bmatrix} 1 & 0 & 0 & 0 \end{bmatrix}
    /// ```
    ///
    /// # Returns
    ///
    /// The continuous model $\dot{x} = A x + B u$, $y = C x$.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if a parameter is not finite, or $M$ or $l$ is zero.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate_examples::cart_pole::CartPole;
    ///
    /// let model = CartPole::ON_THE_LEVEL.linearized()?;
    /// // The upright pole is unstable: gravity accelerates it away.
    /// assert!(model.a()[(3, 2)] > 0.0);
    /// # Ok::<(), regulate::ControlError>(())
    /// ```
    pub fn linearized(&self) -> Result<ContinuousStateSpace<f64, 4, 1, 1>, ControlError> {
        let total_mass = self.cart_mass + self.bob_mass;
        let coupling = -self.bob_mass * GRAVITY / self.cart_mass;
        let toppling = total_mass * GRAVITY / (self.cart_mass * self.length);
        ContinuousStateSpace::new(
            Matrix4::new(
                0.0, 1.0, 0.0, 0.0, //
                0.0, 0.0, coupling, 0.0, //
                0.0, 0.0, 0.0, 1.0, //
                0.0, 0.0, toppling, 0.0,
            ),
            Vector4::new(0.0, 1.0 / self.cart_mass, 0.0, -1.0 / (self.cart_mass * self.length)),
            RowVector4::new(1.0, 0.0, 0.0, 0.0),
            Matrix1::new(0.0),
        )
    }
    // --8<-- [end:linear]
}

impl Plant<f64> for CartPole {
    type State = [f64; 4];
    type Input = f64;
    type Output = f64;

    fn derivative(&self, state: &[f64; 4], force: &f64) -> [f64; 4] {
        let [_, velocity, angle, angular_rate] = *state;
        let (sine, cosine) = angle.sin_cos();
        let normal_gravity = GRAVITY * self.slope.cos();
        let effective_mass = self.cart_mass + self.bob_mass * sine * sine;
        let centrifugal = self.length * angular_rate * angular_rate;
        let acceleration = (force + self.bob_mass * sine * (centrifugal - normal_gravity * cosine)) / effective_mass
            - GRAVITY * self.slope.sin();
        let angular_acceleration = (-force * cosine - self.bob_mass * centrifugal * sine * cosine
            + (self.cart_mass + self.bob_mass) * normal_gravity * sine)
            / (self.length * effective_mass);
        [velocity, acceleration, angular_rate, angular_acceleration]
    }

    fn output(&self, state: &[f64; 4]) -> f64 {
        let [position, _, _, _] = *state;
        position
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_linear_model_matches_the_plant_near_upright() {
        let plant = CartPole::ON_THE_LEVEL;
        let model = plant.linearized().unwrap();
        let state = Vector4::new(0.3, -0.2, 1e-4, 1e-4);
        let linear = model.a() * state + model.b() * 1e-3;
        let nonlinear = Vector4::from(plant.derivative(&state.into(), &1e-3));
        assert!((linear - nonlinear).abs().max() < 1e-9);
    }

    #[test]
    fn a_vertical_pole_balances_on_a_slope() {
        // Held still on a slope, the pole stands truly vertical, which is α from the track's normal.
        let slope = 0.1_f64;
        let plant = CartPole {
            slope,
            ..CartPole::ON_THE_LEVEL
        };
        let holding_force = (plant.cart_mass + plant.bob_mass) * GRAVITY * slope.sin();
        let rates = Vector4::from(plant.derivative(&[0.0, 0.0, slope, 0.0], &holding_force));
        assert!(rates.abs().max() < 1e-12);
    }
}
