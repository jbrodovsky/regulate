//! Canonical plant models and a fixed-step RK4 integrator.
//!
//! A [`Plant`] is a continuous-time system
//!
//! ```math
//! \dot{x} = f(x, u), \qquad y = h(x)
//! ```
//!
//! with a state $x$, an input $u$ and an output $y$, all in SI units. Each plant chooses their
//! types: the canonical plants here have one input and one output, so theirs are scalars and an
//! array of states, while [`linear::ContinuousStateSpace`](crate::linear::ContinuousStateSpace)
//! uses vectors for all three. [`rk4_step`] advances any plant by one time step with the input held
//! constant (zero-order hold), which matches a discrete controller driving a continuous plant.
//!
//! # Examples
//!
//! A first-order lag driven by a unit step reaches $1 - e^{-1}$ after one time constant:
//!
//! ```
//! use regulate::plants::{rk4_step, FirstOrderLag, Plant};
//! # use regulate::ControlError;
//!
//! let plant = FirstOrderLag::new(1.0, 0.5)?;
//! let mut state = [0.0];
//! for _ in 0..500 {
//!     state = rk4_step(&plant, &state, &1.0, 0.001);
//! }
//! assert!((plant.output(&state) - (1.0 - (-1.0_f64).exp())).abs() < 1e-9);
//! # Ok::<(), ControlError>(())
//! ```

use crate::{ControlError, Real};

/// A state that an integrator can move: the array or vector a [`Plant`] keeps its states in.
///
/// Implemented for `[T; N]` and, with the `std` or `libm` feature, for nalgebra's `SVector`.
/// Implement it for a struct of your own to give a plant's states names.
///
/// # Examples
///
/// ```
/// use regulate::plants::StateVector;
///
/// #[derive(Clone, Copy)]
/// struct Tank {
///     level: f64,
///     temperature: f64,
/// }
///
/// impl StateVector<f64> for Tank {
///     fn add_scaled(&self, rate: &Self, scale: f64) -> Self {
///         Self {
///             level: self.level + scale * rate.level,
///             temperature: self.temperature + scale * rate.temperature,
///         }
///     }
/// }
///
/// let filling = Tank { level: 0.1, temperature: -0.5 };
/// let later = Tank { level: 1.0, temperature: 80.0 }.add_scaled(&filling, 10.0);
/// assert_eq!((later.level, later.temperature), (2.0, 75.0));
/// ```
pub trait StateVector<T: Real>: Copy {
    /// Returns $x + s v$, element by element.
    ///
    /// # Arguments
    ///
    /// * `rate` - The rate of change $v$, in the same type as the state.
    /// * `scale` - The scale $s$, a time in seconds.
    ///
    /// # Returns
    ///
    /// The moved state.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::plants::StateVector;
    ///
    /// assert_eq!([1.0, 2.0].add_scaled(&[10.0, -10.0], 0.5), [6.0, -3.0]);
    /// ```
    #[must_use]
    fn add_scaled(&self, rate: &Self, scale: T) -> Self;
}

impl<T: Real, const N: usize> StateVector<T> for [T; N] {
    fn add_scaled(&self, rate: &Self, scale: T) -> Self {
        let mut result = *self;
        for (value, &derivative) in result.iter_mut().zip(rate) {
            *value += scale * derivative;
        }
        result
    }
}

// Elementwise, so it needs neither `std` nor `libm`, which `nalgebra::RealField` does.
impl<T: Real + nalgebra::Scalar, const N: usize> StateVector<T> for nalgebra::SVector<T, N> {
    fn add_scaled(&self, rate: &Self, scale: T) -> Self {
        let mut result = *self;
        for (value, &derivative) in result.iter_mut().zip(rate.iter()) {
            *value += scale * derivative;
        }
        result
    }
}

/// A continuous-time plant $\dot{x} = f(x, u)$, $y = h(x)$.
///
/// A plant with one input and one output uses scalars for both, as the canonical ones do. A plant
/// with several uses a vector, or a struct with named fields. The output has no direct term from
/// the input: what a sensor reads depends on the state alone.
///
/// # Examples
///
/// ```
/// use regulate::plants::{DoubleIntegrator, Plant};
///
/// let plant = DoubleIntegrator;
/// // State [position, velocity]; a unit force accelerates it at 1 m/s².
/// assert_eq!(plant.derivative(&[0.0, 2.0], &1.0), [2.0, 1.0]);
/// assert_eq!(plant.output(&[3.0, 2.0]), 3.0);
/// ```
///
/// A cart that two motors push, one of them half as strong:
///
/// ```
/// use nalgebra::Vector2;
/// use regulate::plants::{rk4_step, Plant};
///
/// struct TwoMotorCart;
///
/// impl Plant<f64> for TwoMotorCart {
///     type State = Vector2<f64>; // position, velocity
///     type Input = Vector2<f64>; // the two forces
///     type Output = f64;
///
///     fn derivative(&self, state: &Vector2<f64>, forces: &Vector2<f64>) -> Vector2<f64> {
///         Vector2::new(state.y, forces.x + 0.5 * forces.y)
///     }
///
///     fn output(&self, state: &Vector2<f64>) -> f64 {
///         state.x
///     }
/// }
///
/// let state = rk4_step(&TwoMotorCart, &Vector2::zeros(), &Vector2::new(1.0, 2.0), 1.0);
/// assert!((state.x - 1.0).abs() < 1e-12 && (state.y - 2.0).abs() < 1e-12);
/// ```
pub trait Plant<T: Real> {
    /// The state $x$.
    type State: StateVector<T>;
    /// The input $u$.
    type Input;
    /// The output $y$.
    type Output;

    /// Returns the state derivative $\dot{x} = f(x, u)$.
    ///
    /// # Arguments
    ///
    /// * `state` - The state $x$.
    /// * `input` - The input $u$.
    ///
    /// # Returns
    ///
    /// The derivative $\dot{x}$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::plants::{FirstOrderLag, Plant};
    /// # use regulate::ControlError;
    ///
    /// let plant = FirstOrderLag::new(2.0, 0.5)?;
    /// assert_eq!(plant.derivative(&[0.0], &1.0), [4.0]);
    /// # Ok::<(), ControlError>(())
    /// ```
    fn derivative(&self, state: &Self::State, input: &Self::Input) -> Self::State;

    /// Returns the measured output $y = h(x)$.
    ///
    /// # Arguments
    ///
    /// * `state` - The state $x$.
    ///
    /// # Returns
    ///
    /// The output $y$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::plants::{FirstOrderLag, Plant};
    /// # use regulate::ControlError;
    ///
    /// let plant = FirstOrderLag::new(2.0, 0.5)?;
    /// assert_eq!(plant.output(&[0.25]), 0.25);
    /// # Ok::<(), ControlError>(())
    /// ```
    fn output(&self, state: &Self::State) -> Self::Output;
}

/// Advances a plant by one time step with fourth-order Runge-Kutta, holding the input constant.
///
/// ```math
/// \begin{aligned}
/// k_1 &= f(x_k, u_k), & k_2 &= f(x_k + \tfrac{h}{2} k_1, u_k), \\
/// k_3 &= f(x_k + \tfrac{h}{2} k_2, u_k), & k_4 &= f(x_k + h k_3, u_k), \\
/// x_{k+1} &= x_k + \tfrac{h}{6} (k_1 + 2 k_2 + 2 k_3 + k_4)
/// \end{aligned}
/// ```
///
/// # Arguments
///
/// * `plant` - The plant $f$.
/// * `state` - The state $x_k$.
/// * `input` - The input $u_k$, held over the step.
/// * `time_step` - The step $h$, in seconds.
///
/// # Returns
///
/// The state $x_{k+1}$.
///
/// # Examples
///
/// RK4 is exact for a double integrator under a constant force:
///
/// ```
/// use regulate::plants::{rk4_step, DoubleIntegrator};
///
/// let state = rk4_step(&DoubleIntegrator, &[0.0, 0.0], &2.0, 1.0);
/// assert_eq!(state, [1.0, 2.0]);
/// ```
pub fn rk4_step<T: Real, P: Plant<T>>(plant: &P, state: &P::State, input: &P::Input, time_step: T) -> P::State {
    let half_step = T::HALF * time_step;
    let two = T::ONE + T::ONE;
    let sixth_step = time_step / (two + two + two);
    let k1 = plant.derivative(state, input);
    let k2 = plant.derivative(&state.add_scaled(&k1, half_step), input);
    let k3 = plant.derivative(&state.add_scaled(&k2, half_step), input);
    let k4 = plant.derivative(&state.add_scaled(&k3, time_step), input);
    let weighted_sum = k1.add_scaled(&k2, two).add_scaled(&k3, two).add_scaled(&k4, T::ONE);
    state.add_scaled(&weighted_sum, sixth_step)
}

/// Returns `Ok(value)` if it is finite and strictly positive.
fn positive<T: Real>(value: T) -> Result<T, ControlError> {
    if !value.is_finite() {
        Err(ControlError::NonFinite)
    } else if value <= T::ZERO {
        Err(ControlError::InvalidParameter)
    } else {
        Ok(value)
    }
}

/// Returns `Ok(value)` if it is finite and not negative.
fn non_negative<T: Real>(value: T) -> Result<T, ControlError> {
    if !value.is_finite() {
        Err(ControlError::NonFinite)
    } else if value < T::ZERO {
        Err(ControlError::InvalidParameter)
    } else {
        Ok(value)
    }
}

/// A first-order lag $\tau \dot{y} = K u - y$, with the output $y$ as its only state.
///
/// Transfer function $G(s) = K / (\tau s + 1)$.
///
/// # Examples
///
/// ```
/// use regulate::plants::{FirstOrderLag, Plant};
/// # use regulate::ControlError;
///
/// let plant = FirstOrderLag::new(1.0, 2.0)?;
/// assert_eq!(plant.derivative(&[1.0], &1.0), [0.0]);
/// # Ok::<(), ControlError>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FirstOrderLag<T: Real> {
    gain: T,
    time_constant: T,
}

impl<T: Real> FirstOrderLag<T> {
    /// Creates a first-order lag.
    ///
    /// # Arguments
    ///
    /// * `gain` - The DC gain $K$.
    /// * `time_constant` - The time constant $\tau$, in seconds.
    ///
    /// # Returns
    ///
    /// The plant.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if a parameter is NaN or $\pm\infty$, and
    /// [`ControlError::InvalidParameter`] if $\tau \le 0$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::plants::FirstOrderLag;
    /// use regulate::ControlError;
    ///
    /// assert!(FirstOrderLag::new(1.0, 0.5).is_ok());
    /// assert_eq!(FirstOrderLag::new(1.0, 0.0), Err(ControlError::InvalidParameter));
    /// ```
    pub fn new(gain: T, time_constant: T) -> Result<Self, ControlError> {
        if !gain.is_finite() {
            return Err(ControlError::NonFinite);
        }
        Ok(Self {
            gain,
            time_constant: positive(time_constant)?,
        })
    }
}

impl<T: Real> Plant<T> for FirstOrderLag<T> {
    type State = [T; 1];
    type Input = T;
    type Output = T;

    fn derivative(&self, state: &[T; 1], input: &T) -> [T; 1] {
        let [output] = *state;
        [(self.gain * *input - output) / self.time_constant]
    }

    fn output(&self, state: &[T; 1]) -> T {
        let [output] = *state;
        output
    }
}

/// A mass-spring-damper $m \ddot{p} + c \dot{p} + k p = F$, with state $x = [p, \dot{p}]$.
///
/// The input is a force $F$ in newtons and the output the position $p$ in metres.
///
/// # Examples
///
/// ```
/// use regulate::plants::{MassSpringDamper, Plant};
/// # use regulate::ControlError;
///
/// let plant = MassSpringDamper::new(2.0, 0.5, 8.0)?;
/// // At rest, displaced 1 m: the spring pulls back at k/m = 4 m/s².
/// assert_eq!(plant.derivative(&[1.0, 0.0], &0.0), [0.0, -4.0]);
/// # Ok::<(), ControlError>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MassSpringDamper<T: Real> {
    mass: T,
    damping: T,
    stiffness: T,
}

impl<T: Real> MassSpringDamper<T> {
    /// Creates a mass-spring-damper.
    ///
    /// # Arguments
    ///
    /// * `mass` - The mass $m$, in kilograms.
    /// * `damping` - The damping coefficient $c$, in N·s/m.
    /// * `stiffness` - The spring constant $k$, in N/m.
    ///
    /// # Returns
    ///
    /// The plant.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if a parameter is NaN or $\pm\infty$, and
    /// [`ControlError::InvalidParameter`] if $m \le 0$, $c < 0$ or $k < 0$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::plants::MassSpringDamper;
    /// use regulate::ControlError;
    ///
    /// assert!(MassSpringDamper::new(1.0, 0.2, 4.0).is_ok());
    /// assert_eq!(MassSpringDamper::new(0.0, 0.2, 4.0), Err(ControlError::InvalidParameter));
    /// ```
    pub fn new(mass: T, damping: T, stiffness: T) -> Result<Self, ControlError> {
        Ok(Self {
            mass: positive(mass)?,
            damping: non_negative(damping)?,
            stiffness: non_negative(stiffness)?,
        })
    }
}

impl<T: Real> Plant<T> for MassSpringDamper<T> {
    type State = [T; 2];
    type Input = T;
    type Output = T;

    fn derivative(&self, state: &[T; 2], input: &T) -> [T; 2] {
        let [position, velocity] = *state;
        let acceleration = (*input - self.damping * velocity - self.stiffness * position) / self.mass;
        [velocity, acceleration]
    }

    fn output(&self, state: &[T; 2]) -> T {
        let [position, _] = *state;
        position
    }
}

/// A unit-mass double integrator $\ddot{p} = u$, with state $x = [p, \dot{p}]$.
///
/// The output is the position $p$.
///
/// # Examples
///
/// ```
/// use regulate::plants::{DoubleIntegrator, Plant};
///
/// assert_eq!(DoubleIntegrator.derivative(&[0.0, 1.0], &-1.0), [1.0, -1.0]);
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct DoubleIntegrator;

impl<T: Real> Plant<T> for DoubleIntegrator {
    type State = [T; 2];
    type Input = T;
    type Output = T;

    fn derivative(&self, state: &[T; 2], input: &T) -> [T; 2] {
        let [_, velocity] = *state;
        [velocity, *input]
    }

    fn output(&self, state: &[T; 2]) -> T {
        let [position, _] = *state;
        position
    }
}

/// An armature-controlled DC motor, with state $x = [\omega, i]$ and output the speed $\omega$.
///
/// ```math
/// J \dot{\omega} = K_t i - b \omega, \qquad L \dot{i} = V - R i - K_t \omega
/// ```
///
/// The input is the armature voltage $V$. The torque and back-EMF constants are equal in SI
/// units, so one constant $K_t$ serves both.
///
/// # Examples
///
/// ```
/// use regulate::plants::{DcMotor, Plant};
/// # use regulate::ControlError;
///
/// let motor = DcMotor::new(0.01, 0.1, 0.01, 1.0, 0.5)?;
/// // At rest, 1 V drives current up at V / L = 2 A/s.
/// assert_eq!(motor.derivative(&[0.0, 0.0], &1.0), [0.0, 2.0]);
/// # Ok::<(), ControlError>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DcMotor<T: Real> {
    inertia: T,
    friction: T,
    motor_constant: T,
    resistance: T,
    inductance: T,
}

impl<T: Real> DcMotor<T> {
    /// Creates a DC motor.
    ///
    /// # Arguments
    ///
    /// * `inertia` - The rotor inertia $J$, in kg·m².
    /// * `friction` - The viscous friction $b$, in N·m·s.
    /// * `motor_constant` - The torque and back-EMF constant $K_t$, in N·m/A.
    /// * `resistance` - The armature resistance $R$, in ohms.
    /// * `inductance` - The armature inductance $L$, in henries.
    ///
    /// # Returns
    ///
    /// The plant.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if a parameter is NaN or $\pm\infty$, and
    /// [`ControlError::InvalidParameter`] if $J$, $K_t$ or $L$ is not positive, or $b$ or $R$
    /// is negative.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::plants::DcMotor;
    /// use regulate::ControlError;
    ///
    /// assert!(DcMotor::new(0.01, 0.1, 0.01, 1.0, 0.5).is_ok());
    /// assert_eq!(DcMotor::new(0.01, 0.1, 0.01, 1.0, 0.0), Err(ControlError::InvalidParameter));
    /// ```
    pub fn new(inertia: T, friction: T, motor_constant: T, resistance: T, inductance: T) -> Result<Self, ControlError> {
        Ok(Self {
            inertia: positive(inertia)?,
            friction: non_negative(friction)?,
            motor_constant: positive(motor_constant)?,
            resistance: non_negative(resistance)?,
            inductance: positive(inductance)?,
        })
    }

    /// Returns the steady-state speed per volt, $K_t / (R b + K_t^2)$, in rad/(s·V).
    ///
    /// # Returns
    ///
    /// The DC gain from voltage to speed.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::plants::DcMotor;
    /// # use regulate::ControlError;
    ///
    /// let motor = DcMotor::new(0.01, 0.0, 0.5, 1.0, 0.5)?;
    /// assert_eq!(motor.dc_gain(), 2.0);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn dc_gain(&self) -> T {
        // K / (R b + K^2), divided through by K so that K^2 cannot underflow or overflow.
        T::ONE / (self.resistance * (self.friction / self.motor_constant) + self.motor_constant)
    }
}

impl<T: Real> Plant<T> for DcMotor<T> {
    type State = [T; 2];
    type Input = T;
    type Output = T;

    fn derivative(&self, state: &[T; 2], input: &T) -> [T; 2] {
        let [speed, current] = *state;
        let angular_acceleration = (self.motor_constant * current - self.friction * speed) / self.inertia;
        let current_rate = (*input - self.resistance * current - self.motor_constant * speed) / self.inductance;
        [angular_acceleration, current_rate]
    }

    fn output(&self, state: &[T; 2]) -> T {
        let [speed, _] = *state;
        speed
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn simulate<P: Plant<f64, Input = f64>>(
        plant: &P,
        mut state: P::State,
        input: f64,
        time_step: f64,
        steps: u32,
    ) -> P::State {
        for _ in 0..steps {
            state = rk4_step(plant, &state, &input, time_step);
        }
        state
    }

    #[test]
    fn first_order_lag_matches_analytic_step() {
        let plant = FirstOrderLag::new(3.0, 0.2).unwrap();
        let state = simulate(&plant, [0.0], 2.0, 1e-3, 500);
        let expected = 6.0 * (1.0 - (-0.5_f64 / 0.2).exp());
        assert!((plant.output(&state) - expected).abs() < 1e-10);
    }

    #[test]
    fn double_integrator_is_exact() {
        let state = simulate(&DoubleIntegrator, [1.0, -1.0], 0.5, 0.1, 20);
        // p = p0 + v0 t + u t²/2 = 1 - 2 + 1 = 0, v = v0 + u t = 0.
        assert!(state[0].abs() < 1e-12);
        assert!(state[1].abs() < 1e-12);
    }

    #[test]
    fn mass_spring_damper_settles_at_static_deflection() {
        let plant = MassSpringDamper::new(1.0, 2.0, 4.0).unwrap();
        let state = simulate(&plant, [0.0, 0.0], 8.0, 1e-3, 30_000);
        assert!((plant.output(&state) - 2.0).abs() < 1e-9);
        assert!(state[1].abs() < 1e-9);
    }

    #[test]
    fn undamped_oscillator_conserves_energy() {
        let plant = MassSpringDamper::new(1.0, 0.0, 1.0).unwrap();
        let period = 2.0 * core::f64::consts::PI;
        let state = simulate(&plant, [1.0, 0.0], 0.0, period / 1000.0, 1000);
        assert!((state[0] - 1.0).abs() < 1e-9);
        assert!(state[1].abs() < 1e-9);
    }

    #[test]
    fn dc_motor_reaches_dc_gain() {
        let motor = DcMotor::new(0.01, 0.1, 0.01, 1.0, 0.5).unwrap();
        let state = simulate(&motor, [0.0, 0.0], 12.0, 1e-3, 10_000);
        assert!((motor.output(&state) - 12.0 * motor.dc_gain()).abs() < 1e-6);
    }

    #[test]
    fn rk4_error_is_fourth_order() {
        let plant = FirstOrderLag::new(1.0, 1.0).unwrap();
        let exact = 1.0 - (-1.0_f64).exp();
        let coarse = (simulate(&plant, [0.0], 1.0, 0.1, 10)[0] - exact).abs();
        let fine = (simulate(&plant, [0.0], 1.0, 0.05, 20)[0] - exact).abs();
        let ratio = coarse / fine;
        assert!((14.0..18.0).contains(&ratio), "ratio {ratio}");
    }

    #[test]
    fn constructors_reject_bad_parameters() {
        assert_eq!(FirstOrderLag::new(f64::NAN, 1.0), Err(ControlError::NonFinite));
        assert_eq!(FirstOrderLag::new(1.0, -1.0), Err(ControlError::InvalidParameter));
        assert_eq!(FirstOrderLag::new(1.0, f64::INFINITY), Err(ControlError::NonFinite));
        assert_eq!(
            MassSpringDamper::new(1.0, -0.1, 1.0),
            Err(ControlError::InvalidParameter)
        );
        assert_eq!(MassSpringDamper::new(1.0, 0.1, f64::NAN), Err(ControlError::NonFinite));
        assert_eq!(
            DcMotor::new(0.01, 0.1, 0.0, 1.0, 0.5),
            Err(ControlError::InvalidParameter)
        );
        assert_eq!(
            DcMotor::new(0.01, 0.1, 0.01, -1.0, 0.5),
            Err(ControlError::InvalidParameter)
        );
    }
}
