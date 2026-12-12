//! Linear state-space models and control (tier 2).
//!
//! A continuous-time model $\dot{x} = A x + B u$, $y = C x + D u$ is discretized with a
//! zero-order hold on the input, the exact discretization for a digital controller driving a
//! continuous plant:
//!
//! ```math
//! A_d = e^{A \Delta t}, \qquad B_d = \int_0^{\Delta t} e^{A \tau} \, d\tau \; B
//! ```
//!
//! Sizes are static: $N$ states, $M$ inputs and $P$ outputs are const generics, so every shape
//! is checked at compile time and nothing allocates. Scalars are [`f32`] or [`f64`] (bound
//! `T: Real + RealField`). nalgebra implements `RealField` for floats only with `std` or `libm`,
//! so this module needs one of those features.
//!
//! [`solve_dare`] solves the discrete algebraic Riccati equation that discrete LQR and LQI are
//! designed from:
//!
//! ```math
//! P = A^\top P A - A^\top P B (R + B^\top P B)^{-1} B^\top P A + Q,
//! \qquad K = (R + B^\top P B)^{-1} B^\top P A
//! ```
//!
//! # Examples
//!
//! A double integrator $\ddot{p} = u$ discretized at 0.1 s:
//!
//! ```
//! use nalgebra::{Matrix1x2, Matrix2, Matrix2x1, Matrix1};
//! use regulate::linear::ContinuousStateSpace;
//! use regulate::ControlError;
//!
//! let plant = ContinuousStateSpace::new(
//!     Matrix2::new(0.0, 1.0, 0.0, 0.0),
//!     Matrix2x1::new(0.0, 1.0),
//!     Matrix1x2::new(1.0, 0.0),
//!     Matrix1::new(0.0),
//! )?;
//! let discrete = plant.discretize(0.1)?;
//! assert!((discrete.a() - Matrix2::new(1.0, 0.1, 0.0, 1.0)).abs().max() < 1e-12);
//! assert!((discrete.b() - Matrix2x1::new(0.005, 0.1)).abs().max() < 1e-12);
//! # Ok::<(), ControlError>(())
//! ```

use nalgebra::{Cholesky, RealField, SMatrix, SVector};

use crate::{ControlError, Real};

/// Number of Taylor terms in the scaled matrix exponential. With $\lVert A h \rVert_\infty \le 1/2$
/// the truncation error is below $2^{-13} / 13!$, far under `f64` precision.
const TAYLOR_TERMS: usize = 12;

/// Upper bound on scaling-and-squaring halvings; reaching it means $\lVert A \Delta t \rVert$ is
/// beyond any physical model.
const MAX_SQUARINGS: usize = 64;

/// Returns [`ControlError::NonFinite`] unless every entry is finite.
pub(crate) fn check_finite<T: Real + RealField, const R: usize, const C: usize>(
    matrix: &SMatrix<T, R, C>,
) -> Result<(), ControlError> {
    if matrix.iter().all(|entry| Real::is_finite(*entry)) {
        Ok(())
    } else {
        Err(ControlError::NonFinite)
    }
}

/// Returns the induced infinity norm $\lVert A \rVert_\infty$, the largest absolute row sum.
fn infinity_norm<T: Real + RealField, const N: usize>(matrix: &SMatrix<T, N, N>) -> T {
    matrix
        .row_iter()
        .map(|row| row.iter().fold(T::ZERO, |sum, entry| sum + Real::abs(*entry)))
        .fold(T::ZERO, Real::max)
}

/// Returns $(e^{A \Delta t}, \int_0^{\Delta t} e^{A \tau} d\tau)$ by scaling and squaring.
///
/// The step is halved until $\lVert A h \rVert_\infty \le 1/2$, both matrices are summed as
/// Taylor series at $h$, then doubled back with $\Phi_{2h} = \Phi_h^2$ and
/// $\Gamma_{2h} = (I + \Phi_h) \Gamma_h$.
fn exponential_and_integral<T: Real + RealField, const N: usize>(
    a: &SMatrix<T, N, N>,
    time_step: T,
) -> Result<(SMatrix<T, N, N>, SMatrix<T, N, N>), ControlError> {
    let norm = infinity_norm(a);
    let mut step = time_step;
    let mut squarings = 0;
    for count in 0..=MAX_SQUARINGS {
        if norm * step <= T::HALF {
            squarings = count;
            break;
        }
        if count == MAX_SQUARINGS {
            return Err(ControlError::InvalidParameter);
        }
        step *= T::HALF;
    }
    let (mut exponential, mut integral) = taylor(a, step);
    for _ in 0..squarings {
        integral = integral + exponential * integral;
        exponential = exponential * exponential;
    }
    Ok((exponential, integral))
}

/// Returns the Taylor sums $\Phi = \sum_k (A h)^k / k!$ and $\Gamma = h \sum_k (A h)^k / (k+1)!$.
fn taylor<T: Real + RealField, const N: usize>(a: &SMatrix<T, N, N>, step: T) -> (SMatrix<T, N, N>, SMatrix<T, N, N>) {
    let scaled = a * step;
    let mut term = SMatrix::<T, N, N>::identity();
    let mut exponential = term;
    let mut integral = term * step;
    let mut order = T::ZERO;
    for _ in 0..TAYLOR_TERMS {
        order += T::ONE;
        term = term * scaled / order;
        exponential += term;
        integral += term * (step / (order + T::ONE));
    }
    (exponential, integral)
}

/// Iteration bound for the structured doubling algorithm. It converges quadratically, so a
/// well-posed problem needs far fewer; hitting the bound means the problem is ill-posed.
const MAX_DOUBLING_STEPS: usize = 64;

/// Returns `Ok(())` if $M$ is symmetric to within a relative tolerance.
fn check_symmetric<T: Real + RealField, const N: usize>(matrix: &SMatrix<T, N, N>) -> Result<(), ControlError> {
    let asymmetry = infinity_norm(&(matrix - matrix.transpose()));
    let tolerance =
        T::default_epsilon() * (T::ONE + T::ONE) * (T::ONE + T::ONE) * Real::max(T::ONE, infinity_norm(matrix));
    if asymmetry <= tolerance {
        Ok(())
    } else {
        Err(ControlError::InvalidParameter)
    }
}

/// Solves the discrete algebraic Riccati equation for the stabilizing solution $P$.
///
/// ```math
/// P = A^\top P A - A^\top P B (R + B^\top P B)^{-1} B^\top P A + Q
/// ```
///
/// Uses the structured doubling algorithm, which converges quadratically and needs only
/// $N \times N$ inverses:
///
/// ```math
/// \begin{aligned}
/// W_k &= I + G_k H_k, \qquad A_0 = A,\ G_0 = B R^{-1} B^\top,\ H_0 = Q \\
/// A_{k+1} &= A_k W_k^{-1} A_k \\
/// G_{k+1} &= G_k + A_k W_k^{-1} G_k A_k^\top \\
/// H_{k+1} &= H_k + A_k^\top H_k W_k^{-1} A_k \to P
/// \end{aligned}
/// ```
///
/// A solution exists when $(A, B)$ is stabilizable and $(A, Q^{1/2})$ is detectable. $Q$ must
/// be symmetric positive semidefinite (only symmetry is checked) and $R$ symmetric positive
/// definite.
///
/// # Arguments
///
/// * `a` - The discrete state matrix $A$.
/// * `b` - The discrete input matrix $B$.
/// * `state_cost` - The state weight $Q$.
/// * `input_cost` - The input weight $R$.
///
/// # Returns
///
/// The symmetric solution $P$.
///
/// # Errors
///
/// - [`ControlError::NonFinite`] if an entry is NaN or $\pm\infty$.
/// - [`ControlError::InvalidParameter`] if $Q$ is not symmetric or $R$ is not symmetric
///   positive definite.
/// - [`ControlError::NotConverged`] if the iteration diverges, hits a singular matrix or its bound,
///   which happens when no stabilizing solution exists.
///
/// # Examples
///
/// For $a = b = q = r = 1$ the solution is the golden ratio, $p^2 - p - 1 = 0$:
///
/// ```
/// use nalgebra::Matrix1;
/// use regulate::linear::solve_dare;
/// use regulate::ControlError;
///
/// let one = Matrix1::new(1.0_f64);
/// let solution = solve_dare(&one, &one, &one, &one)?;
/// assert!((solution[0] - (1.0 + 5.0_f64.sqrt()) / 2.0).abs() < 1e-12);
/// # Ok::<(), ControlError>(())
/// ```
pub fn solve_dare<T: Real + RealField, const N: usize, const M: usize>(
    a: &SMatrix<T, N, N>,
    b: &SMatrix<T, N, M>,
    state_cost: &SMatrix<T, N, N>,
    input_cost: &SMatrix<T, M, M>,
) -> Result<SMatrix<T, N, N>, ControlError> {
    check_finite(a)?;
    check_finite(b)?;
    check_finite(state_cost)?;
    check_finite(input_cost)?;
    check_symmetric(state_cost)?;
    check_symmetric(input_cost)?;
    let input_cost_inverse = Cholesky::new(*input_cost)
        .ok_or(ControlError::InvalidParameter)?
        .inverse();
    let mut transition = *a;
    let mut gramian = b * input_cost_inverse * b.transpose();
    let mut solution = *state_cost;
    for _ in 0..MAX_DOUBLING_STEPS {
        let coupling = (SMatrix::<T, N, N>::identity() + gramian * solution)
            .try_inverse()
            .ok_or(ControlError::NotConverged)?;
        let next_solution = solution + transition.transpose() * solution * coupling * transition;
        gramian += transition * coupling * gramian * transition.transpose();
        transition = transition * coupling * transition;
        check_finite(&next_solution).map_err(|_| ControlError::NotConverged)?;
        let change = infinity_norm(&(next_solution - solution));
        solution = next_solution;
        if change <= T::default_epsilon() * Real::max(T::ONE, infinity_norm(&solution)) {
            return Ok((solution + solution.transpose()) * T::HALF);
        }
    }
    Err(ControlError::NotConverged)
}

/// A continuous-time linear model $\dot{x} = A x + B u$, $y = C x + D u$.
///
/// $N$ states, $M$ inputs, $P$ outputs, in SI units of the user's choosing.
///
/// # Examples
///
/// ```
/// use nalgebra::{Matrix1, Matrix1x2, Matrix2, Matrix2x1};
/// use regulate::linear::ContinuousStateSpace;
/// use regulate::ControlError;
///
/// let plant = ContinuousStateSpace::new(
///     Matrix2::new(0.0, 1.0, -4.0, -0.4),
///     Matrix2x1::new(0.0, 1.0),
///     Matrix1x2::new(1.0, 0.0),
///     Matrix1::new(0.0),
/// )?;
/// assert_eq!(plant.a()[(1, 0)], -4.0);
/// # Ok::<(), ControlError>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ContinuousStateSpace<T: Real + RealField, const N: usize, const M: usize, const P: usize> {
    a: SMatrix<T, N, N>,
    b: SMatrix<T, N, M>,
    c: SMatrix<T, P, N>,
    d: SMatrix<T, P, M>,
}

impl<T: Real + RealField, const N: usize, const M: usize, const P: usize> ContinuousStateSpace<T, N, M, P> {
    /// Creates a continuous-time model.
    ///
    /// # Arguments
    ///
    /// * `a` - The state matrix $A$.
    /// * `b` - The input matrix $B$.
    /// * `c` - The output matrix $C$.
    /// * `d` - The feedthrough matrix $D$.
    ///
    /// # Returns
    ///
    /// The model.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if any entry is NaN or $\pm\infty$.
    ///
    /// # Examples
    ///
    /// ```
    /// use nalgebra::{Matrix1, Matrix1x2, Matrix2, Matrix2x1};
    /// use regulate::linear::ContinuousStateSpace;
    /// use regulate::ControlError;
    ///
    /// let bad = ContinuousStateSpace::new(
    ///     Matrix2::new(f64::NAN, 1.0, 0.0, 0.0),
    ///     Matrix2x1::new(0.0, 1.0),
    ///     Matrix1x2::new(1.0, 0.0),
    ///     Matrix1::new(0.0),
    /// );
    /// assert_eq!(bad, Err(ControlError::NonFinite));
    /// ```
    pub fn new(
        a: SMatrix<T, N, N>,
        b: SMatrix<T, N, M>,
        c: SMatrix<T, P, N>,
        d: SMatrix<T, P, M>,
    ) -> Result<Self, ControlError> {
        check_finite(&a)?;
        check_finite(&b)?;
        check_finite(&c)?;
        check_finite(&d)?;
        Ok(Self { a, b, c, d })
    }

    /// Returns the state matrix $A$.
    ///
    /// # Returns
    ///
    /// $A$.
    ///
    /// # Examples
    ///
    /// ```
    /// # use nalgebra::{Matrix1, Matrix1x2, Matrix2, Matrix2x1};
    /// # use regulate::linear::ContinuousStateSpace;
    /// # use regulate::ControlError;
    /// let a = Matrix2::new(0.0, 1.0, 0.0, 0.0);
    /// let plant = ContinuousStateSpace::new(a, Matrix2x1::zeros(), Matrix1x2::zeros(), Matrix1::zeros())?;
    /// assert_eq!(plant.a(), &a);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn a(&self) -> &SMatrix<T, N, N> {
        &self.a
    }

    /// Returns the input matrix $B$.
    ///
    /// # Returns
    ///
    /// $B$.
    ///
    /// # Examples
    ///
    /// ```
    /// # use nalgebra::{Matrix1, Matrix1x2, Matrix2, Matrix2x1};
    /// # use regulate::linear::ContinuousStateSpace;
    /// # use regulate::ControlError;
    /// let b = Matrix2x1::new(0.0, 1.0);
    /// let plant = ContinuousStateSpace::new(Matrix2::zeros(), b, Matrix1x2::zeros(), Matrix1::zeros())?;
    /// assert_eq!(plant.b(), &b);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn b(&self) -> &SMatrix<T, N, M> {
        &self.b
    }

    /// Returns the output matrix $C$.
    ///
    /// # Returns
    ///
    /// $C$.
    ///
    /// # Examples
    ///
    /// ```
    /// # use nalgebra::{Matrix1, Matrix1x2, Matrix2, Matrix2x1};
    /// # use regulate::linear::ContinuousStateSpace;
    /// # use regulate::ControlError;
    /// let c = Matrix1x2::new(1.0, 0.0);
    /// let plant = ContinuousStateSpace::new(Matrix2::zeros(), Matrix2x1::zeros(), c, Matrix1::zeros())?;
    /// assert_eq!(plant.c(), &c);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn c(&self) -> &SMatrix<T, P, N> {
        &self.c
    }

    /// Returns the feedthrough matrix $D$.
    ///
    /// # Returns
    ///
    /// $D$.
    ///
    /// # Examples
    ///
    /// ```
    /// # use nalgebra::{Matrix1, Matrix1x2, Matrix2, Matrix2x1};
    /// # use regulate::linear::ContinuousStateSpace;
    /// # use regulate::ControlError;
    /// let d = Matrix1::new(0.5);
    /// let plant = ContinuousStateSpace::new(Matrix2::zeros(), Matrix2x1::zeros(), Matrix1x2::zeros(), d)?;
    /// assert_eq!(plant.d(), &d);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn d(&self) -> &SMatrix<T, P, M> {
        &self.d
    }

    /// Discretizes the model with a zero-order hold on the input.
    ///
    /// ```math
    /// A_d = e^{A \Delta t}, \quad B_d = \int_0^{\Delta t} e^{A \tau} d\tau \, B,
    /// \quad C_d = C, \quad D_d = D
    /// ```
    ///
    /// The exponential and its integral are computed together by scaling and squaring, which
    /// stays exact for singular $A$ (integrators), unlike $A^{-1}(e^{A \Delta t} - I) B$.
    ///
    /// # Arguments
    ///
    /// * `time_step` - The sample period $\Delta t$, in seconds.
    ///
    /// # Returns
    ///
    /// The discrete model.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if $\Delta t$ or the result is NaN or $\pm\infty$, and
    /// [`ControlError::InvalidParameter`] if $\Delta t \le 0$ or $\lVert A \Delta t \rVert$ is
    /// too large to scale.
    ///
    /// # Examples
    ///
    /// A first-order lag $\dot{x} = -x + u$ has $A_d = e^{-\Delta t}$ and $B_d = 1 - e^{-\Delta t}$:
    ///
    /// ```
    /// use nalgebra::Matrix1;
    /// use regulate::linear::ContinuousStateSpace;
    /// use regulate::ControlError;
    ///
    /// let lag = ContinuousStateSpace::new(Matrix1::new(-1.0), Matrix1::new(1.0), Matrix1::new(1.0), Matrix1::new(0.0))?;
    /// let discrete = lag.discretize(0.5)?;
    /// assert!((discrete.a()[0] - (-0.5_f64).exp()).abs() < 1e-12);
    /// assert!((discrete.b()[0] - (1.0 - (-0.5_f64).exp())).abs() < 1e-12);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn discretize(&self, time_step: T) -> Result<DiscreteStateSpace<T, N, M, P>, ControlError> {
        if !Real::is_finite(time_step) {
            return Err(ControlError::NonFinite);
        }
        if time_step <= T::ZERO {
            return Err(ControlError::InvalidParameter);
        }
        let (exponential, integral) = exponential_and_integral(&self.a, time_step)?;
        DiscreteStateSpace::new(exponential, integral * self.b, self.c, self.d, time_step)
    }
}

/// A discrete-time linear model $x_{k+1} = A x_k + B u_k$, $y_k = C x_k + D u_k$.
///
/// Carries the sample period $\Delta t$ it was designed for.
///
/// # Examples
///
/// ```
/// use nalgebra::{Matrix1, Vector1};
/// use regulate::linear::DiscreteStateSpace;
/// use regulate::ControlError;
///
/// let plant = DiscreteStateSpace::new(Matrix1::new(0.5), Matrix1::new(1.0), Matrix1::new(2.0), Matrix1::new(0.0), 0.1)?;
/// let state = Vector1::new(1.0);
/// let input = Vector1::new(1.0);
/// assert_eq!(plant.next_state(&state, &input)?, Vector1::new(1.5));
/// assert_eq!(plant.output(&state, &input)?, Vector1::new(2.0));
/// # Ok::<(), ControlError>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DiscreteStateSpace<T: Real + RealField, const N: usize, const M: usize, const P: usize> {
    a: SMatrix<T, N, N>,
    b: SMatrix<T, N, M>,
    c: SMatrix<T, P, N>,
    d: SMatrix<T, P, M>,
    time_step: T,
}

impl<T: Real + RealField, const N: usize, const M: usize, const P: usize> DiscreteStateSpace<T, N, M, P> {
    /// Creates a discrete-time model.
    ///
    /// # Arguments
    ///
    /// * `a` - The state matrix $A$.
    /// * `b` - The input matrix $B$.
    /// * `c` - The output matrix $C$.
    /// * `d` - The feedthrough matrix $D$.
    /// * `time_step` - The sample period $\Delta t$, in seconds.
    ///
    /// # Returns
    ///
    /// The model.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if any entry or $\Delta t$ is NaN or $\pm\infty$, and
    /// [`ControlError::InvalidParameter`] if $\Delta t \le 0$.
    ///
    /// # Examples
    ///
    /// ```
    /// use nalgebra::Matrix1;
    /// use regulate::linear::DiscreteStateSpace;
    /// use regulate::ControlError;
    ///
    /// let plant = DiscreteStateSpace::new(Matrix1::new(1.0), Matrix1::new(1.0), Matrix1::new(1.0), Matrix1::new(0.0), 0.0);
    /// assert_eq!(plant, Err(ControlError::InvalidParameter));
    /// ```
    pub fn new(
        a: SMatrix<T, N, N>,
        b: SMatrix<T, N, M>,
        c: SMatrix<T, P, N>,
        d: SMatrix<T, P, M>,
        time_step: T,
    ) -> Result<Self, ControlError> {
        check_finite(&a)?;
        check_finite(&b)?;
        check_finite(&c)?;
        check_finite(&d)?;
        if !Real::is_finite(time_step) {
            return Err(ControlError::NonFinite);
        }
        if time_step <= T::ZERO {
            return Err(ControlError::InvalidParameter);
        }
        Ok(Self { a, b, c, d, time_step })
    }

    /// Returns the state matrix $A$.
    ///
    /// # Returns
    ///
    /// $A$.
    ///
    /// # Examples
    ///
    /// ```
    /// # use nalgebra::Matrix1;
    /// # use regulate::linear::DiscreteStateSpace;
    /// # use regulate::ControlError;
    /// let plant = DiscreteStateSpace::new(Matrix1::new(0.9), Matrix1::new(1.0), Matrix1::new(1.0), Matrix1::new(0.0), 0.1)?;
    /// assert_eq!(plant.a(), &Matrix1::new(0.9));
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn a(&self) -> &SMatrix<T, N, N> {
        &self.a
    }

    /// Returns the input matrix $B$.
    ///
    /// # Returns
    ///
    /// $B$.
    ///
    /// # Examples
    ///
    /// ```
    /// # use nalgebra::Matrix1;
    /// # use regulate::linear::DiscreteStateSpace;
    /// # use regulate::ControlError;
    /// let plant = DiscreteStateSpace::new(Matrix1::new(0.9), Matrix1::new(0.1), Matrix1::new(1.0), Matrix1::new(0.0), 0.1)?;
    /// assert_eq!(plant.b(), &Matrix1::new(0.1));
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn b(&self) -> &SMatrix<T, N, M> {
        &self.b
    }

    /// Returns the output matrix $C$.
    ///
    /// # Returns
    ///
    /// $C$.
    ///
    /// # Examples
    ///
    /// ```
    /// # use nalgebra::Matrix1;
    /// # use regulate::linear::DiscreteStateSpace;
    /// # use regulate::ControlError;
    /// let plant = DiscreteStateSpace::new(Matrix1::new(0.9), Matrix1::new(0.1), Matrix1::new(2.0), Matrix1::new(0.0), 0.1)?;
    /// assert_eq!(plant.c(), &Matrix1::new(2.0));
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn c(&self) -> &SMatrix<T, P, N> {
        &self.c
    }

    /// Returns the feedthrough matrix $D$.
    ///
    /// # Returns
    ///
    /// $D$.
    ///
    /// # Examples
    ///
    /// ```
    /// # use nalgebra::Matrix1;
    /// # use regulate::linear::DiscreteStateSpace;
    /// # use regulate::ControlError;
    /// let plant = DiscreteStateSpace::new(Matrix1::new(0.9), Matrix1::new(0.1), Matrix1::new(2.0), Matrix1::new(0.5), 0.1)?;
    /// assert_eq!(plant.d(), &Matrix1::new(0.5));
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn d(&self) -> &SMatrix<T, P, M> {
        &self.d
    }

    /// Returns the sample period $\Delta t$, in seconds.
    ///
    /// # Returns
    ///
    /// $\Delta t$.
    ///
    /// # Examples
    ///
    /// ```
    /// # use nalgebra::Matrix1;
    /// # use regulate::linear::DiscreteStateSpace;
    /// # use regulate::ControlError;
    /// let plant = DiscreteStateSpace::new(Matrix1::new(0.9), Matrix1::new(0.1), Matrix1::new(2.0), Matrix1::new(0.5), 0.1)?;
    /// assert_eq!(plant.time_step(), 0.1);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn time_step(&self) -> T {
        self.time_step
    }

    /// Returns the next state $x_{k+1} = A x_k + B u_k$.
    ///
    /// # Arguments
    ///
    /// * `state` - The state $x_k$.
    /// * `input` - The input $u_k$.
    ///
    /// # Returns
    ///
    /// $x_{k+1}$.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if an input or the result is NaN or $\pm\infty$.
    ///
    /// # Examples
    ///
    /// ```
    /// use nalgebra::{Matrix1, Vector1};
    /// use regulate::linear::DiscreteStateSpace;
    /// use regulate::ControlError;
    ///
    /// let plant = DiscreteStateSpace::new(Matrix1::new(0.5), Matrix1::new(1.0), Matrix1::new(1.0), Matrix1::new(0.0), 0.1)?;
    /// assert_eq!(plant.next_state(&Vector1::new(2.0), &Vector1::new(0.0))?, Vector1::new(1.0));
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn next_state(&self, state: &SVector<T, N>, input: &SVector<T, M>) -> Result<SVector<T, N>, ControlError> {
        let next = self.a * state + self.b * input;
        check_finite(&next)?;
        Ok(next)
    }

    /// Returns the output $y_k = C x_k + D u_k$.
    ///
    /// # Arguments
    ///
    /// * `state` - The state $x_k$.
    /// * `input` - The input $u_k$.
    ///
    /// # Returns
    ///
    /// $y_k$.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if an input or the result is NaN or $\pm\infty$.
    ///
    /// # Examples
    ///
    /// ```
    /// use nalgebra::{Matrix1, Vector1};
    /// use regulate::linear::DiscreteStateSpace;
    /// use regulate::ControlError;
    ///
    /// let plant = DiscreteStateSpace::new(Matrix1::new(0.5), Matrix1::new(1.0), Matrix1::new(3.0), Matrix1::new(1.0), 0.1)?;
    /// assert_eq!(plant.output(&Vector1::new(2.0), &Vector1::new(1.0))?, Vector1::new(7.0));
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn output(&self, state: &SVector<T, N>, input: &SVector<T, M>) -> Result<SVector<T, P>, ControlError> {
        let output = self.c * state + self.d * input;
        check_finite(&output)?;
        Ok(output)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nalgebra::{Matrix1, Matrix1x2, Matrix2, Matrix2x1, Vector1, Vector2};

    fn oscillator() -> ContinuousStateSpace<f64, 2, 1, 1> {
        // Undamped, ω = 2: ẋ1 = x2, ẋ2 = -4 x1 + u.
        ContinuousStateSpace::new(
            Matrix2::new(0.0, 1.0, -4.0, 0.0),
            Matrix2x1::new(0.0, 1.0),
            Matrix1x2::new(1.0, 0.0),
            Matrix1::new(0.0),
        )
        .unwrap()
    }

    #[test]
    fn oscillator_exponential_is_a_rotation() {
        let time_step = 0.7;
        let discrete = oscillator().discretize(time_step).unwrap();
        let (sine, cosine) = (2.0 * time_step).sin_cos();
        let expected = Matrix2::new(cosine, sine / 2.0, -2.0 * sine, cosine);
        assert!((discrete.a() - expected).abs().max() < 1e-13);
        // B_d = ∫ e^{Aτ} dτ B = [(1 - cos 2Δt)/4, sin 2Δt / 2].
        let expected_b = Matrix2x1::new((1.0 - cosine) / 4.0, sine / 2.0);
        assert!((discrete.b() - expected_b).abs().max() < 1e-13);
    }

    #[test]
    fn large_steps_use_squaring() {
        let discrete = oscillator().discretize(10.0).unwrap();
        let (sine, cosine) = 20.0_f64.sin_cos();
        assert!((discrete.a()[(0, 0)] - cosine).abs() < 1e-10);
        assert!((discrete.a()[(0, 1)] - sine / 2.0).abs() < 1e-10);
    }

    #[test]
    fn discrete_step_matches_continuous_response() {
        let discrete = oscillator().discretize(0.01).unwrap();
        let mut state = Vector2::new(1.0, 0.0);
        for _ in 0..100 {
            state = discrete.next_state(&state, &Vector1::new(0.0)).unwrap();
        }
        assert!((state[0] - 2.0_f64.cos()).abs() < 1e-12);
    }

    #[test]
    fn rejects_bad_inputs() {
        let plant = oscillator();
        assert_eq!(plant.discretize(0.0), Err(ControlError::InvalidParameter));
        assert_eq!(plant.discretize(f64::NAN), Err(ControlError::NonFinite));
        assert_eq!(plant.discretize(f64::MAX), Err(ControlError::InvalidParameter));
        let discrete = plant.discretize(0.1).unwrap();
        let nan = Vector2::new(f64::NAN, 0.0);
        assert_eq!(
            discrete.next_state(&nan, &Vector1::new(0.0)),
            Err(ControlError::NonFinite)
        );
        assert_eq!(discrete.output(&nan, &Vector1::new(0.0)), Err(ControlError::NonFinite));
        let one = Matrix1::new(1.0);
        assert_eq!(
            DiscreteStateSpace::new(one, one, one, one, f64::INFINITY),
            Err(ControlError::NonFinite)
        );
        assert_eq!(
            ContinuousStateSpace::new(one, one, one, Matrix1::new(f64::NAN)),
            Err(ControlError::NonFinite)
        );
    }

    /// Returns the DARE residual $\lVert A^\top P A - P - A^\top P B (R + B^\top P B)^{-1} B^\top P A + Q \rVert$.
    fn dare_residual<const N: usize, const M: usize>(
        a: &SMatrix<f64, N, N>,
        b: &SMatrix<f64, N, M>,
        q: &SMatrix<f64, N, N>,
        r: &SMatrix<f64, M, M>,
        p: &SMatrix<f64, N, N>,
    ) -> f64 {
        let inner = (r + b.transpose() * p * b).try_inverse().unwrap();
        let residual = a.transpose() * p * a - p - a.transpose() * p * b * inner * b.transpose() * p * a + q;
        residual.abs().max()
    }

    #[test]
    fn dare_solves_a_double_integrator() {
        let discrete = ContinuousStateSpace::new(
            Matrix2::new(0.0, 1.0, 0.0, 0.0),
            Matrix2x1::new(0.0, 1.0),
            Matrix1x2::new(1.0, 0.0),
            Matrix1::new(0.0),
        )
        .unwrap()
        .discretize(0.1)
        .unwrap();
        let q = Matrix2::new(10.0, 0.0, 0.0, 1.0);
        let r = Matrix1::new(0.5);
        let p = solve_dare(discrete.a(), discrete.b(), &q, &r).unwrap();
        assert!(dare_residual(discrete.a(), discrete.b(), &q, &r, &p) < 1e-9);
        assert!((p - p.transpose()).abs().max() <= 0.0);
        // Stabilizing: closed loop A - B K has spectral radius below 1.
        let gain = (r + discrete.b().transpose() * p * discrete.b()).try_inverse().unwrap()
            * discrete.b().transpose()
            * p
            * discrete.a();
        let closed = discrete.a() - discrete.b() * gain;
        let eigenvalues = closed.complex_eigenvalues();
        assert!(eigenvalues.iter().all(|eigenvalue| eigenvalue.norm_sqr() < 1.0));
    }

    #[test]
    fn dare_handles_unstable_open_loop() {
        let a = Matrix2::new(1.2, 0.5, 0.0, 0.9);
        let b = Matrix2::new(1.0, 0.0, 0.3, 1.0);
        let q = Matrix2::identity();
        let r = Matrix2::new(2.0, 0.1, 0.1, 1.0);
        let p = solve_dare(&a, &b, &q, &r).unwrap();
        assert!(dare_residual(&a, &b, &q, &r, &p) < 1e-9);
    }

    #[test]
    fn dare_rejects_bad_weights_and_unstabilizable_plants() {
        let one = Matrix1::new(1.0);
        assert_eq!(
            solve_dare(&one, &one, &one, &Matrix1::new(-1.0)),
            Err(ControlError::InvalidParameter)
        );
        assert_eq!(
            solve_dare(&one, &one, &Matrix1::new(f64::NAN), &one),
            Err(ControlError::NonFinite)
        );
        let asymmetric = Matrix2::new(1.0, 2.0, 0.0, 1.0);
        let b = Matrix2x1::new(0.0, 1.0);
        assert_eq!(
            solve_dare(&Matrix2::identity(), &b, &asymmetric, &one),
            Err(ControlError::InvalidParameter)
        );
        // An unstable mode that B cannot reach: no stabilizing solution.
        let a = Matrix2::new(2.0, 0.0, 0.0, 0.5);
        let unreachable = Matrix2x1::new(0.0, 1.0);
        assert_eq!(
            solve_dare(&a, &unreachable, &Matrix2::identity(), &one),
            Err(ControlError::NotConverged)
        );
    }

    #[test]
    fn works_with_f32() {
        let lag = ContinuousStateSpace::new(
            Matrix1::new(-2.0_f32),
            Matrix1::new(1.0),
            Matrix1::new(1.0),
            Matrix1::new(0.0),
        )
        .unwrap();
        let discrete = lag.discretize(0.1).unwrap();
        assert!((discrete.a()[0] - (-0.2_f32).exp()).abs() < 1e-6);
        assert_eq!(discrete.time_step(), 0.1);
    }
}
