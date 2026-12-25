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

use nalgebra::{Cholesky, Complex, RealField, SMatrix, SVector};

use crate::plants::Plant;
use crate::{ControlError, Controller, OutputLimits, Real};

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

/// Returns $X^{-1}$, or `None` if $X$ is singular to working precision.
///
/// An exactly singular matrix that rounding has touched still has a tiny determinant, and so an
/// inverse with huge entries that cancel: about $1 / \epsilon$ in $\max_i (\lvert X^{-1} \rvert
/// \lvert X \rvert)_{ii}$, which does not depend on how the columns of $X$ are scaled.
pub(crate) fn regular_inverse<T: Real + RealField, const N: usize>(
    matrix: &SMatrix<T, N, N>,
) -> Option<SMatrix<T, N, N>> {
    // A computed matrix can overflow, and its "inverse" can then be finite and wrong.
    check_finite(matrix).ok()?;
    let inverse = matrix.try_inverse()?;
    let two = T::ONE + T::ONE;
    let ten = two * two * two + two;
    let largest_cancellation = T::ONE / (ten * ten * T::default_epsilon());
    // Compared entry by entry, because a maximum would skip over a NaN.
    let well_conditioned = (inverse.abs() * matrix.abs())
        .diagonal()
        .iter()
        .all(|&cancellation| cancellation <= largest_cancellation);
    (check_finite(&inverse).is_ok() && well_conditioned).then_some(inverse)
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
pub(crate) fn check_symmetric<T: Real + RealField, const N: usize>(
    matrix: &SMatrix<T, N, N>,
) -> Result<(), ControlError> {
    let peak = matrix.amax();
    if peak == T::ZERO {
        return Ok(());
    }
    // Both sides are divided by the largest entry, or the row sums could overflow to infinity,
    // which would accept any asymmetry.
    let scaled = matrix.unscale(peak);
    let asymmetry = infinity_norm(&(scaled - scaled.transpose()));
    let tolerance = T::default_epsilon() * (T::ONE + T::ONE) * (T::ONE + T::ONE) * infinity_norm(&scaled);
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
///   which happens when no stabilizing solution exists. It also happens when an unstable mode of
///   $A$ carries no weight in $Q$: the iteration cannot find the stabilizing solution then.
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
    structured_doubling(*a, b * input_cost_inverse * b.transpose(), *state_cost)
}

/// The square-matrix operations the structured doubling algorithm needs, so one iteration runs
/// on an $N \times N$ matrix and on an $(N + P) \times (N + P)$ matrix stored as [`Augmented`]
/// blocks.
trait DoublingMatrix<T: Real + RealField>: Copy {
    /// Returns the identity.
    fn identity() -> Self;
    /// Returns `self + other`.
    fn plus(&self, other: &Self) -> Self;
    /// Returns `self * other`.
    fn times(&self, other: &Self) -> Self;
    /// Returns `self * scale`.
    fn scaled(&self, scale: T) -> Self;
    /// Returns the transpose.
    fn transposed(&self) -> Self;
    /// Returns the inverse, or `None` if the matrix is singular.
    fn inverted(&self) -> Option<Self>;
    /// Returns the induced infinity norm, the largest absolute row sum.
    fn row_sum_norm(&self) -> T;
    /// Returns `true` if every entry is finite.
    fn all_finite(&self) -> bool;
    /// Returns `true` if every diagonal entry is within rounding of the one in `previous`.
    fn diagonal_settled(&self, previous: &Self) -> bool;
}

impl<T: Real + RealField, const N: usize> DoublingMatrix<T> for SMatrix<T, N, N> {
    fn identity() -> Self {
        Self::identity()
    }
    fn plus(&self, other: &Self) -> Self {
        self + other
    }
    fn times(&self, other: &Self) -> Self {
        self * other
    }
    fn scaled(&self, scale: T) -> Self {
        self * scale
    }
    fn transposed(&self) -> Self {
        self.transpose()
    }
    fn inverted(&self) -> Option<Self> {
        self.try_inverse()
    }
    fn row_sum_norm(&self) -> T {
        infinity_norm(self)
    }
    fn all_finite(&self) -> bool {
        check_finite(self).is_ok()
    }
    fn diagonal_settled(&self, previous: &Self) -> bool {
        self.diagonal()
            .iter()
            .zip(previous.diagonal().iter())
            .all(|(entry, before)| Real::abs(*entry - *before) <= T::default_epsilon() * Real::abs(*entry))
    }
}

/// Runs the structured doubling algorithm from $A_0 = A$, $G_0 = B R^{-1} B^\top$, $H_0 = Q$
/// (see [`solve_dare`]) and returns the symmetrized limit of $H_k$.
fn structured_doubling<T: Real + RealField, S: DoublingMatrix<T>>(
    transition: S,
    gramian: S,
    state_cost: S,
) -> Result<S, ControlError> {
    let (mut transition, mut gramian, mut solution) = (transition, gramian, state_cost);
    for _ in 0..MAX_DOUBLING_STEPS {
        let coupling = S::identity()
            .plus(&gramian.times(&solution))
            .inverted()
            .ok_or(ControlError::NotConverged)?;
        let next_solution = solution.plus(
            &transition
                .transposed()
                .times(&solution)
                .times(&coupling)
                .times(&transition),
        );
        gramian = gramian.plus(
            &transition
                .times(&coupling)
                .times(&gramian)
                .times(&transition.transposed()),
        );
        transition = transition.times(&coupling).times(&transition);
        if !next_solution.all_finite() {
            return Err(ControlError::NotConverged);
        }
        // The change is positive semidefinite, so its diagonal bounds the rest of it. Each entry is
        // compared with itself, because states in other units have solutions of other sizes.
        let settled = next_solution.diagonal_settled(&solution);
        solution = next_solution;
        // A_k is the closed loop raised to the power 2^k, so it dies out only for the
        // stabilizing solution. H_k alone can settle at another one, such as P = 0 when Q = 0.
        if settled && Real::is_finite(solution.row_sum_norm()) && transition.row_sum_norm() <= T::HALF {
            // Halved before adding, so that a large solution does not overflow.
            let symmetric = solution.scaled(T::HALF).plus(&solution.transposed().scaled(T::HALF));
            return Ok(symmetric);
        }
    }
    Err(ControlError::NotConverged)
}

/// A square matrix of size $N + P$, stored as four static blocks because stable Rust cannot
/// write $N + P$ in a type:
///
/// ```math
/// X = \begin{bmatrix} X_{11} & X_{12} \\ X_{21} & X_{22} \end{bmatrix},
/// \qquad X_{11} \in \mathbb{R}^{N \times N},\ X_{22} \in \mathbb{R}^{P \times P}
/// ```
///
/// It is the LQI augmented state's matrix type, for the structured doubling algorithm, and the
/// matrix of the equilibrium equations in [`DiscreteStateSpace::reference_gains`].
#[derive(Debug, Clone, Copy, PartialEq)]
struct Augmented<T: Real + RealField, const N: usize, const P: usize> {
    /// $X_{11}$, $N \times N$.
    top_left: SMatrix<T, N, N>,
    /// $X_{12}$, $N \times P$.
    top_right: SMatrix<T, N, P>,
    /// $X_{21}$, $P \times N$.
    bottom_left: SMatrix<T, P, N>,
    /// $X_{22}$, $P \times P$.
    bottom_right: SMatrix<T, P, P>,
}

impl<T: Real + RealField, const N: usize, const P: usize> Augmented<T, N, P> {
    /// Returns $\operatorname{diag}(X_{11}, X_{22})$.
    fn block_diagonal(top_left: SMatrix<T, N, N>, bottom_right: SMatrix<T, P, P>) -> Self {
        Self {
            top_left,
            top_right: SMatrix::zeros(),
            bottom_left: SMatrix::zeros(),
            bottom_right,
        }
    }

    /// Returns the block product $X Y$.
    fn product(&self, other: &Self) -> Self {
        Self {
            top_left: self.top_left * other.top_left + self.top_right * other.bottom_left,
            top_right: self.top_left * other.top_right + self.top_right * other.bottom_right,
            bottom_left: self.bottom_left * other.top_left + self.bottom_right * other.bottom_left,
            bottom_right: self.bottom_left * other.top_right + self.bottom_right * other.bottom_right,
        }
    }

    /// Returns entry $(i, j)$ of the full matrix, or zero outside it.
    fn entry(&self, row: usize, column: usize) -> T {
        let entry = match (row.checked_sub(N), column.checked_sub(N)) {
            (None, None) => self.top_left.get((row, column)),
            (None, Some(block_column)) => self.top_right.get((row, block_column)),
            (Some(block_row), None) => self.bottom_left.get((block_row, column)),
            (Some(block_row), Some(block_column)) => self.bottom_right.get((block_row, block_column)),
        };
        entry.copied().unwrap_or(T::ZERO)
    }

    /// Sets entry $(i, j)$ of the full matrix; does nothing outside it.
    fn set_entry(&mut self, row: usize, column: usize, value: T) {
        let entry = match (row.checked_sub(N), column.checked_sub(N)) {
            (None, None) => self.top_left.get_mut((row, column)),
            (None, Some(block_column)) => self.top_right.get_mut((row, block_column)),
            (Some(block_row), None) => self.bottom_left.get_mut((block_row, column)),
            (Some(block_row), Some(block_column)) => self.bottom_right.get_mut((block_row, block_column)),
        };
        if let Some(entry) = entry {
            *entry = value;
        }
    }

    /// Replaces row $i$ with $x_i - f x_k$ over the full matrix of width `size`.
    fn subtract_scaled_row(&mut self, target: usize, source: usize, factor: T, size: usize) {
        for column in 0..size {
            let value = self.entry(target, column) - factor * self.entry(source, column);
            self.set_entry(target, column, value);
        }
    }

    /// Returns how much the terms of $X^{-1} X$ cancel, $\max_i (\lvert X^{-1} \rvert \lvert X
    /// \rvert)_{ii}$. It is at least one, large when $X$ is nearly singular, and does not depend on
    /// how the rows and columns are scaled.
    fn cancellation(&self, inverse: &Self) -> T {
        let state_block =
            inverse.top_left.abs() * self.top_left.abs() + inverse.top_right.abs() * self.bottom_left.abs();
        let output_block =
            inverse.bottom_left.abs() * self.top_right.abs() + inverse.bottom_right.abs() * self.bottom_right.abs();
        let state_worst = state_block.diagonal().iter().copied().fold(T::ZERO, Real::max);
        output_block.diagonal().iter().copied().fold(state_worst, Real::max)
    }

    /// Returns $X^{-1}$ by Gauss-Jordan elimination with partial pivoting, or `None` if $X$ is
    /// singular.
    fn inverse(&self) -> Option<Self> {
        let size = N.checked_add(P)?;
        let mut reduced = *self;
        let mut inverse = Self::block_diagonal(SMatrix::identity(), SMatrix::identity());
        for pivot in 0..size {
            let pivot_row = (pivot..size).fold(pivot, |best, row| {
                if Real::abs(reduced.entry(row, pivot)) > Real::abs(reduced.entry(best, pivot)) {
                    row
                } else {
                    best
                }
            });
            let pivot_value = reduced.entry(pivot_row, pivot);
            if pivot_value == T::ZERO || !Real::is_finite(pivot_value) {
                return None;
            }
            for column in 0..size {
                for matrix in [&mut reduced, &mut inverse] {
                    let (upper, lower) = (matrix.entry(pivot, column), matrix.entry(pivot_row, column));
                    // Swap rows `pivot` and `pivot_row` and scale the pivot to one; written in
                    // this order so it also holds when the two rows are the same.
                    matrix.set_entry(pivot_row, column, upper);
                    matrix.set_entry(pivot, column, lower / pivot_value);
                }
            }
            for row in (0..size).filter(|row| *row != pivot) {
                let factor = reduced.entry(row, pivot);
                if factor != T::ZERO {
                    reduced.subtract_scaled_row(row, pivot, factor, size);
                    inverse.subtract_scaled_row(row, pivot, factor, size);
                }
            }
        }
        Some(inverse)
    }
}

impl<T: Real + RealField, const N: usize, const P: usize> DoublingMatrix<T> for Augmented<T, N, P> {
    fn identity() -> Self {
        Self::block_diagonal(SMatrix::identity(), SMatrix::identity())
    }
    fn plus(&self, other: &Self) -> Self {
        Self {
            top_left: self.top_left + other.top_left,
            top_right: self.top_right + other.top_right,
            bottom_left: self.bottom_left + other.bottom_left,
            bottom_right: self.bottom_right + other.bottom_right,
        }
    }
    fn times(&self, other: &Self) -> Self {
        self.product(other)
    }
    fn scaled(&self, scale: T) -> Self {
        Self {
            top_left: self.top_left * scale,
            top_right: self.top_right * scale,
            bottom_left: self.bottom_left * scale,
            bottom_right: self.bottom_right * scale,
        }
    }
    fn transposed(&self) -> Self {
        Self {
            top_left: self.top_left.transpose(),
            top_right: self.bottom_left.transpose(),
            bottom_left: self.top_right.transpose(),
            bottom_right: self.bottom_right.transpose(),
        }
    }
    fn inverted(&self) -> Option<Self> {
        self.inverse()
    }
    fn row_sum_norm(&self) -> T {
        let absolute_sum = |sum: T, entry: &T| sum + Real::abs(*entry);
        let top = self
            .top_left
            .row_iter()
            .zip(self.top_right.row_iter())
            .map(|(left, right)| right.iter().fold(left.iter().fold(T::ZERO, absolute_sum), absolute_sum));
        let bottom = self
            .bottom_left
            .row_iter()
            .zip(self.bottom_right.row_iter())
            .map(|(left, right)| right.iter().fold(left.iter().fold(T::ZERO, absolute_sum), absolute_sum));
        top.chain(bottom).fold(T::ZERO, Real::max)
    }
    fn all_finite(&self) -> bool {
        check_finite(&self.top_left).is_ok()
            && check_finite(&self.top_right).is_ok()
            && check_finite(&self.bottom_left).is_ok()
            && check_finite(&self.bottom_right).is_ok()
    }
    fn diagonal_settled(&self, previous: &Self) -> bool {
        self.top_left.diagonal_settled(&previous.top_left) && self.bottom_right.diagonal_settled(&previous.bottom_right)
    }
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

/// The model as a [`Plant`], to simulate a design between its controller's updates.
///
/// [`Plant`] has no direct term from the input to the output, so its output here is $y = C x$. For
/// a model with $D \ne 0$, add $D u$ to it.
impl<T: Real + RealField, const N: usize, const M: usize, const P: usize> Plant<T>
    for ContinuousStateSpace<T, N, M, P>
{
    type State = SVector<T, N>;
    type Input = SVector<T, M>;
    type Output = SVector<T, P>;

    fn derivative(&self, state: &SVector<T, N>, input: &SVector<T, M>) -> SVector<T, N> {
        self.a * state + self.b * input
    }

    fn output(&self, state: &SVector<T, N>) -> SVector<T, P> {
        self.c * state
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

impl<T: Real + RealField, const N: usize, const M: usize> DiscreteStateSpace<T, N, M, M> {
    /// Solves for the gains that turn an output setpoint into the state and input that hold it.
    ///
    /// At an equilibrium the state stays put and the output is the setpoint, $x_r = A x_r + B u_r$
    /// and $y_r = C x_r + D u_r$. Both $x_r = N_x y_r$ and $u_r = N_u y_r$ are linear in $y_r$, with
    ///
    /// ```math
    /// \begin{bmatrix} N_x \\ N_u \end{bmatrix} =
    /// \begin{bmatrix} A - I & B \\ C & D \end{bmatrix}^{-1}
    /// \begin{bmatrix} 0 \\ I \end{bmatrix}
    /// ```
    ///
    /// The plant needs as many outputs as inputs. With more outputs no input holds an arbitrary
    /// setpoint, and with fewer there is no single answer.
    ///
    /// # Returns
    ///
    /// The gains $N_x$ and $N_u$.
    ///
    /// # Errors
    ///
    /// [`ControlError::InvalidParameter`] if the plant cannot hold every output setpoint: it has a
    /// zero at $z = 1$, as when the output is the velocity of a mass on a spring.
    /// Compute the gains in `f64`: at a fast sample rate $A - I$ is small, and in `f32` rounding can
    /// hide such a zero.
    ///
    /// # Examples
    ///
    /// Holding a 4 N/m spring at 1 m takes 4 N:
    ///
    /// ```
    /// use nalgebra::{Matrix1, Matrix1x2, Matrix2, Vector1, Vector2};
    /// use regulate::linear::ContinuousStateSpace;
    /// use regulate::ControlError;
    ///
    /// let spring = Matrix2::new(0.0, 1.0, -4.0, -0.5);
    /// let position = Matrix1x2::new(1.0, 0.0);
    /// let model = ContinuousStateSpace::new(spring, Vector2::new(0.0, 1.0), position, Matrix1::new(0.0))?;
    /// let reference_gains = model.discretize(0.01)?.reference_gains()?;
    /// let (state, input) = reference_gains.equilibrium(&Vector1::new(1.0));
    /// assert!((state - Vector2::new(1.0, 0.0)).norm() < 1e-9);
    /// assert!((input - Vector1::new(4.0)).norm() < 1e-9);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn reference_gains(&self) -> Result<ReferenceGains<T, N, M>, ControlError> {
        let equilibrium = Augmented {
            top_left: self.a - SMatrix::identity(),
            top_right: self.b,
            bottom_left: self.c,
            bottom_right: self.d,
        };
        let inverse = equilibrium.inverse().ok_or(ControlError::InvalidParameter)?;
        // Rounding can leave a singular matrix a tiny pivot, and so an inverse with huge entries
        // that cancel: well over 1e8 in f64, against about 1 for a plant that can hold its output.
        let two = T::ONE + T::ONE;
        let ten = two * two * two + two;
        let largest_cancellation = T::ONE / (ten * Real::sqrt(T::default_epsilon()));
        if !inverse.all_finite() || equilibrium.cancellation(&inverse) > largest_cancellation {
            return Err(ControlError::InvalidParameter);
        }
        Ok(ReferenceGains {
            state: inverse.top_right,
            input: inverse.bottom_right,
        })
    }
}

/// The gains $N_x$ and $N_u$ from an output setpoint to the equilibrium that holds it.
///
/// [`DiscreteStateSpace::reference_gains`] computes them once from a model. Each step,
/// [`equilibrium`](Self::equilibrium) then gives [`StateFeedback::update_with_feedforward`] its
/// setpoint and feedforward.
///
/// # Examples
///
/// ```
/// use nalgebra::{Matrix1, Vector1};
/// use regulate::linear::DiscreteStateSpace;
/// use regulate::ControlError;
///
/// // A lag with a DC gain of 2 needs half the setpoint as its input.
/// let lag = DiscreteStateSpace::new(Matrix1::new(0.5), Matrix1::new(1.0), Matrix1::new(1.0), Matrix1::new(0.0), 0.1)?;
/// let reference_gains = lag.reference_gains()?;
/// assert_eq!(reference_gains.state, Matrix1::new(1.0));
/// assert_eq!(reference_gains.input, Matrix1::new(0.5));
/// # Ok::<(), ControlError>(())
/// ```
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ReferenceGains<T: Real + RealField, const N: usize, const M: usize> {
    /// The gain $N_x$ from the output setpoint to the state.
    pub state: SMatrix<T, N, M>,
    /// The gain $N_u$ from the output setpoint to the input.
    pub input: SMatrix<T, M, M>,
}

impl<T: Real + RealField, const N: usize, const M: usize> ReferenceGains<T, N, M> {
    /// Returns the state $x_r = N_x y_r$ and input $u_r = N_u y_r$ that hold an output setpoint.
    ///
    /// # Arguments
    ///
    /// * `output_setpoint` - The output setpoint $y_r$.
    ///
    /// # Returns
    ///
    /// The pair $(x_r, u_r)$. It is not checked: the controller it is passed to rejects a NaN or
    /// $\pm\infty$.
    ///
    /// # Examples
    ///
    /// ```
    /// use nalgebra::{Matrix1, Vector1};
    /// use regulate::linear::ReferenceGains;
    ///
    /// let reference_gains = ReferenceGains { state: Matrix1::new(1.0), input: Matrix1::new(0.5) };
    /// let (state, input) = reference_gains.equilibrium(&Vector1::new(4.0));
    /// assert_eq!((state[0], input[0]), (4.0, 2.0));
    /// ```
    pub fn equilibrium(&self, output_setpoint: &SVector<T, M>) -> (SVector<T, N>, SVector<T, M>) {
        (self.state * output_setpoint, self.input * output_setpoint)
    }
}

/// Computes the discrete LQR gain $K$ for $u_k = -K x_k$.
///
/// Minimizes $\sum_k x_k^\top Q x_k + u_k^\top R u_k$ subject to $x_{k+1} = A x_k + B u_k$:
///
/// ```math
/// K = (R + B^\top P B)^{-1} B^\top P A
/// ```
///
/// where $P$ is the stabilizing solution of the Riccati equation (see [`solve_dare`]).
///
/// # Arguments
///
/// * `a` - The discrete state matrix $A$.
/// * `b` - The discrete input matrix $B$.
/// * `state_cost` - The state weight $Q$, symmetric positive semidefinite.
/// * `input_cost` - The input weight $R$, symmetric positive definite.
///
/// # Returns
///
/// The $M \times N$ gain $K$.
///
/// # Errors
///
/// The errors of [`solve_dare`]: [`ControlError::NonFinite`], [`ControlError::InvalidParameter`]
/// or [`ControlError::NotConverged`].
///
/// # Examples
///
/// For $a = b = q = r = 1$, $p$ is the golden ratio $\varphi$ and $k = \varphi / (1 + \varphi)$:
///
/// ```
/// use nalgebra::Matrix1;
/// use regulate::linear::lqr_gain;
/// use regulate::ControlError;
///
/// let one = Matrix1::new(1.0_f64);
/// let gain = lqr_gain(&one, &one, &one, &one)?;
/// let golden = (1.0 + 5.0_f64.sqrt()) / 2.0;
/// assert!((gain[0] - golden / (1.0 + golden)).abs() < 1e-12);
/// # Ok::<(), ControlError>(())
/// ```
pub fn lqr_gain<T: Real + RealField, const N: usize, const M: usize>(
    a: &SMatrix<T, N, N>,
    b: &SMatrix<T, N, M>,
    state_cost: &SMatrix<T, N, N>,
    input_cost: &SMatrix<T, M, M>,
) -> Result<SMatrix<T, M, N>, ControlError> {
    let solution = solve_dare(a, b, state_cost, input_cost)?;
    let input_term = input_cost + b.transpose() * solution * b;
    let inverse = Cholesky::new(input_term).ok_or(ControlError::NotConverged)?.inverse();
    let gain = inverse * b.transpose() * solution * a;
    check_finite(&gain)?;
    Ok(gain)
}

/// Places the closed-loop poles of a single-input plant with Ackermann's formula.
///
/// Returns the gain $K$ for $u_k = -K x_k$ such that $A - B K$ has the requested poles:
///
/// ```math
/// K = \begin{bmatrix} 0 & \cdots & 0 & 1 \end{bmatrix}
///     \begin{bmatrix} B & A B & \cdots & A^{N-1} B \end{bmatrix}^{-1} \varphi(A),
/// \qquad \varphi(A) = \prod_{i=1}^{N} (A - p_i I)
/// ```
///
/// Complex poles must come in conjugate pairs so that $\varphi(A)$, and so $K$, is real. The
/// formula is exact but ill-conditioned for large $N$ or nearly uncontrollable plants; prefer
/// [`lqr_gain`] there. Multi-input placement is not provided.
///
/// # Arguments
///
/// * `a` - The state matrix $A$ (discrete or continuous; the poles are in the same domain).
/// * `b` - The input column $B$.
/// * `poles` - The $N$ desired closed-loop poles $p_i$.
///
/// # Returns
///
/// The $1 \times N$ gain $K$.
///
/// # Errors
///
/// - [`ControlError::NonFinite`] if an entry is NaN or $\pm\infty$.
/// - [`ControlError::InvalidParameter`] if $(A, B)$ is uncontrollable or the poles are not
///   closed under conjugation.
///
/// # Examples
///
/// Place both poles of a discrete double integrator at $z = 0.5$:
///
/// ```
/// use nalgebra::{Complex, Matrix2, Vector2};
/// use regulate::linear::ackermann_gain;
/// use regulate::ControlError;
///
/// let a = Matrix2::new(1.0, 0.1, 0.0, 1.0);
/// let b = Vector2::new(0.005, 0.1);
/// let pole = Complex::new(0.5, 0.0);
/// let gain = ackermann_gain(&a, &b, &[pole, pole])?;
/// let closed_loop = a - b * gain;
/// // Characteristic polynomial (z - 0.5)^2: trace 1, determinant 0.25.
/// assert!((closed_loop.trace() - 1.0_f64).abs() < 1e-9);
/// assert!((closed_loop.determinant() - 0.25_f64).abs() < 1e-9);
/// # Ok::<(), ControlError>(())
/// ```
pub fn ackermann_gain<T: Real + RealField, const N: usize>(
    a: &SMatrix<T, N, N>,
    b: &SVector<T, N>,
    poles: &[Complex<T>; N],
) -> Result<SMatrix<T, 1, N>, ControlError> {
    check_finite(a)?;
    check_finite(b)?;
    if poles
        .iter()
        .any(|pole| !(Real::is_finite(pole.re) && Real::is_finite(pole.im)))
    {
        return Err(ControlError::NonFinite);
    }
    check_conjugate_pairs(poles)?;
    let polynomial = desired_polynomial(a, poles);
    let mut last_row = SVector::<T, N>::zeros();
    if let Some(last) = last_row.as_mut_slice().last_mut() {
        *last = T::ONE;
    }
    let inverse = regular_inverse(&controllability(a, b)).ok_or(ControlError::InvalidParameter)?;
    let gain = last_row.transpose() * inverse * polynomial;
    check_finite(&gain).map_err(|_| ControlError::InvalidParameter)?;
    Ok(gain)
}

/// Returns `Ok(())` if every pole that is not real has its own conjugate among the others, to
/// within rounding of the pole's magnitude.
fn check_conjugate_pairs<T: Real + RealField, const N: usize>(poles: &[Complex<T>; N]) -> Result<(), ControlError> {
    let two = T::ONE + T::ONE;
    let sixteen = two * two * two * two;
    let mut paired = [false; N];
    for (index, pole) in poles.iter().enumerate() {
        // The larger part, not the modulus: `hypot` overflows for a pole near the largest number.
        let tolerance = sixteen * T::default_epsilon() * Real::max(Real::abs(pole.re), Real::abs(pole.im));
        if paired.get(index) == Some(&true) || Real::abs(pole.im) <= tolerance {
            continue;
        }
        let (_, partner) = poles
            .iter()
            .zip(paired.iter_mut())
            .skip(index.saturating_add(1))
            .find(|(other, taken)| !**taken && (other.re - pole.re).hypot(other.im + pole.im) <= tolerance)
            .ok_or(ControlError::InvalidParameter)?;
        *partner = true;
    }
    Ok(())
}

/// Returns the real matrix $\varphi(A) = \prod_i (A - p_i I)$, for poles closed under conjugation.
fn desired_polynomial<T: Real + RealField, const N: usize>(
    a: &SMatrix<T, N, N>,
    poles: &[Complex<T>; N],
) -> SMatrix<T, N, N> {
    let complex_a: SMatrix<Complex<T>, N, N> = a.map(|entry| Complex::new(entry, T::ZERO));
    let identity = SMatrix::<Complex<T>, N, N>::identity();
    let product = poles
        .iter()
        .fold(identity, |product, pole| product * (complex_a - identity * *pole));
    product.map(|entry| entry.re)
}

/// Returns the controllability matrix $\begin{bmatrix} B & A B & \cdots & A^{N-1} B \end{bmatrix}$.
fn controllability<T: Real + RealField, const N: usize>(a: &SMatrix<T, N, N>, b: &SVector<T, N>) -> SMatrix<T, N, N> {
    let mut matrix = SMatrix::<T, N, N>::zeros();
    let mut column = *b;
    for mut target in matrix.column_iter_mut() {
        target.copy_from(&column);
        column = a * column;
    }
    matrix
}

/// Returns [`ControlError::InvalidParameter`] unless `time_step` is positive and finite.
fn check_time_step<T: Real>(time_step: T) -> Result<(), ControlError> {
    if !time_step.is_finite() {
        return Err(ControlError::NonFinite);
    }
    if time_step > T::ZERO {
        Ok(())
    } else {
        Err(ControlError::InvalidParameter)
    }
}

/// Clamps each channel of `command` to its limits; returns whether any channel was clamped.
fn saturate<T: Real + RealField, const M: usize>(command: &mut SVector<T, M>, limits: &[OutputLimits<T>; M]) -> bool {
    let mut saturated = false;
    for (channel, channel_limits) in command.iter_mut().zip(limits.iter()) {
        let clamped = channel_limits.clamp(*channel);
        saturated |= clamped != *channel;
        *channel = clamped;
    }
    saturated
}

/// Full-state feedback $u_k = \operatorname{sat}\left(-K (x_k - x_{r,k})\right)$.
///
/// Stateless: the gain $K$ comes from [`lqr_gain`], pole placement or by hand, and is assumed to
/// have been designed at the sample period the controller is run at. Each input channel has its
/// own [`OutputLimits`].
///
/// This holds $x_r$ only if the plant rests there with no input. For other setpoints use
/// [`update_with_feedforward`](Self::update_with_feedforward).
///
/// # Examples
///
/// ```
/// use nalgebra::{Matrix1, Matrix1x2, Vector1, Vector2};
/// use regulate::linear::StateFeedback;
/// use regulate::{ControlError, Controller, OutputLimits};
///
/// let mut controller = StateFeedback::new(Matrix1x2::new(2.0, 1.0), [OutputLimits::symmetric(1.0)?])?;
/// let command = controller.update(&Vector2::new(0.0, 0.0), &Vector2::new(0.1, 0.2), 0.01)?;
/// assert!((command - Vector1::new(-0.4)).abs().max() < 1e-12);
/// # Ok::<(), ControlError>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StateFeedback<T: Real + RealField, const N: usize, const M: usize> {
    gain: SMatrix<T, M, N>,
    limits: [OutputLimits<T>; M],
}

impl<T: Real + RealField, const N: usize, const M: usize> StateFeedback<T, N, M> {
    /// Creates full-state feedback from a gain and per-channel limits.
    ///
    /// # Arguments
    ///
    /// * `gain` - The $M \times N$ gain $K$.
    /// * `limits` - The limits of each of the $M$ input channels.
    ///
    /// # Returns
    ///
    /// The controller.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if an entry of `gain` is NaN or $\pm\infty$.
    ///
    /// # Examples
    ///
    /// ```
    /// use nalgebra::Matrix1;
    /// use regulate::linear::StateFeedback;
    /// use regulate::{ControlError, OutputLimits};
    ///
    /// let limits = [OutputLimits::symmetric(1.0)?];
    /// assert_eq!(StateFeedback::new(Matrix1::new(f64::NAN), limits), Err(ControlError::NonFinite));
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn new(gain: SMatrix<T, M, N>, limits: [OutputLimits<T>; M]) -> Result<Self, ControlError> {
        check_finite(&gain)?;
        Ok(Self { gain, limits })
    }

    /// Returns the gain $K$.
    ///
    /// # Returns
    ///
    /// $K$.
    ///
    /// # Examples
    ///
    /// ```
    /// # use nalgebra::Matrix1;
    /// # use regulate::linear::StateFeedback;
    /// # use regulate::{ControlError, OutputLimits};
    /// let controller = StateFeedback::new(Matrix1::new(3.0), [OutputLimits::symmetric(1.0)?])?;
    /// assert_eq!(controller.gain(), &Matrix1::new(3.0));
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn gain(&self) -> &SMatrix<T, M, N> {
        &self.gain
    }

    /// Returns the limits of each input channel.
    ///
    /// # Returns
    ///
    /// The $M$ limits.
    ///
    /// # Examples
    ///
    /// ```
    /// # use nalgebra::Matrix1;
    /// # use regulate::linear::StateFeedback;
    /// # use regulate::{ControlError, OutputLimits};
    /// let controller = StateFeedback::new(Matrix1::new(3.0), [OutputLimits::symmetric(2.0)?])?;
    /// assert!(controller.limits().iter().all(|limits| limits.upper() == 2.0));
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn limits(&self) -> &[OutputLimits<T>; M] {
        &self.limits
    }

    /// Computes the law with a feedforward term added before saturation.
    ///
    /// ```math
    /// u_k = \operatorname{sat}\left(u_{r,k} - K (x_k - x_{r,k})\right)
    /// ```
    ///
    /// The feedback alone holds $x_r$ only if the plant rests there with no input. For any other
    /// setpoint, pass the input that holds it: [`ReferenceGains::equilibrium`] gives $x_r$ and $u_r$
    /// for an output setpoint. [`update`](Controller::update) is this method with $u_r = 0$.
    ///
    /// The feedforward is as good as the model it comes from. Use [`Lqi`] to remove the error that a
    /// wrong model or a constant disturbance leaves.
    ///
    /// # Arguments
    ///
    /// * `setpoint` - The reference state $x_r$.
    /// * `measurement` - The measured state $x$.
    /// * `feedforward` - The feedforward input $u_r$.
    /// * `time_step` - The sample period, in seconds; only checked, since $K$ is fixed.
    ///
    /// # Returns
    ///
    /// The saturated command $u_k$.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if an input is NaN or $\pm\infty$ or the command would be, and
    /// [`ControlError::InvalidParameter`] if `time_step` is not positive.
    ///
    /// # Examples
    ///
    /// ```
    /// use nalgebra::{Matrix1, Vector1};
    /// use regulate::linear::StateFeedback;
    /// use regulate::{ControlError, OutputLimits};
    ///
    /// let mut controller = StateFeedback::new(Matrix1::new(2.0), [OutputLimits::symmetric(5.0)?])?;
    /// let (setpoint, state) = (Vector1::new(1.0), Vector1::new(0.5));
    /// let command = controller.update_with_feedforward(&setpoint, &state, &Vector1::new(3.0), 0.01)?;
    /// assert_eq!(command, Vector1::new(4.0));
    /// let command = controller.update_with_feedforward(&setpoint, &state, &Vector1::new(9.0), 0.01)?;
    /// assert_eq!(command, Vector1::new(5.0)); // saturated
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn update_with_feedforward(
        &mut self,
        setpoint: &SVector<T, N>,
        measurement: &SVector<T, N>,
        feedforward: &SVector<T, M>,
        time_step: T,
    ) -> Result<SVector<T, M>, ControlError> {
        check_time_step(time_step)?;
        check_finite(setpoint)?;
        check_finite(measurement)?;
        check_finite(feedforward)?;
        let mut command = feedforward - self.gain * (measurement - setpoint);
        // Checked before clamping, which would turn a NaN into a limit.
        check_finite(&command)?;
        saturate(&mut command, &self.limits);
        Ok(command)
    }
}

impl<T: Real + RealField, const N: usize, const M: usize> Controller for StateFeedback<T, N, M> {
    type Scalar = T;
    type Setpoint = SVector<T, N>;
    type Measurement = SVector<T, N>;
    type Output = SVector<T, M>;

    /// Computes $u_k = \operatorname{sat}\left(-K (x_k - x_{r,k})\right)$.
    ///
    /// # Arguments
    ///
    /// * `setpoint` - The reference state $x_r$.
    /// * `measurement` - The measured state $x$.
    /// * `time_step` - The sample period, in seconds; only checked, since $K$ is fixed.
    ///
    /// # Returns
    ///
    /// The saturated command $u_k$.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if an input is NaN or $\pm\infty$ or the command would be, and
    /// [`ControlError::InvalidParameter`] if `time_step` is not positive.
    ///
    /// # Examples
    ///
    /// ```
    /// # use nalgebra::{Matrix1, Vector1};
    /// # use regulate::linear::StateFeedback;
    /// # use regulate::{ControlError, Controller, OutputLimits};
    /// let mut controller = StateFeedback::new(Matrix1::new(10.0), [OutputLimits::symmetric(1.0)?])?;
    /// assert_eq!(controller.update(&Vector1::new(0.0), &Vector1::new(1.0), 0.01)?, Vector1::new(-1.0));
    /// # Ok::<(), ControlError>(())
    /// ```
    fn update(
        &mut self,
        setpoint: &SVector<T, N>,
        measurement: &SVector<T, N>,
        time_step: T,
    ) -> Result<SVector<T, M>, ControlError> {
        self.update_with_feedforward(setpoint, measurement, &SVector::zeros(), time_step)
    }

    /// Does nothing: state feedback has no internal state.
    ///
    /// # Examples
    ///
    /// ```
    /// # use nalgebra::Matrix1;
    /// # use regulate::linear::StateFeedback;
    /// # use regulate::{ControlError, Controller, OutputLimits};
    /// let mut controller = StateFeedback::new(Matrix1::new(1.0), [OutputLimits::symmetric(1.0)?])?;
    /// controller.reset();
    /// # Ok::<(), ControlError>(())
    /// ```
    fn reset(&mut self) {}
}

/// Discrete LQR with integral action (LQI) for offset-free tracking of $y_r$.
///
/// The plant is augmented with a discrete integrator of the output error,
/// $z_{k+1} = z_k + (y_{r,k} - C x_k)$, and LQR is designed on the augmented model:
///
/// ```math
/// \begin{bmatrix} x_{k+1} \\ z_{k+1} \end{bmatrix} =
/// \begin{bmatrix} A & 0 \\ -C & I \end{bmatrix} \begin{bmatrix} x_k \\ z_k \end{bmatrix} +
/// \begin{bmatrix} B \\ 0 \end{bmatrix} u_k,
/// \qquad u_k = \operatorname{sat}\left(-K_x x_k - K_z z_k\right)
/// ```
///
/// Anti-windup is conditional integration. With $v_k$ the command before saturation and
/// $e_k = y_{r,k} - C x_k$, integrating the error would move the command by
/// $\Delta v_k = -K_z e_k$. A channel $j$ is held when it is at a limit and that would push it
/// further past it, $(v_{k,j} - u_{k,j}) \Delta v_{k,j} > 0$. While any channel is held and the
/// rows of $K_z$ for the others do not span every output, the integrator drops the components of
/// $e_k$ along the held rows. So it stops winding up against a limit, keeps working through the
/// inputs that are still
/// free when only some saturate, and unwinds as soon as the error turns: a spell of setpoints the
/// plant cannot reach is always recovered from. The plant must have no feedthrough ($D = 0$).
///
/// # Examples
///
/// A first-order lag tracks a unit setpoint with no steady-state error:
///
/// ```
/// use nalgebra::{Matrix1, Vector1};
/// use regulate::linear::{DiscreteStateSpace, Lqi};
/// use regulate::{ControlError, Controller, OutputLimits};
///
/// let plant = DiscreteStateSpace::new(Matrix1::new(0.9), Matrix1::new(0.1), Matrix1::new(1.0), Matrix1::new(0.0), 0.1)?;
/// let (state_cost, integral_cost, input_cost) = (Matrix1::new(1.0), Matrix1::new(0.1), Matrix1::new(1.0));
/// let mut controller = Lqi::new(&plant, &state_cost, &integral_cost, &input_cost, [OutputLimits::symmetric(10.0)?])?;
/// let mut state = Vector1::new(0.0);
/// for _ in 0..500 {
///     let input = controller.update(&Vector1::new(1.0), &state, 0.1)?;
///     state = plant.next_state(&state, &input)?;
/// }
/// assert!((state[0] - 1.0_f64).abs() < 1e-6);
/// # Ok::<(), ControlError>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Lqi<T: Real + RealField, const N: usize, const M: usize, const P: usize> {
    state_gain: SMatrix<T, M, N>,
    integral_gain: SMatrix<T, M, P>,
    output_matrix: SMatrix<T, P, N>,
    limits: [OutputLimits<T>; M],
    integral: SVector<T, P>,
}

impl<T: Real + RealField, const N: usize, const M: usize, const P: usize> Lqi<T, N, M, P> {
    /// Designs an LQI controller from separate weights on the state and on the integrator.
    ///
    /// The augmented weight is block diagonal, so the cost is
    ///
    /// ```math
    /// J = \sum_k x_k^\top Q_x x_k + z_k^\top Q_z z_k + u_k^\top R u_k
    /// ```
    ///
    /// and the gain comes from the discrete Riccati equation of the augmented plant, solved by
    /// structured doubling as in [`solve_dare`], with $X$ the solution:
    ///
    /// ```math
    /// \begin{bmatrix} K_x & K_z \end{bmatrix} = (R + B^\top X_{11} B)^{-1}
    /// \begin{bmatrix} B^\top (X_{11} A - X_{12} C) & B^\top X_{12} \end{bmatrix}
    /// ```
    ///
    /// A solution exists when the augmented plant is stabilizable, which needs $(A, B)$
    /// stabilizable and no plant zero at $z = 1$ (so $P \le M$).
    ///
    /// # Arguments
    ///
    /// * `plant` - The discrete plant $(A, B, C, 0)$.
    /// * `state_cost` - The $N \times N$ state weight $Q_x$, symmetric positive semidefinite.
    /// * `integral_cost` - The $P \times P$ integrator weight $Q_z$, symmetric positive
    ///   semidefinite. Larger values remove the tracking error faster.
    /// * `input_cost` - The $M \times M$ input weight $R$, symmetric positive definite.
    /// * `limits` - The limits of each of the $M$ input channels.
    ///
    /// # Returns
    ///
    /// The controller, with its integrator at zero.
    ///
    /// # Errors
    ///
    /// - [`ControlError::NonFinite`] if a weight has a NaN or $\pm\infty$ entry.
    /// - [`ControlError::InvalidParameter`] if $D \ne 0$, a weight is not symmetric, or $R$ is not
    ///   positive definite.
    /// - [`ControlError::NotConverged`] if the augmented plant has no stabilizing solution.
    ///
    /// # Examples
    ///
    /// ```
    /// use nalgebra::Matrix1;
    /// use regulate::linear::{DiscreteStateSpace, Lqi};
    /// use regulate::{ControlError, OutputLimits};
    ///
    /// let plant = DiscreteStateSpace::new(Matrix1::new(0.9), Matrix1::new(0.1), Matrix1::new(1.0), Matrix1::new(0.0), 0.1)?;
    /// let (state_cost, integral_cost, input_cost) = (Matrix1::new(1.0), Matrix1::new(0.1), Matrix1::new(1.0));
    /// let limits = [OutputLimits::symmetric(1.0)?];
    /// let controller = Lqi::new(&plant, &state_cost, &integral_cost, &input_cost, limits)?;
    /// assert!(controller.state_gain()[0] > 0.0);
    /// assert_eq!(
    ///     Lqi::new(&plant, &state_cost, &integral_cost, &Matrix1::new(-1.0), limits),
    ///     Err(ControlError::InvalidParameter)
    /// );
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn new(
        plant: &DiscreteStateSpace<T, N, M, P>,
        state_cost: &SMatrix<T, N, N>,
        integral_cost: &SMatrix<T, P, P>,
        input_cost: &SMatrix<T, M, M>,
        limits: [OutputLimits<T>; M],
    ) -> Result<Self, ControlError> {
        check_finite(state_cost)?;
        check_finite(integral_cost)?;
        check_finite(input_cost)?;
        check_symmetric(state_cost)?;
        check_symmetric(integral_cost)?;
        check_symmetric(input_cost)?;
        if plant.d().iter().any(|entry| *entry != T::ZERO) {
            return Err(ControlError::InvalidParameter);
        }
        let input_cost_inverse = Cholesky::new(*input_cost)
            .ok_or(ControlError::InvalidParameter)?
            .inverse();
        // A_a = [A 0; -C I], G = B_a R^{-1} B_a^T with B_a = [B; 0], and Q_a = diag(Q_x, Q_z).
        let transition = Augmented {
            top_left: *plant.a(),
            top_right: SMatrix::zeros(),
            bottom_left: -plant.c(),
            bottom_right: SMatrix::identity(),
        };
        let gramian =
            Augmented::block_diagonal(plant.b() * input_cost_inverse * plant.b().transpose(), SMatrix::zeros());
        let weight = Augmented::block_diagonal(*state_cost, *integral_cost);
        let solution = structured_doubling(transition, gramian, weight)?;
        let input_term = input_cost + plant.b().transpose() * solution.top_left * plant.b();
        let input_term_inverse = Cholesky::new(input_term).ok_or(ControlError::NotConverged)?.inverse();
        let state_gain = input_term_inverse
            * plant.b().transpose()
            * (solution.top_left * plant.a() - solution.top_right * plant.c());
        let integral_gain = input_term_inverse * plant.b().transpose() * solution.top_right;
        check_finite(&state_gain)?;
        check_finite(&integral_gain)?;
        Ok(Self {
            state_gain,
            integral_gain,
            output_matrix: *plant.c(),
            limits,
            integral: SVector::zeros(),
        })
    }

    /// Returns the state gain $K_x$.
    ///
    /// # Returns
    ///
    /// $K_x$, the first $N$ columns of the augmented gain.
    ///
    /// # Examples
    ///
    /// ```
    /// # use nalgebra::Matrix1;
    /// # use regulate::linear::{DiscreteStateSpace, Lqi};
    /// # use regulate::{ControlError, OutputLimits};
    /// # let plant = DiscreteStateSpace::new(Matrix1::new(0.9), Matrix1::new(0.1), Matrix1::new(1.0), Matrix1::new(0.0), 0.1)?;
    /// let controller = Lqi::new(&plant, &Matrix1::new(1.0), &Matrix1::new(1.0), &Matrix1::new(1.0), [OutputLimits::symmetric(1.0)?])?;
    /// assert!(controller.state_gain()[0] > 0.0);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn state_gain(&self) -> &SMatrix<T, M, N> {
        &self.state_gain
    }

    /// Returns the integral gain $K_z$.
    ///
    /// # Returns
    ///
    /// $K_z$, the last $P$ columns of the augmented gain.
    ///
    /// # Examples
    ///
    /// ```
    /// # use nalgebra::Matrix1;
    /// # use regulate::linear::{DiscreteStateSpace, Lqi};
    /// # use regulate::{ControlError, OutputLimits};
    /// # let plant = DiscreteStateSpace::new(Matrix1::new(0.9), Matrix1::new(0.1), Matrix1::new(1.0), Matrix1::new(0.0), 0.1)?;
    /// let controller = Lqi::new(&plant, &Matrix1::new(1.0), &Matrix1::new(1.0), &Matrix1::new(1.0), [OutputLimits::symmetric(1.0)?])?;
    /// // Integrating r - y needs a negative gain in u = -K_z z.
    /// assert!(controller.integral_gain()[0] < 0.0);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn integral_gain(&self) -> &SMatrix<T, M, P> {
        &self.integral_gain
    }

    /// Returns the limits of each input channel.
    ///
    /// # Returns
    ///
    /// The $M$ limits.
    ///
    /// # Examples
    ///
    /// ```
    /// # use nalgebra::Matrix1;
    /// # use regulate::linear::{DiscreteStateSpace, Lqi};
    /// # use regulate::{ControlError, OutputLimits};
    /// # let plant = DiscreteStateSpace::new(Matrix1::new(0.9), Matrix1::new(0.1), Matrix1::new(1.0), Matrix1::new(0.0), 0.1)?;
    /// let controller = Lqi::new(&plant, &Matrix1::new(1.0), &Matrix1::new(1.0), &Matrix1::new(1.0), [OutputLimits::symmetric(2.0)?])?;
    /// assert!(controller.limits().iter().all(|limits| limits.upper() == 2.0));
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn limits(&self) -> &[OutputLimits<T>; M] {
        &self.limits
    }

    /// Returns the integrator state $z$.
    ///
    /// # Returns
    ///
    /// $z$, the running sum of $y_r - C x$.
    ///
    /// # Examples
    ///
    /// ```
    /// # use nalgebra::{Matrix1, Vector1};
    /// # use regulate::linear::{DiscreteStateSpace, Lqi};
    /// # use regulate::{ControlError, OutputLimits};
    /// # let plant = DiscreteStateSpace::new(Matrix1::new(0.9), Matrix1::new(0.1), Matrix1::new(1.0), Matrix1::new(0.0), 0.1)?;
    /// let controller = Lqi::new(&plant, &Matrix1::new(1.0), &Matrix1::new(1.0), &Matrix1::new(1.0), [OutputLimits::symmetric(1.0)?])?;
    /// assert_eq!(controller.integral(), &Vector1::new(0.0));
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn integral(&self) -> &SVector<T, P> {
        &self.integral
    }
}

impl<T: Real + RealField, const N: usize, const M: usize, const P: usize> Lqi<T, N, M, P> {
    /// Returns the part of the output error $e$ that may be integrated while channels saturate.
    ///
    /// Integrating $e$ moves the unsaturated command by $-K_z e$. A channel is held when that
    /// would push it further past its limit. With $k_j$ the rows of $K_z$:
    ///
    /// - If the rows of the channels that are not held span every output, $e$ is integrated whole:
    ///   the integrator can still move those channels in any direction. This looks only at $K_z$.
    ///   If the plant's free inputs cannot move the output along $e$, the error does not decay and
    ///   the integrator keeps winding up against the held channel.
    /// - Otherwise the components of $e$ along the rows of the held channels are removed, so that
    ///   no held channel moves.
    fn integrable_error(&self, excess: &SVector<T, M>, output_error: SVector<T, P>) -> SVector<T, P> {
        let mut error = output_error;
        let mut held = [false; M];
        // Projecting can turn another channel toward its limit, so repeat. Each pass holds at
        // least one more channel or is the last, so M passes are enough.
        for _ in 0..M {
            let command_change = -(self.integral_gain * error);
            let mut newly_held = false;
            for (is_held, (past, change)) in held.iter_mut().zip(excess.iter().zip(command_change.iter())) {
                // Signs are compared, because a product of two tiny numbers can round to zero.
                let pushes = (*past > T::ZERO && *change > T::ZERO) || (*past < T::ZERO && *change < T::ZERO);
                if !*is_held && pushes {
                    *is_held = true;
                    newly_held = true;
                }
            }
            if !newly_held {
                break;
            }
            error = self.without_held_directions(&held, output_error);
        }
        error
    }

    /// Returns `vector` unchanged if the free rows of $K_z$ span every output, and otherwise
    /// with its components along the held rows removed.
    fn without_held_directions(&self, held: &[bool; M], vector: SVector<T, P>) -> SVector<T, P> {
        let (_, free_rank) = self.row_basis(held, false);
        if free_rank >= P {
            return vector;
        }
        let (held_basis, held_rank) = self.row_basis(held, true);
        if held_rank >= P {
            // Nothing is left, and returning zero keeps rounding out of the integrator.
            return SVector::zeros();
        }
        held_basis
            .iter()
            .fold(vector, |rest, direction| rest - direction * direction.dot(&rest))
    }

    /// Returns an orthonormal basis of the rows of $K_z$ whose held flag is `wanted`, padded with
    /// zero vectors, and the number of rows in it.
    fn row_basis(&self, held: &[bool; M], wanted: bool) -> ([SVector<T, P>; M], usize) {
        let mut basis = [SVector::<T, P>::zeros(); M];
        let mut rank = 0_usize;
        for ((row, is_held), slot) in self.integral_gain.row_iter().zip(held).zip(0..M) {
            if *is_held != wanted {
                continue;
            }
            let row = row.transpose();
            let mut direction = row;
            for earlier in &basis {
                direction -= earlier * earlier.dot(&direction);
            }
            let length = direction.norm();
            // A row already spanned by the earlier ones adds no direction.
            if length > row.norm() * Real::sqrt(T::default_epsilon()) {
                direction.unscale_mut(length);
                rank = rank.saturating_add(1);
                if let Some(next) = basis.get_mut(slot) {
                    *next = direction;
                }
            }
        }
        (basis, rank)
    }
}

impl<T: Real + RealField, const N: usize, const M: usize, const P: usize> Controller for Lqi<T, N, M, P> {
    type Scalar = T;
    type Setpoint = SVector<T, P>;
    type Measurement = SVector<T, N>;
    type Output = SVector<T, M>;

    /// Computes $u_k = \operatorname{sat}(-K_x x_k - K_z z_k)$, then integrates the output error.
    ///
    /// ```math
    /// z_{k+1} = z_k + \Pi_k e_k,
    /// \qquad e_k = y_{r,k} - C x_k, \quad \Delta v_k = -K_z e_k
    /// ```
    ///
    /// Here $v_k$ is the command before saturation, so $v_k - u_k$ is zero on every channel inside
    /// its limits, and $\Delta v_k$ is how the step would move $v$. A channel is held when
    /// $(v_{k,j} - u_{k,j}) \, \Delta v_{k,j} > 0$. $\Pi_k$ is the identity while no channel is
    /// held, or while the rows of $K_z$ for the free channels span every output. Otherwise it
    /// projects onto the orthogonal complement of the held rows.
    ///
    /// # Arguments
    ///
    /// * `setpoint` - The output reference $y_r$.
    /// * `measurement` - The measured (or estimated) state $x$.
    /// * `time_step` - The sample period, in seconds; only checked, since the gains are fixed.
    ///
    /// # Returns
    ///
    /// The saturated command $u_k$.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if an input is NaN or $\pm\infty$, and
    /// [`ControlError::InvalidParameter`] if `time_step` is not positive. The state is unchanged
    /// on error.
    ///
    /// # Examples
    ///
    /// ```
    /// # use nalgebra::{Matrix1, Vector1};
    /// # use regulate::linear::{DiscreteStateSpace, Lqi};
    /// # use regulate::{ControlError, Controller, OutputLimits};
    /// # let plant = DiscreteStateSpace::new(Matrix1::new(0.9), Matrix1::new(0.1), Matrix1::new(1.0), Matrix1::new(0.0), 0.1)?;
    /// let mut controller = Lqi::new(&plant, &Matrix1::new(1.0), &Matrix1::new(1.0), &Matrix1::new(1.0), [OutputLimits::symmetric(0.5)?])?;
    /// controller.update(&Vector1::new(1.0), &Vector1::new(0.0), 0.1)?;
    /// assert_eq!(controller.integral(), &Vector1::new(1.0));
    /// // At the upper limit: an error that asks for more is held, one that asks for less is not.
    /// assert_eq!(controller.update(&Vector1::new(1.0), &Vector1::new(0.0), 0.1)?, Vector1::new(0.5));
    /// assert_eq!(controller.integral(), &Vector1::new(1.0));
    /// controller.update(&Vector1::new(-0.25), &Vector1::new(0.0), 0.1)?;
    /// assert_eq!(controller.integral(), &Vector1::new(0.75));
    /// # Ok::<(), ControlError>(())
    /// ```
    fn update(
        &mut self,
        setpoint: &SVector<T, P>,
        measurement: &SVector<T, N>,
        time_step: T,
    ) -> Result<SVector<T, M>, ControlError> {
        check_time_step(time_step)?;
        check_finite(setpoint)?;
        check_finite(measurement)?;
        let unsaturated = -(self.state_gain * measurement) - self.integral_gain * self.integral;
        check_finite(&unsaturated)?;
        let mut command = unsaturated;
        saturate(&mut command, &self.limits);
        // v - u: how far the law's command is past the limits, zero on a channel inside them.
        let excess = unsaturated - command;
        let output_error = setpoint - self.output_matrix * measurement;
        check_finite(&output_error)?;
        let integral = self.integral + self.integrable_error(&excess, output_error);
        check_finite(&integral)?;
        self.integral = integral;
        Ok(command)
    }

    /// Zeros the integrator.
    ///
    /// # Examples
    ///
    /// ```
    /// # use nalgebra::{Matrix1, Vector1};
    /// # use regulate::linear::{DiscreteStateSpace, Lqi};
    /// # use regulate::{ControlError, Controller, OutputLimits};
    /// # let plant = DiscreteStateSpace::new(Matrix1::new(0.9), Matrix1::new(0.1), Matrix1::new(1.0), Matrix1::new(0.0), 0.1)?;
    /// let mut controller = Lqi::new(&plant, &Matrix1::new(1.0), &Matrix1::new(1.0), &Matrix1::new(1.0), [OutputLimits::symmetric(5.0)?])?;
    /// controller.update(&Vector1::new(1.0), &Vector1::new(0.0), 0.1)?;
    /// controller.reset();
    /// assert_eq!(controller.integral(), &Vector1::new(0.0));
    /// # Ok::<(), ControlError>(())
    /// ```
    fn reset(&mut self) {
        self.integral = SVector::zeros();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::plants::rk4_step;
    use nalgebra::{
        Matrix1, Matrix1x2, Matrix2, Matrix2x1, Matrix2x4, Matrix3, Matrix4, Matrix4x2, Vector1, Vector2, Vector4,
    };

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

    /// Two carts joined by a spring and a damper, a force on each, both positions measured.
    fn coupled_carts() -> ContinuousStateSpace<f64, 4, 2, 2> {
        ContinuousStateSpace::new(
            Matrix4::new(
                0.0, 1.0, 0.0, 0.0, //
                -2.0, -0.3, 2.0, 0.3, //
                0.0, 0.0, 0.0, 1.0, //
                4.0, 0.6, -4.0, -0.6,
            ),
            Matrix4x2::new(0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 2.0),
            Matrix2x4::new(1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0),
            Matrix2::zeros(),
        )
        .unwrap()
    }

    #[test]
    fn rk4_on_a_multi_input_model_matches_its_discretization() {
        let model = coupled_carts();
        let discrete = model.discretize(0.1).unwrap();
        let input = Vector2::new(1.5, -0.4);
        let start = Vector4::new(0.2, -0.1, 0.0, 0.3);
        let simulated = (0..100).fold(start, |state, _| rk4_step(&model, &state, &input, 1e-3));
        let exact = discrete.next_state(&start, &input).unwrap();
        assert!((simulated - exact).abs().max() < 1e-12);
        assert_eq!(
            Plant::output(&model, &simulated),
            Vector2::new(simulated[0], simulated[2])
        );
    }

    #[test]
    fn lqr_regulates_a_simulated_multi_input_plant() {
        let model = coupled_carts();
        let discrete = model.discretize(0.02).unwrap();
        let gain = lqr_gain(discrete.a(), discrete.b(), &Matrix4::identity(), &Matrix2::identity()).unwrap();
        let mut controller = StateFeedback::new(gain, [OutputLimits::symmetric(5.0).unwrap(); 2]).unwrap();
        let mut state = Vector4::new(1.0, 0.0, -0.5, 0.0);
        for _ in 0..1_000 {
            let command = controller.update(&Vector4::zeros(), &state, 0.02).unwrap();
            state = (0..4).fold(state, |state, _| rk4_step(&model, &state, &command, 0.005));
        }
        assert!(state.norm() < 1e-6, "{state}");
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

    #[test]
    fn lqr_gain_stabilizes_the_double_integrator() {
        let discrete = ContinuousStateSpace::new(
            Matrix2::new(0.0, 1.0, 0.0, 0.0),
            Matrix2x1::new(0.0, 1.0),
            Matrix1x2::new(1.0, 0.0),
            Matrix1::new(0.0),
        )
        .unwrap()
        .discretize(0.1)
        .unwrap();
        let gain = lqr_gain(discrete.a(), discrete.b(), &Matrix2::identity(), &Matrix1::new(1.0)).unwrap();
        let closed_loop = discrete.a() - discrete.b() * gain;
        assert!(
            closed_loop
                .complex_eigenvalues()
                .iter()
                .all(|eigenvalue| eigenvalue.norm_sqr() < 1.0)
        );
    }

    #[test]
    fn state_feedback_saturates_and_checks_inputs() {
        let limits = [OutputLimits::new(-1.0, 2.0).unwrap()];
        let mut controller = StateFeedback::new(Matrix1x2::new(10.0, 0.0), limits).unwrap();
        let reference = Vector2::new(1.0, 0.0);
        assert_eq!(
            controller.update(&reference, &Vector2::zeros(), 0.1),
            Ok(Vector1::new(2.0))
        );
        assert_eq!(
            controller.update(&reference, &Vector2::new(2.0, 0.0), 0.1),
            Ok(Vector1::new(-1.0))
        );
        assert_eq!(
            controller.update(&reference, &Vector2::new(f64::NAN, 0.0), 0.1),
            Err(ControlError::NonFinite)
        );
        assert_eq!(
            controller.update(&reference, &reference, 0.0),
            Err(ControlError::InvalidParameter)
        );
        assert_eq!(
            controller.update(&reference, &reference, f64::INFINITY),
            Err(ControlError::NonFinite)
        );
        controller.reset();
        assert_eq!(controller.gain(), &Matrix1x2::new(10.0, 0.0));
    }

    /// The spring of issue #74: 1 kg, 0.5 N s/m, 4 N/m, sampled at 10 ms.
    fn spring(c: Matrix1x2<f64>) -> Result<DiscreteStateSpace<f64, 2, 1, 1>, ControlError> {
        let a = Matrix2::new(0.0, 1.0, -4.0, -0.5);
        ContinuousStateSpace::new(a, Vector2::new(0.0, 1.0), c, Matrix1::new(0.0))?.discretize(0.01)
    }

    #[test]
    fn reference_feedforward_holds_a_setpoint_the_feedback_alone_cannot() {
        let plant = spring(Matrix1x2::new(1.0, 0.0)).unwrap();
        let state_cost = Matrix2::new(100.0, 0.0, 0.0, 1.0);
        let gain = lqr_gain(plant.a(), plant.b(), &state_cost, &Matrix1::new(1.0)).unwrap();
        let mut controller = StateFeedback::new(gain, [OutputLimits::symmetric(50.0).unwrap()]).unwrap();
        let (setpoint, hold) = plant.reference_gains().unwrap().equilibrium(&Vector1::new(1.0));
        let mut settle = |feedforward: Vector1<f64>| {
            (0..3_000).fold(Vector2::zeros(), |state, _| {
                let command = controller
                    .update_with_feedforward(&setpoint, &state, &feedforward, 0.01)
                    .unwrap();
                plant.next_state(&state, &command).unwrap()
            })
        };
        assert!((settle(Vector1::zeros()).x - 0.622).abs() < 1e-3);
        assert!((settle(hold) - Vector2::new(1.0, 0.0)).norm() < 1e-9);
    }

    #[test]
    fn reference_gains_solve_the_equilibrium_equations() {
        // Two inputs and two outputs, with a direct term.
        let model = coupled_carts();
        let springs = ContinuousStateSpace::new(
            model.a() - Matrix4x2::new(0.0, 0.0, 3.0, 0.0, 0.0, 0.0, 0.0, 1.0) * model.c(),
            *model.b(),
            *model.c(),
            Matrix2::new(0.1, 0.0, 0.2, -0.1),
        )
        .unwrap();
        let plant = springs.discretize(0.02).unwrap();
        let output_setpoint = Vector2::new(0.7, -0.3);
        let (state, input) = plant.reference_gains().unwrap().equilibrium(&output_setpoint);
        assert!((plant.next_state(&state, &input).unwrap() - state).norm() < 1e-12);
        assert!((plant.output(&state, &input).unwrap() - output_setpoint).norm() < 1e-12);
    }

    #[test]
    fn an_integrating_plant_needs_no_holding_input() {
        let cart = ContinuousStateSpace::new(
            Matrix2::new(0.0, 1.0, 0.0, 0.0),
            Vector2::new(0.0, 1.0),
            Matrix1x2::new(1.0, 0.0),
            Matrix1::new(0.0),
        );
        let reference_gains = cart.unwrap().discretize(1e-3).unwrap().reference_gains().unwrap();
        assert!((reference_gains.state - Vector2::new(1.0, 0.0)).norm() < 1e-12);
        assert!(reference_gains.input[0].abs() < 1e-9);
    }

    #[test]
    fn reference_gains_work_in_single_precision_at_a_fast_rate() {
        let model = ContinuousStateSpace::new(
            Matrix2::new(0.0_f32, 1.0, -4.0, -0.5),
            Vector2::new(0.0, 1.0),
            Matrix1x2::new(1.0, 0.0),
            Matrix1::new(0.0),
        );
        let reference_gains = model.unwrap().discretize(1e-3).unwrap().reference_gains().unwrap();
        // 1 - A is a few times the rounding of A here, so the gain is only roughly 4 N/m.
        assert!((reference_gains.input[0] - 4.0).abs() < 0.2, "{reference_gains:?}");
    }

    #[test]
    fn reference_gains_reject_a_plant_that_cannot_hold_its_output() {
        // The velocity of a mass on a spring is zero at every equilibrium.
        for time_step in [1e-1, 1e-2, 1e-3, 1e-4] {
            let velocity = ContinuousStateSpace::new(
                Matrix2::new(0.0, 1.0, -4.0, -0.5),
                Vector2::new(0.0, 1.0),
                Matrix1x2::new(0.0, 1.0),
                Matrix1::new(0.0),
            );
            let plant = velocity.unwrap().discretize(time_step).unwrap();
            assert_eq!(plant.reference_gains(), Err(ControlError::InvalidParameter));
        }
        let unreachable = spring(Matrix1x2::zeros()).unwrap();
        assert_eq!(unreachable.reference_gains(), Err(ControlError::InvalidParameter));
    }

    #[test]
    fn feedforward_is_inside_the_limits_and_checked() {
        let limits = [OutputLimits::new(-1.0, 2.0).unwrap()];
        let mut controller = StateFeedback::new(Matrix1x2::new(10.0, 0.0), limits).unwrap();
        let mut command = |feedforward: f64| {
            controller.update_with_feedforward(&Vector2::zeros(), &Vector2::zeros(), &Vector1::new(feedforward), 0.1)
        };
        assert_eq!(command(1.5), Ok(Vector1::new(1.5)));
        assert_eq!(command(1e300), Ok(Vector1::new(2.0)));
        assert_eq!(command(-7.0), Ok(Vector1::new(-1.0)));
        assert_eq!(command(f64::NAN), Err(ControlError::NonFinite));
    }

    fn lag() -> DiscreteStateSpace<f64, 1, 1, 1> {
        DiscreteStateSpace::new(
            Matrix1::new(0.9),
            Matrix1::new(0.1),
            Matrix1::new(1.0),
            Matrix1::new(0.0),
            0.1,
        )
        .unwrap()
    }

    #[test]
    fn lqi_tracks_an_oscillator_without_offset() {
        let plant = oscillator().discretize(0.05).unwrap();
        let state_cost = Matrix2::new(1.0, 0.0, 0.0, 0.1);
        let limits = [OutputLimits::symmetric(100.0).unwrap()];
        let mut controller = Lqi::new(&plant, &state_cost, &Matrix1::new(1.0), &Matrix1::new(0.1), limits).unwrap();
        let mut state = Vector2::zeros();
        for _ in 0..2000 {
            let input = controller.update(&Vector1::new(0.5), &state, 0.05).unwrap();
            state = plant.next_state(&state, &input).unwrap();
        }
        assert!((state[0] - 0.5).abs() < 1e-6);
    }

    #[test]
    fn lqi_holds_its_integrator_while_saturated() {
        let limits = [OutputLimits::symmetric(1e-3).unwrap()];
        let mut controller = Lqi::new(
            &lag(),
            &Matrix1::new(1.0),
            &Matrix1::new(1.0),
            &Matrix1::new(1.0),
            limits,
        )
        .unwrap();
        controller.update(&Vector1::new(1.0), &Vector1::new(0.0), 0.1).unwrap();
        assert_eq!(controller.integral(), &Vector1::new(1.0));
        let command = controller.update(&Vector1::new(1.0), &Vector1::new(0.0), 0.1).unwrap();
        assert_eq!(command, Vector1::new(1e-3));
        assert_eq!(controller.integral(), &Vector1::new(1.0));
    }

    #[test]
    fn lqi_unwinds_its_integrator_when_the_error_opposes_the_saturation() {
        let limits = [OutputLimits::symmetric(1e-3).unwrap()];
        let one = Matrix1::new(1.0);
        let mut controller = Lqi::new(&lag(), &one, &one, &one, limits).unwrap();
        controller.update(&Vector1::new(1.0), &Vector1::new(0.0), 0.1).unwrap();
        // Held at the upper limit by the integrator alone, with the setpoint now below the output.
        let command = controller
            .update(&Vector1::new(-0.25), &Vector1::new(0.0), 0.1)
            .unwrap();
        assert_eq!(command, Vector1::new(1e-3));
        assert_eq!(controller.integral(), &Vector1::new(0.75));
        // At the lower limit the directions mirror: a negative error holds, a positive one unwinds.
        controller.update(&Vector1::new(-5.0), &Vector1::new(0.0), 0.1).unwrap();
        assert_eq!(controller.integral(), &Vector1::new(-4.25));
        let command = controller.update(&Vector1::new(-1.0), &Vector1::new(0.0), 0.1).unwrap();
        assert_eq!(command, Vector1::new(-1e-3));
        assert_eq!(controller.integral(), &Vector1::new(-4.25));
        controller.update(&Vector1::new(0.25), &Vector1::new(0.0), 0.1).unwrap();
        assert_eq!(controller.integral(), &Vector1::new(-4.0));
    }

    /// Issue #73: one unreachable setpoint sample used to hold the command at the limit forever.
    #[test]
    fn lqi_recovers_from_an_unreachable_setpoint() {
        let plant = lag();
        let limits = [OutputLimits::symmetric(1.0).unwrap()];
        let mut controller = Lqi::new(
            &plant,
            &Matrix1::new(1.0),
            &Matrix1::new(0.1),
            &Matrix1::new(1.0),
            limits,
        )
        .unwrap();
        let mut state = Vector1::new(0.0);
        for step in 0..5000 {
            let setpoint = if step == 0 { 1000.0 } else { 0.5 };
            let input = controller.update(&Vector1::new(setpoint), &state, 0.1).unwrap();
            state = plant.next_state(&state, &input).unwrap();
        }
        assert!((state[0] - 0.5).abs() < 1e-6);
    }

    /// Two inputs drive one output and only the first saturates: the hold looks at the whole
    /// command, and the loop still comes back.
    #[test]
    fn lqi_recovers_with_one_of_two_inputs_saturated() {
        let plant = DiscreteStateSpace::new(
            Matrix1::new(0.9),
            Matrix1x2::new(0.1, 0.05),
            Matrix1::new(1.0),
            Matrix1x2::new(0.0, 0.0),
            0.1,
        )
        .unwrap();
        let limits = [
            OutputLimits::symmetric(0.2).unwrap(),
            OutputLimits::symmetric(10.0).unwrap(),
        ];
        let mut controller = Lqi::new(
            &plant,
            &Matrix1::new(1.0),
            &Matrix1::new(0.1),
            &Matrix2::identity(),
            limits,
        )
        .unwrap();
        let mut state = Vector1::new(0.0);
        for step in 0..5000 {
            let setpoint = if step < 20 { 500.0 } else { 0.5 };
            let input = controller.update(&Vector1::new(setpoint), &state, 0.1).unwrap();
            state = plant.next_state(&state, &input).unwrap();
        }
        assert!((state[0] - 0.5).abs() < 1e-6);
    }

    #[test]
    fn lqi_does_not_push_a_held_channel_through_a_coupled_gain() {
        let plant = DiscreteStateSpace::new(
            Matrix2::identity() * 0.9,
            Matrix2::identity() * 0.1,
            Matrix2::identity(),
            Matrix2::zeros(),
            0.1,
        )
        .unwrap();
        let limits = [OutputLimits::symmetric(1.0).unwrap(); 2];
        let identity = Matrix2::identity();
        let mut controller = Lqi::new(&plant, &identity, &identity, &identity, limits).unwrap();
        controller.integral_gain = Matrix2::new(-1.0, -1.0, 0.0, -1.0);
        // Channel 0 is past its upper limit, and integrating e as it is would push it further.
        let error = controller.integrable_error(&Vector2::new(10.0, 0.0), Vector2::new(0.0, 1.0));
        let change = -(controller.integral_gain * error);
        assert!(change.x.abs() < 1e-12, "{change}");
        assert!(change.y > 0.0, "{change}");
    }

    #[test]
    fn lqi_integrates_the_whole_error_while_a_free_channel_covers_the_output() {
        let plant = DiscreteStateSpace::new(
            Matrix1::new(0.9),
            Matrix1x2::new(0.1, 0.05),
            Matrix1::new(1.0),
            Matrix1x2::new(0.0, 0.0),
            0.1,
        )
        .unwrap();
        let limits = [OutputLimits::symmetric(1.0).unwrap(); 2];
        let mut controller = Lqi::new(
            &plant,
            &Matrix1::new(1.0),
            &Matrix1::new(0.1),
            &Matrix2::identity(),
            limits,
        )
        .unwrap();
        controller.integral_gain = Vector2::new(-1.0, -0.5);
        // Channel 0 is past its upper limit and e would push it further, but channel 1 is free.
        let error = controller.integrable_error(&Vector2::new(10.0, 0.0), Vector1::new(1.0));
        assert!((error.x - 1.0).abs() < 1e-12, "{error}");
    }

    #[test]
    fn lqi_rejects_feedthrough_and_bad_inputs() {
        let limits = [OutputLimits::symmetric(1.0).unwrap()];
        let feedthrough = DiscreteStateSpace::new(
            Matrix1::new(0.9),
            Matrix1::new(0.1),
            Matrix1::new(1.0),
            Matrix1::new(0.5),
            0.1,
        )
        .unwrap();
        assert_eq!(
            Lqi::new(
                &feedthrough,
                &Matrix1::new(1.0),
                &Matrix1::new(1.0),
                &Matrix1::new(1.0),
                limits
            ),
            Err(ControlError::InvalidParameter)
        );
        let mut controller = Lqi::new(
            &lag(),
            &Matrix1::new(1.0),
            &Matrix1::new(1.0),
            &Matrix1::new(1.0),
            limits,
        )
        .unwrap();
        assert_eq!(
            controller.update(&Vector1::new(f64::NAN), &Vector1::new(0.0), 0.1),
            Err(ControlError::NonFinite)
        );
        assert_eq!(
            controller.update(&Vector1::new(1.0), &Vector1::new(0.0), -0.1),
            Err(ControlError::InvalidParameter)
        );
        assert_eq!(controller.integral(), &Vector1::new(0.0));
        assert!(controller.state_gain()[0] > 0.0 && controller.integral_gain()[0] < 0.0);
    }

    /// LQR on the augmented plant, built by hand at a size the test can name: the oracle for
    /// `Lqi::new`, which solves the same problem in blocks.
    fn augmented_lqr_gain<const N: usize, const M: usize, const P: usize, const NA: usize>(
        plant: &DiscreteStateSpace<f64, N, M, P>,
        state_cost: &SMatrix<f64, N, N>,
        integral_cost: &SMatrix<f64, P, P>,
        input_cost: &SMatrix<f64, M, M>,
    ) -> SMatrix<f64, M, NA> {
        let mut a = SMatrix::<f64, NA, NA>::zeros();
        a.fixed_view_mut::<N, N>(0, 0).copy_from(plant.a());
        a.fixed_view_mut::<P, N>(N, 0).copy_from(&-plant.c());
        a.fixed_view_mut::<P, P>(N, N).fill_with_identity();
        let mut b = SMatrix::<f64, NA, M>::zeros();
        b.fixed_view_mut::<N, M>(0, 0).copy_from(plant.b());
        let mut q = SMatrix::<f64, NA, NA>::zeros();
        q.fixed_view_mut::<N, N>(0, 0).copy_from(state_cost);
        q.fixed_view_mut::<P, P>(N, N).copy_from(integral_cost);
        lqr_gain(&a, &b, &q, input_cost).unwrap()
    }

    #[test]
    fn lqi_block_weights_match_lqr_on_the_augmented_plant() {
        // One input and one output on two states: the augmented plant is 3 x 3.
        let plant = oscillator().discretize(0.05).unwrap();
        let (state_cost, integral_cost, input_cost) =
            (Matrix2::new(1.0, 0.0, 0.0, 0.1), Matrix1::new(1.0), Matrix1::new(0.1));
        let expected = augmented_lqr_gain::<2, 1, 1, 3>(&plant, &state_cost, &integral_cost, &input_cost);
        let limits = [OutputLimits::symmetric(100.0).unwrap()];
        let controller = Lqi::new(&plant, &state_cost, &integral_cost, &input_cost, limits).unwrap();
        assert!((controller.state_gain() - expected.fixed_columns::<2>(0)).abs().max() < 1e-9);
        assert!(
            (controller.integral_gain() - expected.fixed_columns::<1>(2))
                .abs()
                .max()
                < 1e-9
        );

        // Two inputs and two coupled outputs, with full weights: the augmented plant is 4 x 4.
        let plant = DiscreteStateSpace::new(
            Matrix2::new(1.0, 0.1, -0.2, 0.95),
            Matrix2::new(0.0, 0.05, 0.1, 0.0),
            Matrix2::new(1.0, 0.5, 0.0, 1.0),
            Matrix2::zeros(),
            0.1,
        )
        .unwrap();
        let state_cost = Matrix2::new(2.0, 0.3, 0.3, 1.0);
        let integral_cost = Matrix2::new(0.5, -0.1, -0.1, 0.8);
        let input_cost = Matrix2::new(1.0, 0.2, 0.2, 0.5);
        let expected = augmented_lqr_gain::<2, 2, 2, 4>(&plant, &state_cost, &integral_cost, &input_cost);
        let limits = [OutputLimits::symmetric(100.0).unwrap(); 2];
        let controller = Lqi::new(&plant, &state_cost, &integral_cost, &input_cost, limits).unwrap();
        assert!((controller.state_gain() - expected.fixed_columns::<2>(0)).abs().max() < 1e-9);
        assert!(
            (controller.integral_gain() - expected.fixed_columns::<2>(2))
                .abs()
                .max()
                < 1e-9
        );
    }

    #[test]
    fn lqi_rejects_invalid_weights() {
        let limits = [OutputLimits::symmetric(1.0).unwrap()];
        let one = Matrix1::new(1.0);
        assert_eq!(
            Lqi::new(&lag(), &Matrix1::new(f64::NAN), &one, &one, limits),
            Err(ControlError::NonFinite)
        );
        assert_eq!(
            Lqi::new(&lag(), &one, &Matrix1::new(f64::INFINITY), &one, limits),
            Err(ControlError::NonFinite)
        );
        assert_eq!(
            Lqi::new(&lag(), &one, &one, &Matrix1::new(-1.0), limits),
            Err(ControlError::InvalidParameter)
        );
        let plant = oscillator().discretize(0.05).unwrap();
        let asymmetric = Matrix2::new(1.0, 0.5, 0.0, 1.0);
        assert_eq!(
            Lqi::new(&plant, &asymmetric, &one, &one, limits),
            Err(ControlError::InvalidParameter)
        );
    }

    #[test]
    fn lqi_reports_an_integrator_the_input_cannot_reach() {
        // B = 0: the integrated error z never responds to u, so no gain stabilizes it.
        let plant = DiscreteStateSpace::new(
            Matrix1::new(0.5),
            Matrix1::new(0.0),
            Matrix1::new(1.0),
            Matrix1::new(0.0),
            0.1,
        )
        .unwrap();
        let one = Matrix1::new(1.0);
        let limits = [OutputLimits::symmetric(1.0).unwrap()];
        assert_eq!(
            Lqi::new(&plant, &one, &one, &one, limits),
            Err(ControlError::NotConverged)
        );
    }

    #[test]
    fn block_inverse_pivots_past_a_zero_diagonal() {
        // [[0, 2], [1, 0]] in 1 x 1 blocks: the first pivot is zero, so a row swap is needed.
        let matrix = Augmented::<f64, 1, 1> {
            top_left: Matrix1::new(0.0),
            top_right: Matrix1::new(2.0),
            bottom_left: Matrix1::new(1.0),
            bottom_right: Matrix1::new(0.0),
        };
        let inverse = matrix.inverse().unwrap();
        assert_eq!(inverse.top_left, Matrix1::new(0.0));
        assert_eq!(inverse.top_right, Matrix1::new(1.0));
        assert_eq!(inverse.bottom_left, Matrix1::new(0.5));
        assert_eq!(inverse.bottom_right, Matrix1::new(0.0));
    }

    #[test]
    fn block_inverse_matches_the_dense_inverse() {
        let dense = nalgebra::Matrix5::new(
            0.0, 1.0, 2.0, 0.5, -1.0, //
            3.0, 0.0, 1.0, 0.0, 2.0, //
            1.0, -2.0, 0.0, 4.0, 0.0, //
            0.0, 1.0, 1.0, 1.0, 1.0, //
            2.0, 0.0, -1.0, 0.0, 3.0,
        );
        let blocks = Augmented::<f64, 3, 2> {
            top_left: dense.fixed_view::<3, 3>(0, 0).into_owned(),
            top_right: dense.fixed_view::<3, 2>(0, 3).into_owned(),
            bottom_left: dense.fixed_view::<2, 3>(3, 0).into_owned(),
            bottom_right: dense.fixed_view::<2, 2>(3, 3).into_owned(),
        };
        let expected = dense.try_inverse().unwrap();
        let inverse = blocks.inverse().unwrap();
        assert!((inverse.top_left - expected.fixed_view::<3, 3>(0, 0)).abs().max() < 1e-12);
        assert!((inverse.top_right - expected.fixed_view::<3, 2>(0, 3)).abs().max() < 1e-12);
        assert!((inverse.bottom_left - expected.fixed_view::<2, 3>(3, 0)).abs().max() < 1e-12);
        assert!((inverse.bottom_right - expected.fixed_view::<2, 2>(3, 3)).abs().max() < 1e-12);
        let product = blocks.product(&inverse);
        assert!((product.top_left - Matrix3::identity()).abs().max() < 1e-12);
        assert!(product.top_right.abs().max() < 1e-12);
    }

    #[test]
    fn block_inverse_reports_a_singular_matrix() {
        let singular = Augmented::<f64, 1, 1> {
            top_left: Matrix1::new(1.0),
            top_right: Matrix1::new(2.0),
            bottom_left: Matrix1::new(2.0),
            bottom_right: Matrix1::new(4.0),
        };
        assert_eq!(singular.inverse(), None);
    }

    #[test]
    fn ackermann_places_complex_conjugate_poles() {
        let plant = oscillator().discretize(0.1).unwrap();
        let b = Vector2::new(plant.b()[0], plant.b()[1]);
        let poles = [Complex::new(0.6, 0.2), Complex::new(0.6, -0.2)];
        let gain = ackermann_gain(plant.a(), &b, &poles).unwrap();
        let closed_loop = plant.a() - b * gain;
        // (z - 0.6)^2 + 0.04: trace 1.2, determinant 0.4.
        assert!((closed_loop.trace() - 1.2).abs() < 1e-9);
        assert!((closed_loop.determinant() - 0.4).abs() < 1e-9);
    }

    #[test]
    fn ackermann_rejects_bad_poles_and_uncontrollable_plants() {
        let a = Matrix2::new(1.0, 0.1, 0.0, 1.0);
        let b = Vector2::new(0.005, 0.1);
        let unpaired = [Complex::new(0.5, 0.3), Complex::new(0.5, 0.3)];
        assert_eq!(ackermann_gain(&a, &b, &unpaired), Err(ControlError::InvalidParameter));
        let not_finite = [Complex::new(f64::NAN, 0.0), Complex::new(0.5, 0.0)];
        assert_eq!(ackermann_gain(&a, &b, &not_finite), Err(ControlError::NonFinite));
        let diagonal = Matrix2::new(0.5, 0.0, 0.0, 0.8);
        let real = [Complex::new(0.1, 0.0), Complex::new(0.2, 0.0)];
        assert_eq!(
            ackermann_gain(&diagonal, &Vector2::new(1.0, 0.0), &real),
            Err(ControlError::InvalidParameter)
        );
        assert_eq!(
            ackermann_gain(&a, &Vector2::new(f64::INFINITY, 0.0), &real),
            Err(ControlError::NonFinite)
        );
    }
}
