//! The real scalar type every tier 1 controller is generic over.
//!
//! [`Real`] is implemented for [`f32`] and [`f64`] only, and is sealed: no other crate can
//! implement it. That keeps pre-1.0 crates (num-traits, simba) out of the tier 1 public API, and
//! lets this crate add methods without a breaking change.
//!
//! Arithmetic, comparison, [`abs`](Real::abs), [`min`](Real::min), [`max`](Real::max),
//! [`clamp`](Real::clamp) and [`is_finite`](Real::is_finite) are always available. Transcendental
//! functions ([`sqrt`](Real::sqrt), [`exp`](Real::exp), [`tan`](Real::tan)) need either the
//! `std` feature or, on `no_std` targets, the `libm` feature.
//!
//! # Examples
//!
//! A first-order low-pass step $y_k = y_{k-1} + \alpha (u_k - y_{k-1})$, written once for both
//! float widths:
//!
//! ```
//! use regulate::Real;
//!
//! fn low_pass<T: Real>(previous: T, input: T, smoothing: T) -> T {
//!     previous + smoothing * (input - previous)
//! }
//!
//! assert_eq!(low_pass(0.0_f32, 1.0, 0.5), 0.5);
//! assert_eq!(low_pass(0.0_f64, 1.0, 0.25), 0.25);
//! ```

use core::fmt::{Debug, Display};
use core::ops::{Add, AddAssign, Div, DivAssign, Mul, MulAssign, Neg, Rem, Sub, SubAssign};

mod sealed {
    /// Prevents implementations of [`Real`](super::Real) outside this crate.
    pub trait Sealed {}
    impl Sealed for f32 {}
    impl Sealed for f64 {}
}

/// A real floating-point scalar: [`f32`] or [`f64`].
///
/// Sealed, so the set of methods can grow without a breaking change.
///
/// # Examples
///
/// ```
/// use regulate::Real;
///
/// fn is_valid_time_step<T: Real>(time_step: T) -> bool {
///     time_step.is_finite() && time_step > T::ZERO
/// }
///
/// assert!(is_valid_time_step(0.01_f32));
/// assert!(!is_valid_time_step(-0.01_f64));
/// assert!(!is_valid_time_step(f64::NAN));
/// ```
pub trait Real:
    sealed::Sealed
    + Copy
    + Default
    + Debug
    + Display
    + PartialEq
    + PartialOrd
    + Send
    + Sync
    + 'static
    + Add<Output = Self>
    + Sub<Output = Self>
    + Mul<Output = Self>
    + Div<Output = Self>
    + Rem<Output = Self>
    + Neg<Output = Self>
    + AddAssign
    + SubAssign
    + MulAssign
    + DivAssign
{
    /// The additive identity, $0$.
    const ZERO: Self;
    /// The multiplicative identity, $1$.
    const ONE: Self;
    /// One half, $\tfrac{1}{2}$.
    const HALF: Self;
    /// The circle constant, $\pi$.
    const PI: Self;

    /// Returns the absolute value.
    ///
    /// # Returns
    ///
    /// $\lvert x \rvert$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::Real;
    ///
    /// assert_eq!(Real::abs(-2.0_f64), 2.0);
    /// ```
    #[must_use]
    fn abs(self) -> Self;

    /// Returns `true` if the value is neither NaN nor $\pm\infty$.
    ///
    /// # Returns
    ///
    /// Whether the value is finite.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::Real;
    ///
    /// assert!(Real::is_finite(1.0_f32));
    /// assert!(!Real::is_finite(f32::INFINITY));
    /// ```
    fn is_finite(self) -> bool;

    /// Returns the smaller of two values, ignoring a NaN operand.
    ///
    /// # Arguments
    ///
    /// * `other` - The value to compare against.
    ///
    /// # Returns
    ///
    /// $\min(x, y)$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::Real;
    ///
    /// assert_eq!(Real::min(1.0_f64, 2.0), 1.0);
    /// ```
    #[must_use]
    fn min(self, other: Self) -> Self;

    /// Returns the larger of two values, ignoring a NaN operand.
    ///
    /// # Arguments
    ///
    /// * `other` - The value to compare against.
    ///
    /// # Returns
    ///
    /// $\max(x, y)$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::Real;
    ///
    /// assert_eq!(Real::max(1.0_f64, 2.0), 2.0);
    /// ```
    #[must_use]
    fn max(self, other: Self) -> Self;

    /// Restricts the value to $[\text{lower}, \text{upper}]$ without panicking.
    ///
    /// Unlike [`f64::clamp`], a reversed interval does not panic: the result is
    /// $\min(\max(x, \text{lower}), \text{upper})$. Callers validate their limits up front.
    ///
    /// # Arguments
    ///
    /// * `lower` - The lower bound.
    /// * `upper` - The upper bound.
    ///
    /// # Returns
    ///
    /// The clamped value.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::Real;
    ///
    /// assert_eq!(Real::clamp(3.0_f64, -1.0, 1.0), 1.0);
    /// assert_eq!(Real::clamp(-3.0_f32, -1.0, 1.0), -1.0);
    /// ```
    #[must_use]
    fn clamp(self, lower: Self, upper: Self) -> Self {
        Real::min(Real::max(self, lower), upper)
    }

    /// Returns the square root, NaN for a negative input.
    ///
    /// Needs the `std` or `libm` feature.
    ///
    /// # Returns
    ///
    /// $\sqrt{x}$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::Real;
    ///
    /// assert_eq!(Real::sqrt(4.0_f64), 2.0);
    /// ```
    #[cfg(any(feature = "std", feature = "libm"))]
    #[must_use]
    fn sqrt(self) -> Self;

    /// Returns the exponential, $e^x$.
    ///
    /// Needs the `std` or `libm` feature.
    ///
    /// # Returns
    ///
    /// $e^x$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::Real;
    ///
    /// assert_eq!(Real::exp(0.0_f64), 1.0);
    /// ```
    #[cfg(any(feature = "std", feature = "libm"))]
    #[must_use]
    fn exp(self) -> Self;

    /// Returns the tangent of an angle in radians.
    ///
    /// Needs the `std` or `libm` feature.
    ///
    /// # Returns
    ///
    /// $\tan x$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::Real;
    ///
    /// assert_eq!(Real::tan(0.0_f32), 0.0);
    /// ```
    #[cfg(any(feature = "std", feature = "libm"))]
    #[must_use]
    fn tan(self) -> Self;
}

/// Implements [`Real`] for a primitive float. The identifiers name the `libm` functions of that
/// width (`sqrtf` for `f32`, `sqrt` for `f64`).
macro_rules! impl_real {
    ($float:ty, $float_mod:ident, $sqrt:ident, $exp:ident, $tan:ident) => {
        impl Real for $float {
            const ZERO: Self = 0.0;
            const ONE: Self = 1.0;
            const HALF: Self = 0.5;
            const PI: Self = core::$float_mod::consts::PI;

            fn abs(self) -> Self {
                <$float>::abs(self)
            }

            fn is_finite(self) -> bool {
                <$float>::is_finite(self)
            }

            fn min(self, other: Self) -> Self {
                <$float>::min(self, other)
            }

            fn max(self, other: Self) -> Self {
                <$float>::max(self, other)
            }

            #[cfg(feature = "std")]
            fn sqrt(self) -> Self {
                <$float>::sqrt(self)
            }

            #[cfg(all(not(feature = "std"), feature = "libm"))]
            fn sqrt(self) -> Self {
                libm::$sqrt(self)
            }

            #[cfg(feature = "std")]
            fn exp(self) -> Self {
                <$float>::exp(self)
            }

            #[cfg(all(not(feature = "std"), feature = "libm"))]
            fn exp(self) -> Self {
                libm::$exp(self)
            }

            #[cfg(feature = "std")]
            fn tan(self) -> Self {
                <$float>::tan(self)
            }

            #[cfg(all(not(feature = "std"), feature = "libm"))]
            fn tan(self) -> Self {
                libm::$tan(self)
            }
        }
    };
}

impl_real!(f32, f32, sqrtf, expf, tanf);
impl_real!(f64, f64, sqrt, exp, tan);

#[cfg(test)]
mod tests {
    use super::Real;

    fn checks<T: Real>() {
        assert_eq!(T::ZERO + T::ONE, T::ONE);
        assert_eq!(T::HALF + T::HALF, T::ONE);
        assert!(T::PI > T::ONE + T::ONE && T::PI < T::ONE + T::ONE + T::ONE + T::HALF);
        assert_eq!(Real::abs(-T::ONE), T::ONE);
        assert_eq!(Real::min(T::ZERO, T::ONE), T::ZERO);
        assert_eq!(Real::max(T::ZERO, T::ONE), T::ONE);
        assert_eq!(Real::clamp(T::ONE + T::ONE, -T::ONE, T::ONE), T::ONE);
        assert_eq!(Real::clamp(T::HALF, -T::ONE, T::ONE), T::HALF);
        assert!(Real::is_finite(T::ONE));
        let infinity = T::ONE / T::ZERO;
        assert!(!Real::is_finite(infinity));
        assert!(!Real::is_finite(infinity * T::ZERO));
    }

    #[test]
    fn f32_basics() {
        checks::<f32>();
    }

    #[test]
    fn f64_basics() {
        checks::<f64>();
    }

    #[cfg(any(feature = "std", feature = "libm"))]
    #[test]
    fn transcendentals() {
        assert_eq!(Real::sqrt(9.0_f32), 3.0);
        assert_eq!(Real::sqrt(9.0_f64), 3.0);
        assert!((Real::exp(1.0_f64) - core::f64::consts::E).abs() < 1e-15);
        assert!((Real::exp(1.0_f32) - core::f32::consts::E).abs() < 1e-6);
        assert!((Real::tan(core::f64::consts::FRAC_PI_4) - 1.0).abs() < 1e-15);
        assert!((Real::tan(core::f32::consts::FRAC_PI_4) - 1.0).abs() < 1e-6);
    }
}
