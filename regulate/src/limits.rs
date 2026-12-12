//! Output limits shared by every controller that commands an actuator.
//!
//! Saturation is part of the control law (see docs/design.md), so controllers take an
//! [`OutputLimits`] at construction and clamp their command to it:
//!
//! ```math
//! u_{\min} \le u_k \le u_{\max}
//! ```
//!
//! # Examples
//!
//! ```
//! use regulate::{ControlError, OutputLimits};
//!
//! let limits = OutputLimits::new(-1.0, 1.0)?;
//! assert_eq!(limits.clamp(2.5), 1.0);
//! assert_eq!(OutputLimits::new(1.0, -1.0), Err(ControlError::InvalidParameter));
//! # Ok::<(), ControlError>(())
//! ```

use crate::{ControlError, Real};

/// A closed interval $[u_{\min}, u_{\max}]$ that a command is clamped to.
///
/// # Invariant
///
/// Both bounds are finite and $u_{\min} < u_{\max}$.
///
/// # Examples
///
/// ```
/// use regulate::{ControlError, OutputLimits};
///
/// let limits = OutputLimits::new(0.0_f32, 12.0)?;
/// assert_eq!(limits.lower(), 0.0);
/// assert_eq!(limits.upper(), 12.0);
/// # Ok::<(), ControlError>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(
    feature = "serde",
    serde(
        try_from = "OutputLimitsFields<T>",
        bound(deserialize = "T: serde::Deserialize<'de>")
    )
)]
pub struct OutputLimits<T: Real> {
    lower: T,
    upper: T,
}

/// The serialized fields of [`OutputLimits`], checked by its constructor on the way in.
#[cfg(feature = "serde")]
#[derive(serde::Deserialize)]
struct OutputLimitsFields<T> {
    lower: T,
    upper: T,
}

#[cfg(feature = "serde")]
impl<T: Real> TryFrom<OutputLimitsFields<T>> for OutputLimits<T> {
    type Error = ControlError;

    fn try_from(fields: OutputLimitsFields<T>) -> Result<Self, ControlError> {
        Self::new(fields.lower, fields.upper)
    }
}

impl<T: Real> OutputLimits<T> {
    /// Creates limits $[u_{\min}, u_{\max}]$.
    ///
    /// # Arguments
    ///
    /// * `lower` - The lower bound $u_{\min}$.
    /// * `upper` - The upper bound $u_{\max}$.
    ///
    /// # Returns
    ///
    /// The limits.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if a bound is NaN or $\pm\infty$, and
    /// [`ControlError::InvalidParameter`] if $u_{\min} \ge u_{\max}$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::{ControlError, OutputLimits};
    ///
    /// assert!(OutputLimits::new(-1.0, 1.0).is_ok());
    /// assert_eq!(OutputLimits::new(0.0, 0.0), Err(ControlError::InvalidParameter));
    /// assert_eq!(OutputLimits::new(0.0, f64::INFINITY), Err(ControlError::NonFinite));
    /// ```
    pub fn new(lower: T, upper: T) -> Result<Self, ControlError> {
        if !lower.is_finite() || !upper.is_finite() {
            return Err(ControlError::NonFinite);
        }
        if lower >= upper {
            return Err(ControlError::InvalidParameter);
        }
        Ok(Self { lower, upper })
    }

    /// Creates symmetric limits $[-a, a]$.
    ///
    /// # Arguments
    ///
    /// * `magnitude` - The bound $a$.
    ///
    /// # Returns
    ///
    /// The limits.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if $a$ is NaN or $\pm\infty$, and
    /// [`ControlError::InvalidParameter`] if $a \le 0$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::{ControlError, OutputLimits};
    ///
    /// assert_eq!(OutputLimits::symmetric(2.0)?, OutputLimits::new(-2.0, 2.0)?);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn symmetric(magnitude: T) -> Result<Self, ControlError> {
        Self::new(-magnitude, magnitude)
    }

    /// Returns the lower bound $u_{\min}$.
    ///
    /// # Returns
    ///
    /// $u_{\min}$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::{ControlError, OutputLimits};
    ///
    /// assert_eq!(OutputLimits::new(-3.0, 1.0)?.lower(), -3.0);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn lower(&self) -> T {
        self.lower
    }

    /// Returns the upper bound $u_{\max}$.
    ///
    /// # Returns
    ///
    /// $u_{\max}$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::{ControlError, OutputLimits};
    ///
    /// assert_eq!(OutputLimits::new(-3.0, 1.0)?.upper(), 1.0);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn upper(&self) -> T {
        self.upper
    }

    /// Clamps a value to the limits.
    ///
    /// # Arguments
    ///
    /// * `value` - The unclamped command $u$.
    ///
    /// # Returns
    ///
    /// $\min(\max(u, u_{\min}), u_{\max})$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::{ControlError, OutputLimits};
    ///
    /// let limits = OutputLimits::new(-1.0, 1.0)?;
    /// assert_eq!(limits.clamp(-4.0), -1.0);
    /// assert_eq!(limits.clamp(0.5), 0.5);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn clamp(&self, value: T) -> T {
        Real::clamp(value, self.lower, self.upper)
    }

    /// Returns `true` if the value lies within the limits.
    ///
    /// # Arguments
    ///
    /// * `value` - The value to test.
    ///
    /// # Returns
    ///
    /// Whether $u_{\min} \le u \le u_{\max}$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::{ControlError, OutputLimits};
    ///
    /// let limits = OutputLimits::new(-1.0, 1.0)?;
    /// assert!(limits.contains(1.0));
    /// assert!(!limits.contains(1.5));
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn contains(&self, value: T) -> bool {
        self.lower <= value && value <= self.upper
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_bad_bounds() {
        assert_eq!(OutputLimits::new(f64::NAN, 1.0), Err(ControlError::NonFinite));
        assert_eq!(OutputLimits::new(-1.0, f64::NAN), Err(ControlError::NonFinite));
        assert_eq!(OutputLimits::new(2.0_f32, 1.0), Err(ControlError::InvalidParameter));
        assert_eq!(OutputLimits::symmetric(-1.0), Err(ControlError::InvalidParameter));
    }

    #[test]
    fn clamps_and_contains() {
        let limits = OutputLimits::new(-2.0, 3.0).unwrap();
        assert_eq!(limits.clamp(5.0), 3.0);
        assert_eq!(limits.clamp(-5.0), -2.0);
        assert_eq!(limits.clamp(0.0), 0.0);
        assert!(limits.contains(-2.0));
        assert!(!limits.contains(-2.1));
        assert_eq!((limits.lower(), limits.upper()), (-2.0, 3.0));
    }
}
