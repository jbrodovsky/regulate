//! Errors returned by controllers.
//!
//! The core never panics; every failure (a non-finite measurement or gain, an invalid parameter
//! such as a lower limit above the upper one, a mismatched `Dyn` dimension) comes back as a
//! [`ControlError`].
//!
//! # Invariant
//!
//! A controller that returns `Err` leaves its internal state (integrator, filter memory, previous
//! error) unchanged, so the caller can hold the last command or switch to a fallback and carry on.
//!
//! # For implementors
//!
//! Compute every intermediate (integrator update, filtered derivative, saturated output) into
//! temporaries and assign to `self` only after the last fallible step. Never write a partial
//! result into the controller state.
//!
//! # Examples
//!
//! Output limits $u_{\min} \le u \le u_{\max}$ only make sense when $u_{\min} \le u_{\max}$; a
//! constructor reports a bad pair instead of panicking:
//!
//! ```
//! use regulate::ControlError;
//!
//! fn limits(lower: f64, upper: f64) -> Result<(f64, f64), ControlError> {
//!     if lower <= upper {
//!         Ok((lower, upper))
//!     } else {
//!         Err(ControlError::InvalidParameter)
//!     }
//! }
//!
//! assert_eq!(limits(-1.0, 1.0), Ok((-1.0, 1.0)));
//! assert_eq!(limits(1.0, -1.0), Err(ControlError::InvalidParameter));
//! ```

/// Why a controller step or constructor failed.
///
/// A controller that returns `Err` leaves its state unchanged (see the [module docs](self)).
///
/// The enum is `#[non_exhaustive]`: new failure modes (for example a Riccati iteration that fails
/// to converge) are added by the controllers that need them, without a breaking change.
///
/// # Examples
///
/// ```
/// use regulate::ControlError;
///
/// let mismatch = ControlError::DimensionMismatch { expected: 3, found: 4 };
/// assert_eq!(mismatch.to_string(), "dimension mismatch: expected 3, found 4");
/// assert_eq!(ControlError::NonFinite.to_string(), "non-finite value encountered");
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum ControlError {
    /// A NaN or ±∞ appeared in a setpoint, measurement, gain or the controller state.
    NonFinite,
    /// A parameter is outside its valid range.
    ///
    /// For example a non-positive time step, a negative derivative-filter time constant, or a
    /// lower output limit above the upper one.
    InvalidParameter,
    /// A `Dyn`-sized vector or matrix does not match the expected dimension.
    DimensionMismatch {
        /// The dimension the controller expected (usually the state or input dimension).
        expected: usize,
        /// The dimension it was given.
        found: usize,
    },
    /// An iterative solver did not converge.
    ///
    /// Raised when a solver (for example the Riccati equation) exceeds its iteration bound,
    /// diverges, or hits a singular intermediate matrix.
    NotConverged,
}

impl core::fmt::Display for ControlError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::NonFinite => write!(f, "non-finite value encountered"),
            Self::InvalidParameter => write!(f, "parameter is outside its valid range"),
            Self::DimensionMismatch { expected, found } => {
                write!(f, "dimension mismatch: expected {expected}, found {found}")
            }
            Self::NotConverged => write!(f, "iterative solver did not converge"),
        }
    }
}

impl core::error::Error for ControlError {}

#[cfg(test)]
mod tests {
    use super::ControlError;
    use core::error::Error;

    const ALL: [ControlError; 4] = [
        ControlError::NonFinite,
        ControlError::InvalidParameter,
        ControlError::DimensionMismatch { expected: 3, found: 4 },
        ControlError::NotConverged,
    ];

    #[test]
    fn display() {
        assert_eq!(ControlError::NonFinite.to_string(), "non-finite value encountered");
        assert_eq!(
            ControlError::InvalidParameter.to_string(),
            "parameter is outside its valid range"
        );
        assert_eq!(
            ControlError::DimensionMismatch { expected: 3, found: 4 }.to_string(),
            "dimension mismatch: expected 3, found 4"
        );
        assert_eq!(
            ControlError::NotConverged.to_string(),
            "iterative solver did not converge"
        );
    }

    #[test]
    fn messages_are_distinct() {
        for (i, a) in ALL.iter().enumerate() {
            for b in &ALL[i + 1..] {
                assert_ne!(a.to_string(), b.to_string());
            }
        }
    }

    #[test]
    fn is_an_error_without_source() {
        for e in &ALL {
            let e: &dyn Error = e;
            assert!(e.source().is_none());
        }
    }

    /// Controllers move errors across threads and into `Box<dyn Error>`; keep it cheap and portable.
    #[test]
    fn is_copy_send_sync_static() {
        const fn assert_bounds<T: Copy + Send + Sync + 'static + Error>() {}
        assert_bounds::<ControlError>();
    }
}
