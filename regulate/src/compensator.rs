//! Classical compensators: lead-lag and notch filters.
//!
//! Both are discretized from their continuous transfer functions with the Tustin (bilinear)
//! transform, prewarped so the discrete filter matches the continuous one exactly at a chosen
//! frequency $\omega_0$:
//!
//! ```math
//! s \leftarrow c \, \frac{1 - z^{-1}}{1 + z^{-1}}, \qquad
//! c = \frac{\omega_0}{\tan(\omega_0 \Delta t / 2)}
//! ```
//!
//! Like every block in this crate they take the time step on each update. The coefficients are
//! recomputed only when the time step differs from the previous call, so a steady loop rate
//! costs no transcendental functions after the first update. The state holds past inputs and
//! outputs (direct form I), which stay meaningful when the coefficients change.
//!
//! The prewarp needs $\tan$, so this module needs the `std` or `libm` feature.
//!
//! Compensators shape a signal; they do not command an actuator, so they carry no output
//! limits. Saturate downstream, for example in the [`pid`](crate::pid) loop they feed.
//!
//! # Examples
//!
//! A lead compensator adds phase between its zero and pole; its DC gain is $k$:
//!
//! ```
//! use regulate::compensator::LeadLag;
//! use regulate::ControlError;
//!
//! let mut lead = LeadLag::new(2.0_f64, 1.0, 10.0)?;
//! let mut output = 0.0;
//! for _ in 0..10_000 {
//!     output = lead.update(1.0, 0.001)?;
//! }
//! assert!((output - 2.0).abs() < 1e-9);
//! # Ok::<(), ControlError>(())
//! ```

use crate::{ControlError, Real};

/// Returns the prewarped Tustin constant $c = \omega_0 / \tan(\omega_0 \Delta t / 2)$.
///
/// Rejects time steps at or beyond the Nyquist limit $\omega_0 \Delta t \ge \pi$.
fn tustin_constant<T: Real>(frequency: T, time_step: T) -> Result<T, ControlError> {
    if !time_step.is_finite() {
        return Err(ControlError::NonFinite);
    }
    if time_step <= T::ZERO || frequency * time_step >= T::PI {
        return Err(ControlError::InvalidParameter);
    }
    Ok(frequency / Real::tan(frequency * time_step * T::HALF))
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

/// First-order discrete coefficients, normalized so $a_0 = 1$.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
struct FirstOrder<T> {
    b0: T,
    b1: T,
    a1: T,
}

/// A lead-lag compensator $C(s) = k \frac{s/\omega_z + 1}{s/\omega_p + 1}$.
///
/// A lead (phase advance) has $\omega_z < \omega_p$, a lag has $\omega_z > \omega_p$. The DC
/// gain is $k$. The Tustin transform is prewarped at $\omega_0 = \sqrt{\omega_z \omega_p}$,
/// where a lead's phase peaks:
///
/// ```math
/// y_k = \frac{k (c/\omega_z + 1) x_k + k (1 - c/\omega_z) x_{k-1} - (1 - c/\omega_p) y_{k-1}}
///   {c/\omega_p + 1}
/// ```
///
/// # Examples
///
/// ```
/// use regulate::compensator::LeadLag;
/// use regulate::ControlError;
///
/// let lag = LeadLag::new(1.0_f32, 10.0, 1.0)?;
/// assert_eq!(lag.zero_frequency(), 10.0);
/// # Ok::<(), ControlError>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LeadLag<T: Real> {
    gain: T,
    zero_frequency: T,
    pole_frequency: T,
    coefficients: Option<(T, FirstOrder<T>)>,
    previous_input: T,
    previous_output: T,
}

impl<T: Real> LeadLag<T> {
    /// Creates a lead-lag compensator with zero state.
    ///
    /// # Arguments
    ///
    /// * `gain` - The DC gain $k$.
    /// * `zero_frequency` - The zero $\omega_z$, in rad/s.
    /// * `pole_frequency` - The pole $\omega_p$, in rad/s.
    ///
    /// # Returns
    ///
    /// The compensator.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if a parameter is NaN or $\pm\infty$, and
    /// [`ControlError::InvalidParameter`] if a frequency is not positive.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::compensator::LeadLag;
    /// use regulate::ControlError;
    ///
    /// assert!(LeadLag::new(1.0, 2.0, 20.0).is_ok());
    /// assert_eq!(LeadLag::new(1.0, 0.0, 20.0), Err(ControlError::InvalidParameter));
    /// ```
    pub fn new(gain: T, zero_frequency: T, pole_frequency: T) -> Result<Self, ControlError> {
        if !gain.is_finite() {
            return Err(ControlError::NonFinite);
        }
        Ok(Self {
            gain,
            zero_frequency: positive(zero_frequency)?,
            pole_frequency: positive(pole_frequency)?,
            coefficients: None,
            previous_input: T::ZERO,
            previous_output: T::ZERO,
        })
    }

    /// Returns the DC gain $k$.
    ///
    /// # Returns
    ///
    /// $k$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::compensator::LeadLag;
    /// # use regulate::ControlError;
    ///
    /// assert_eq!(LeadLag::new(3.0, 1.0, 10.0)?.gain(), 3.0);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn gain(&self) -> T {
        self.gain
    }

    /// Returns the zero frequency $\omega_z$, in rad/s.
    ///
    /// # Returns
    ///
    /// $\omega_z$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::compensator::LeadLag;
    /// # use regulate::ControlError;
    ///
    /// assert_eq!(LeadLag::new(3.0, 1.0, 10.0)?.zero_frequency(), 1.0);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn zero_frequency(&self) -> T {
        self.zero_frequency
    }

    /// Returns the pole frequency $\omega_p$, in rad/s.
    ///
    /// # Returns
    ///
    /// $\omega_p$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::compensator::LeadLag;
    /// # use regulate::ControlError;
    ///
    /// assert_eq!(LeadLag::new(3.0, 1.0, 10.0)?.pole_frequency(), 10.0);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn pole_frequency(&self) -> T {
        self.pole_frequency
    }

    /// Filters one sample.
    ///
    /// # Arguments
    ///
    /// * `input` - The input $x_k$.
    /// * `time_step` - The time $\Delta t_k$ since the previous update, in seconds.
    ///
    /// # Returns
    ///
    /// The output $y_k$.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if an input is NaN or $\pm\infty$ or the output would be, and
    /// [`ControlError::InvalidParameter`] if `time_step` is not positive or reaches the Nyquist
    /// limit $\sqrt{\omega_z \omega_p} \Delta t \ge \pi$. The state is unchanged on error.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::compensator::LeadLag;
    /// use regulate::ControlError;
    ///
    /// let mut lead = LeadLag::new(1.0, 1.0, 10.0)?;
    /// // A lead passes a step's high-frequency edge with gain ω_p / ω_z (here ~10).
    /// assert!(lead.update(1.0, 0.001)? > 9.0);
    /// assert_eq!(lead.update(1.0, 0.0), Err(ControlError::InvalidParameter));
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn update(&mut self, input: T, time_step: T) -> Result<T, ControlError> {
        if !input.is_finite() {
            return Err(ControlError::NonFinite);
        }
        let coefficients = self.coefficients_for(time_step)?;
        let output =
            coefficients.b0 * input + coefficients.b1 * self.previous_input - coefficients.a1 * self.previous_output;
        if !output.is_finite() {
            return Err(ControlError::NonFinite);
        }
        self.coefficients = Some((time_step, coefficients));
        self.previous_input = input;
        self.previous_output = output;
        Ok(output)
    }

    /// Clears the filter memory to zero. Parameters are kept.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::compensator::LeadLag;
    /// use regulate::ControlError;
    ///
    /// let mut lead = LeadLag::new(1.0, 1.0, 10.0)?;
    /// let first = lead.update(1.0, 0.01)?;
    /// lead.update(1.0, 0.01)?;
    /// lead.reset();
    /// assert_eq!(lead.update(1.0, 0.01)?, first);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn reset(&mut self) {
        self.previous_input = T::ZERO;
        self.previous_output = T::ZERO;
    }

    /// Returns the cached coefficients if the time step is unchanged, else computes them.
    fn coefficients_for(&self, time_step: T) -> Result<FirstOrder<T>, ControlError> {
        match self.coefficients {
            Some((cached_step, coefficients)) if cached_step == time_step => Ok(coefficients),
            _ => self.compute_coefficients(time_step),
        }
    }

    /// Computes the prewarped Tustin coefficients for one time step.
    fn compute_coefficients(&self, time_step: T) -> Result<FirstOrder<T>, ControlError> {
        let prewarp = Real::sqrt(self.zero_frequency * self.pole_frequency);
        let c = tustin_constant(prewarp, time_step)?;
        let zero_ratio = c / self.zero_frequency;
        let pole_ratio = c / self.pole_frequency;
        let a0 = pole_ratio + T::ONE;
        Ok(FirstOrder {
            b0: self.gain * (zero_ratio + T::ONE) / a0,
            b1: self.gain * (T::ONE - zero_ratio) / a0,
            a1: (T::ONE - pole_ratio) / a0,
        })
    }
}

/// Second-order discrete coefficients, normalized so $a_0 = 1$.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
struct SecondOrder<T> {
    b0: T,
    b1: T,
    b2: T,
    a1: T,
    a2: T,
}

/// A notch filter that removes a narrow band around $\omega_n$.
///
/// ```math
/// N(s) = \frac{s^2 + 2 d \zeta \omega_n s + \omega_n^2}{s^2 + 2 \zeta \omega_n s + \omega_n^2}
/// ```
///
/// The width damping $\zeta$ sets how wide the notch is, and the depth $d \in [0, 1)$ sets the
/// gain left at $\omega_n$ (exactly $d$; $d = 0$ removes it completely). The gain is $1$ far from
/// $\omega_n$. The Tustin transform is prewarped at $\omega_n$, so the notch stays centred.
///
/// # Examples
///
/// ```
/// use regulate::compensator::Notch;
/// use regulate::ControlError;
///
/// let notch = Notch::new(2.0 * core::f64::consts::PI * 50.0, 0.1, 0.0)?;
/// assert_eq!(notch.depth(), 0.0);
/// # Ok::<(), ControlError>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Notch<T: Real> {
    center_frequency: T,
    width: T,
    depth: T,
    coefficients: Option<(T, SecondOrder<T>)>,
    previous_inputs: [T; 2],
    previous_outputs: [T; 2],
}

impl<T: Real> Notch<T> {
    /// Creates a notch filter with zero state.
    ///
    /// # Arguments
    ///
    /// * `center_frequency` - The notch frequency $\omega_n$, in rad/s.
    /// * `width` - The width damping $\zeta > 0$; larger is wider.
    /// * `depth` - The gain $d \in [0, 1)$ left at $\omega_n$.
    ///
    /// # Returns
    ///
    /// The filter.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if a parameter is NaN or $\pm\infty$, and
    /// [`ControlError::InvalidParameter`] if $\omega_n \le 0$, $\zeta \le 0$, or $d$ is outside
    /// $[0, 1)$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::compensator::Notch;
    /// use regulate::ControlError;
    ///
    /// assert!(Notch::new(100.0, 0.2, 0.1).is_ok());
    /// assert_eq!(Notch::new(100.0, 0.2, 1.0), Err(ControlError::InvalidParameter));
    /// ```
    pub fn new(center_frequency: T, width: T, depth: T) -> Result<Self, ControlError> {
        if !depth.is_finite() {
            return Err(ControlError::NonFinite);
        }
        let center_frequency = positive(center_frequency)?;
        let width = positive(width)?;
        if depth < T::ZERO || depth >= T::ONE {
            return Err(ControlError::InvalidParameter);
        }
        Ok(Self {
            center_frequency,
            width,
            depth,
            coefficients: None,
            previous_inputs: [T::ZERO; 2],
            previous_outputs: [T::ZERO; 2],
        })
    }

    /// Returns the notch frequency $\omega_n$, in rad/s.
    ///
    /// # Returns
    ///
    /// $\omega_n$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::compensator::Notch;
    /// # use regulate::ControlError;
    ///
    /// assert_eq!(Notch::new(100.0, 0.2, 0.1)?.center_frequency(), 100.0);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn center_frequency(&self) -> T {
        self.center_frequency
    }

    /// Returns the width damping $\zeta$.
    ///
    /// # Returns
    ///
    /// $\zeta$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::compensator::Notch;
    /// # use regulate::ControlError;
    ///
    /// assert_eq!(Notch::new(100.0, 0.2, 0.1)?.width(), 0.2);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn width(&self) -> T {
        self.width
    }

    /// Returns the depth $d$, the gain left at $\omega_n$.
    ///
    /// # Returns
    ///
    /// $d$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::compensator::Notch;
    /// # use regulate::ControlError;
    ///
    /// assert_eq!(Notch::new(100.0, 0.2, 0.1)?.depth(), 0.1);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn depth(&self) -> T {
        self.depth
    }

    /// Filters one sample.
    ///
    /// # Arguments
    ///
    /// * `input` - The input $x_k$.
    /// * `time_step` - The time $\Delta t_k$ since the previous update, in seconds.
    ///
    /// # Returns
    ///
    /// The output $y_k$.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if an input is NaN or $\pm\infty$ or the output would be, and
    /// [`ControlError::InvalidParameter`] if `time_step` is not positive or reaches the Nyquist
    /// limit $\omega_n \Delta t \ge \pi$. The state is unchanged on error.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::compensator::Notch;
    /// use regulate::ControlError;
    ///
    /// let mut notch = Notch::new(100.0_f64, 0.5, 0.0)?;
    /// let mut output = 0.0;
    /// for _ in 0..10_000 {
    ///     output = notch.update(1.0, 0.001)?; // DC passes with unit gain
    /// }
    /// assert!((output - 1.0).abs() < 1e-9);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn update(&mut self, input: T, time_step: T) -> Result<T, ControlError> {
        if !input.is_finite() {
            return Err(ControlError::NonFinite);
        }
        let coefficients = self.coefficients_for(time_step)?;
        let [input_1, input_2] = self.previous_inputs;
        let [output_1, output_2] = self.previous_outputs;
        let output = coefficients.b0 * input + coefficients.b1 * input_1 + coefficients.b2 * input_2
            - coefficients.a1 * output_1
            - coefficients.a2 * output_2;
        if !output.is_finite() {
            return Err(ControlError::NonFinite);
        }
        self.coefficients = Some((time_step, coefficients));
        self.previous_inputs = [input, input_1];
        self.previous_outputs = [output, output_1];
        Ok(output)
    }

    /// Clears the filter memory to zero. Parameters are kept.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::compensator::Notch;
    /// use regulate::ControlError;
    ///
    /// let mut notch = Notch::new(100.0, 0.5, 0.0)?;
    /// let first = notch.update(1.0, 0.001)?;
    /// notch.update(1.0, 0.001)?;
    /// notch.reset();
    /// assert_eq!(notch.update(1.0, 0.001)?, first);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn reset(&mut self) {
        self.previous_inputs = [T::ZERO; 2];
        self.previous_outputs = [T::ZERO; 2];
    }

    /// Returns the cached coefficients if the time step is unchanged, else computes them.
    fn coefficients_for(&self, time_step: T) -> Result<SecondOrder<T>, ControlError> {
        match self.coefficients {
            Some((cached_step, coefficients)) if cached_step == time_step => Ok(coefficients),
            _ => self.compute_coefficients(time_step),
        }
    }

    /// Computes the prewarped Tustin coefficients for one time step.
    ///
    /// With $q = z^{-1}$, each quadratic $s^2 + 2 \zeta \omega s + \omega^2$ becomes
    /// $(c^2 + 2 \zeta \omega c + \omega^2) + 2 (\omega^2 - c^2) q + (c^2 - 2 \zeta \omega c + \omega^2) q^2$.
    fn compute_coefficients(&self, time_step: T) -> Result<SecondOrder<T>, ControlError> {
        let frequency = self.center_frequency;
        let c = tustin_constant(frequency, time_step)?;
        let c_squared = c * c;
        let frequency_squared = frequency * frequency;
        let middle = (T::ONE + T::ONE) * (frequency_squared - c_squared);
        let pole_term = (T::ONE + T::ONE) * self.width * frequency * c;
        let zero_term = self.depth * pole_term;
        let a0 = c_squared + pole_term + frequency_squared;
        Ok(SecondOrder {
            b0: (c_squared + zero_term + frequency_squared) / a0,
            b1: middle / a0,
            b2: (c_squared - zero_term + frequency_squared) / a0,
            a1: middle / a0,
            a2: (c_squared - pole_term + frequency_squared) / a0,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Runs a sine through a filter and returns the steady-state amplitude ratio.
    fn sine_gain(mut filter: impl FnMut(f64) -> f64, frequency: f64, time_step: f64) -> f64 {
        let steps = 200_000;
        let mut peak: f64 = 0.0;
        for k in 0..steps {
            let time = f64::from(k) * time_step;
            let output = filter((frequency * time).sin());
            if k > steps / 2 {
                peak = peak.max(output.abs());
            }
        }
        peak
    }

    #[test]
    fn lead_lag_matches_continuous_gain_at_prewarp_frequency() {
        let (zero, pole) = (2.0_f64, 50.0);
        let mut lead = LeadLag::new(1.0, zero, pole).unwrap();
        let prewarp = (zero * pole).sqrt();
        let time_step = 0.01; // Coarse, so an unwarped Tustin would visibly miss.
        let gain = sine_gain(|x| lead.update(x, time_step).unwrap(), prewarp, time_step);
        let continuous = ((1.0 + (prewarp / zero).powi(2)) / (1.0 + (prewarp / pole).powi(2))).sqrt();
        assert!((gain - continuous).abs() < 1e-3 * continuous, "{gain} vs {continuous}");
    }

    #[test]
    fn notch_removes_center_frequency_and_passes_others() {
        let center = 2.0 * core::f64::consts::PI * 50.0;
        let time_step = 1e-3;
        let mut notch = Notch::new(center, 0.3, 0.0).unwrap();
        let at_center = sine_gain(|x| notch.update(x, time_step).unwrap(), center, time_step);
        assert!(at_center < 1e-3, "{at_center}");
        notch.reset();
        let far = sine_gain(|x| notch.update(x, time_step).unwrap(), center / 20.0, time_step);
        assert!((far - 1.0).abs() < 1e-2, "{far}");
    }

    #[test]
    fn notch_depth_sets_residual_gain() {
        let center = 300.0;
        let time_step = 1e-3;
        let mut notch = Notch::new(center, 0.3, 0.25).unwrap();
        let gain = sine_gain(|x| notch.update(x, time_step).unwrap(), center, time_step);
        assert!((gain - 0.25).abs() < 1e-3, "{gain}");
    }

    #[test]
    fn coefficients_follow_the_time_step() {
        let mut lead = LeadLag::new(1.0_f64, 1.0, 10.0).unwrap();
        lead.update(1.0, 0.01).unwrap();
        let cached = lead.coefficients;
        lead.update(1.0, 0.01).unwrap();
        assert_eq!(lead.coefficients, cached);
        lead.update(1.0, 0.02).unwrap();
        assert_ne!(lead.coefficients, cached);
        assert_eq!(lead.coefficients.map(|(step, _)| step), Some(0.02));
    }

    #[test]
    fn errors_leave_state_unchanged() {
        let mut lead = LeadLag::new(1.0_f64, 1.0, 10.0).unwrap();
        lead.update(0.5, 0.01).unwrap();
        let before = lead;
        assert_eq!(lead.update(f64::NAN, 0.01), Err(ControlError::NonFinite));
        assert_eq!(lead.update(1.0, f64::INFINITY), Err(ControlError::NonFinite));
        assert_eq!(lead.update(1.0, -0.01), Err(ControlError::InvalidParameter));
        // sqrt(1·10)·Δt ≥ π: beyond Nyquist.
        assert_eq!(lead.update(1.0, 1.0), Err(ControlError::InvalidParameter));
        assert_eq!(lead.update(f64::MAX, 0.01), Err(ControlError::NonFinite));
        assert_eq!(lead, before);

        let mut notch = Notch::new(100.0_f64, 0.2, 0.0).unwrap();
        notch.update(0.5, 0.001).unwrap();
        let before = notch;
        assert_eq!(notch.update(f64::NAN, 0.001), Err(ControlError::NonFinite));
        assert_eq!(notch.update(1.0, 0.0), Err(ControlError::InvalidParameter));
        assert_eq!(notch.update(1.0, 0.04), Err(ControlError::InvalidParameter));
        assert_eq!(notch, before);
    }

    #[test]
    fn constructors_validate() {
        assert_eq!(LeadLag::new(f64::NAN, 1.0, 1.0), Err(ControlError::NonFinite));
        assert_eq!(LeadLag::new(1.0, 1.0, f64::INFINITY), Err(ControlError::NonFinite));
        assert_eq!(LeadLag::new(1.0, 1.0, -1.0), Err(ControlError::InvalidParameter));
        assert_eq!(Notch::new(1.0, 0.1, f64::NAN), Err(ControlError::NonFinite));
        assert_eq!(Notch::new(0.0, 0.1, 0.0), Err(ControlError::InvalidParameter));
        assert_eq!(Notch::new(1.0, 0.0, 0.0), Err(ControlError::InvalidParameter));
        assert_eq!(Notch::new(1.0, 0.1, -0.1), Err(ControlError::InvalidParameter));
    }

    #[test]
    fn accessors_and_f32() {
        let lead = LeadLag::new(2.0_f32, 1.0, 10.0).unwrap();
        assert_eq!(
            (lead.gain(), lead.zero_frequency(), lead.pole_frequency()),
            (2.0, 1.0, 10.0)
        );
        let mut notch = Notch::new(100.0_f32, 0.2, 0.1).unwrap();
        assert_eq!(
            (notch.center_frequency(), notch.width(), notch.depth()),
            (100.0, 0.2, 0.1)
        );
        assert!(notch.update(1.0, 0.001).unwrap().is_finite());
    }
}
