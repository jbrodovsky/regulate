//! Filters and classical compensators.
//!
//! - [`LowPass`] and [`SecondOrderLowPass`] take the noise out of a measurement.
//! - [`FilteredDerivative`] turns a measurement into its rate.
//! - [`LeadLag`] adds phase or low-frequency gain to a loop.
//! - [`Notch`] removes one frequency.
//!
//! To ramp a setpoint, see [`limits::RateLimiter`](crate::limits::RateLimiter).
//!
//! All are discretized from their continuous transfer functions with the Tustin (bilinear)
//! transform, prewarped so the discrete filter matches the continuous one exactly at a chosen
//! frequency $\omega_0$ (for the derivative, its lag alone):
//!
//! ```math
//! s \leftarrow c \, \frac{1 - z^{-1}}{1 + z^{-1}}, \qquad
//! c = \frac{\omega_0}{\tan(\omega_0 \Delta t / 2)}
//! ```
//!
//! Like every block in this crate they take the time step on each update. The coefficients are
//! recomputed only when the time step differs from the previous call, so a steady loop rate
//! costs no transcendental functions after the first update. The state holds past signals, which
//! stay meaningful when the coefficients change: the last input and output of a first-order
//! filter, and the outputs of the two integrators of a second-order one.
//!
//! The prewarp needs $\tan$, so this module needs the `std` or `libm` feature.
//!
//! These blocks shape a signal; they do not command an actuator, so they carry no output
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

/// Returns $t = \tan(\omega_0 \Delta t / 2)$, so that the prewarped Tustin constant is
/// $c = \omega_0 / t$.
///
/// The filters work with $t$ rather than $c$, which overflows or is infinite over small time
/// steps. $t$ only falls to zero there, where their coefficients have finite limits.
///
/// Rejects time steps at or beyond the Nyquist limit $\omega_0 \Delta t \ge \pi$.
fn tustin_tangent<T: Real>(frequency: T, time_step: T) -> Result<T, ControlError> {
    if !time_step.is_finite() {
        return Err(ControlError::NonFinite);
    }
    if time_step <= T::ZERO || frequency * time_step >= T::PI {
        return Err(ControlError::InvalidParameter);
    }
    Ok(Real::tan(frequency * time_step * T::HALF))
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

/// The memory of a first-order filter in direct form I, with its coefficients cached.
///
/// ```math
/// y_k = b_0 x_k + b_1 x_{k-1} - a_1 y_{k-1}
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
struct FirstOrderMemory<T: Real> {
    /// The time step the coefficients were computed for, and the coefficients.
    coefficients: Option<(T, FirstOrder<T>)>,
    previous_input: T,
    previous_output: T,
}

impl<T: Real> FirstOrderMemory<T> {
    /// Returns a filter at zero, with no coefficients yet.
    const fn new() -> Self {
        Self {
            coefficients: None,
            previous_input: T::ZERO,
            previous_output: T::ZERO,
        }
    }

    /// Filters one sample, computing the coefficients only if the time step has changed.
    fn update(
        &mut self,
        input: T,
        time_step: T,
        compute: impl FnOnce(T) -> Result<FirstOrder<T>, ControlError>,
    ) -> Result<T, ControlError> {
        if !input.is_finite() {
            return Err(ControlError::NonFinite);
        }
        let coefficients = match self.coefficients {
            Some((cached_step, coefficients)) if cached_step == time_step => coefficients,
            _ => compute(time_step)?,
        };
        let output =
            coefficients.b0 * input + coefficients.b1 * self.previous_input - coefficients.a1 * self.previous_output;
        if !output.is_finite() {
            return Err(ControlError::NonFinite);
        }
        self.coefficients = Some((time_step, coefficients));
        self.settle_at(input, output);
        Ok(output)
    }

    /// Sets the past input and output.
    const fn settle_at(&mut self, input: T, output: T) {
        self.previous_input = input;
        self.previous_output = output;
    }
}

/// The coefficients of a [`SecondOrderMemory`] for one time step.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
struct SecondOrder<T> {
    /// $t = \tan(\omega \Delta t / 2)$, the gain of each integrator.
    tangent: T,
    /// $t + 2 \zeta$, how much of the band-pass signal is fed back.
    feedback: T,
    /// $1 + 2 \zeta t + t^2$.
    divisor: T,
}

/// What the signals inside a [`SecondOrderMemory`] are scaled by: $2^{-10}$.
///
/// They can be larger than the input and the output. For instance, the high-pass signal is twice the
/// input when that jumps from one end of its range to the other, and a small damping lets all three
/// resonate. The scale keeps them from overflowing up to a gain of about 1000, and as a power of two it
/// costs no accuracy unless the input is within that factor of the smallest normal number.
fn headroom<T: Real>() -> T {
    let quarter = T::HALF * T::HALF;
    let sixteenth = quarter * quarter;
    sixteenth * sixteenth * quarter
}

/// The three signals that a second-order filter splits its input into.
///
/// Over the denominator $s^2 + 2 \zeta \omega s + \omega^2$, their numerators are $s^2$,
/// $\omega s$ and $\omega^2$. The input is $x = h + 2 \zeta b + l$.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Bands<T> {
    /// The high-pass signal $h$.
    high: T,
    /// The band-pass signal $b = \omega \int h \, dt$.
    band: T,
    /// The low-pass signal $l = \omega \int b \, dt$.
    low: T,
}

impl<T: Real> Bands<T> {
    /// Returns the signals at rest under a constant input.
    const fn settled_at(value: T) -> Self {
        Self {
            high: T::ZERO,
            band: T::ZERO,
            low: value,
        }
    }

    /// Returns `true` if every signal is finite.
    fn is_finite(&self) -> bool {
        self.high.is_finite() && self.band.is_finite() && self.low.is_finite()
    }
}

/// The memory of a second-order filter in state-variable form, with its coefficients cached.
///
/// Two integrators in a row, both with the trapezoidal rule, which is the Tustin transform:
///
/// ```math
/// \begin{aligned}
/// b_k &= b_{k-1} + t (h_{k-1} + h_k) \\
/// l_k &= l_{k-1} + t (b_{k-1} + b_k) \\
/// h_k &= x_k - 2 \zeta b_k - l_k
/// \end{aligned}
/// ```
///
/// A direct form has the same transfer function, but its gain at DC is a ratio of sums that nearly
/// cancel when $t$ is small. In `f32` those sums are all rounding error at a few thousand samples
/// per period. Here an input that stays constant is a rest point whatever the rounding of $t$. The
/// error left in `f32` after a step is about $10^{-8}$ times the samples per period.
#[derive(Debug, Clone, Copy, PartialEq)]
struct SecondOrderMemory<T: Real> {
    /// The time step the coefficients were computed for, and the coefficients.
    coefficients: Option<(T, SecondOrder<T>)>,
    /// The signals after the last step, scaled by [`headroom`].
    previous: Bands<T>,
}

impl<T: Real> SecondOrderMemory<T> {
    /// Returns a filter at zero, with no coefficients yet.
    const fn new() -> Self {
        Self {
            coefficients: None,
            previous: Bands::settled_at(T::ZERO),
        }
    }

    /// Filters one sample, computing the coefficients only if the time step has changed. `output`
    /// mixes the filter's output from its signals, and must be linear in them.
    fn update(
        &mut self,
        input: T,
        time_step: T,
        compute: impl FnOnce(T) -> Result<SecondOrder<T>, ControlError>,
        output: impl FnOnce(&Bands<T>) -> T,
    ) -> Result<T, ControlError> {
        if !input.is_finite() {
            return Err(ControlError::NonFinite);
        }
        let coefficients = match self.coefficients {
            Some((cached_step, coefficients)) if cached_step == time_step => coefficients,
            _ => compute(time_step)?,
        };
        let bands = self.advance(input * headroom(), &coefficients);
        let output = output(&bands) / headroom();
        if !output.is_finite() || !bands.is_finite() {
            return Err(ControlError::NonFinite);
        }
        self.coefficients = Some((time_step, coefficients));
        self.previous = bands;
        Ok(output)
    }

    /// Returns the signals after one step, with the two integrators solved for $h_k$. The input and
    /// the signals are scaled by [`headroom`].
    fn advance(&self, input: T, coefficients: &SecondOrder<T>) -> Bands<T> {
        let SecondOrder {
            tangent,
            feedback,
            divisor,
        } = *coefficients;
        let Bands { high, band, low } = self.previous;
        // What each integrator reaches from the past alone.
        let band_from_past = band + tangent * high;
        let low_from_past = low + tangent * band;
        let high = (input - feedback * band_from_past - low_from_past) / divisor;
        let band = band_from_past + tangent * high;
        let low = low_from_past + tangent * band;
        Bands { high, band, low }
    }

    /// Returns the filter to zero.
    const fn clear(&mut self) {
        self.previous = Bands::settled_at(T::ZERO);
    }

    /// Settles the filter at a constant input.
    fn settle_at(&mut self, value: T) {
        self.previous = Bands::settled_at(value * headroom());
    }
}

/// Computes the coefficients of a [`SecondOrderMemory`] with frequency $\omega$ and damping
/// $\zeta$, prewarped at $\omega$.
fn second_order_coefficients<T: Real>(frequency: T, damping: T, time_step: T) -> Result<SecondOrder<T>, ControlError> {
    let tangent = tustin_tangent(frequency, time_step)?;
    let feedback = tangent + (T::ONE + T::ONE) * damping;
    Ok(SecondOrder {
        tangent,
        feedback,
        divisor: T::ONE + tangent * feedback,
    })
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
    memory: FirstOrderMemory<T>,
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
            memory: FirstOrderMemory::new(),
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
        let parameters = *self;
        self.memory
            .update(input, time_step, |step| parameters.compute_coefficients(step))
    }

    /// Starts the compensator as if its input had been constant for a long time.
    ///
    /// Call it with the first sample, so the compensator has no transient of its own. The output is
    /// then $k$ times `value`.
    ///
    /// # Arguments
    ///
    /// * `value` - The constant input the compensator has settled at.
    ///
    /// # Returns
    ///
    /// Nothing, or an error for a value that is not finite.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if `value` or the output is NaN or $\pm\infty$. The state is
    /// unchanged on error.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::compensator::LeadLag;
    /// use regulate::ControlError;
    ///
    /// let mut lead = LeadLag::new(2.0_f64, 1.0, 10.0)?;
    /// lead.reset_to(3.0)?;
    /// assert!((lead.update(3.0, 0.01)? - 6.0).abs() < 1e-12);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn reset_to(&mut self, value: T) -> Result<(), ControlError> {
        let output = self.gain * value;
        if !value.is_finite() || !output.is_finite() {
            return Err(ControlError::NonFinite);
        }
        self.memory.settle_at(value, output);
        Ok(())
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
        self.memory.settle_at(T::ZERO, T::ZERO);
    }

    /// Computes the prewarped Tustin coefficients for one time step.
    fn compute_coefficients(&self, time_step: T) -> Result<FirstOrder<T>, ControlError> {
        // Square roots first: the product of the frequencies can overflow or underflow.
        let zero_root = Real::sqrt(self.zero_frequency);
        let pole_root = Real::sqrt(self.pole_frequency);
        let tangent = tustin_tangent(zero_root * pole_root, time_step)?;
        // w0 / z and w0 / p, so that c / z = zero_ratio / t.
        let zero_ratio = pole_root / zero_root;
        let pole_ratio = zero_root / pole_root;
        let a0 = pole_ratio + tangent;
        Ok(FirstOrder {
            b0: self.gain * (zero_ratio + tangent) / a0,
            b1: self.gain * (tangent - zero_ratio) / a0,
            a1: (tangent - pole_ratio) / a0,
        })
    }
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
    memory: SecondOrderMemory<T>,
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
            memory: SecondOrderMemory::new(),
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
        let (frequency, width) = (self.center_frequency, self.width);
        let band_gain = (T::ONE + T::ONE) * width * self.depth;
        self.memory.update(
            input,
            time_step,
            |step| second_order_coefficients(frequency, width, step),
            |bands| bands.high + band_gain * bands.band + bands.low,
        )
    }

    /// Starts the notch as if its input had been constant for a long time.
    ///
    /// Call it with the first sample, so the notch has no transient of its own.
    ///
    /// # Arguments
    ///
    /// * `value` - The constant input the notch has settled at.
    ///
    /// # Returns
    ///
    /// Nothing, or an error for a value that is not finite.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if `value` is NaN or $\pm\infty$. The state is unchanged on error.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::compensator::Notch;
    /// use regulate::ControlError;
    ///
    /// let mut notch = Notch::new(100.0_f64, 0.5, 0.0)?;
    /// notch.reset_to(20.0)?; // the first reading
    /// assert!((notch.update(20.0, 0.001)? - 20.0).abs() < 1e-9);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn reset_to(&mut self, value: T) -> Result<(), ControlError> {
        if !value.is_finite() {
            return Err(ControlError::NonFinite);
        }
        self.memory.settle_at(value);
        Ok(())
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
        self.memory.clear();
    }
}

/// A first-order low-pass filter $H(s) = \frac{1}{s / \omega_c + 1}$.
///
/// It passes slow signals unchanged and attenuates those above the cutoff $\omega_c$, where the gain
/// is $1 / \sqrt{2}$. The price is a lag of about $1 / \omega_c$ seconds. The Tustin transform is
/// prewarped at $\omega_c$, with $r = c / \omega_c$:
///
/// ```math
/// y_k = \frac{x_k + x_{k-1} - (1 - r) y_{k-1}}{1 + r}
/// ```
///
/// # Examples
///
/// ```
/// use regulate::compensator::LowPass;
/// use regulate::ControlError;
///
/// let mut filter = LowPass::new(10.0_f64)?; // rad/s
/// let mut output = 0.0;
/// for _ in 0..100 {
///     output = filter.update(1.0, 0.001)?;
/// }
/// // One time constant after a step, the output is about 63% of the way.
/// assert!((output - 0.63).abs() < 0.01);
/// # Ok::<(), ControlError>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LowPass<T: Real> {
    cutoff_frequency: T,
    memory: FirstOrderMemory<T>,
}

impl<T: Real> LowPass<T> {
    /// Creates a low-pass filter with zero state.
    ///
    /// # Arguments
    ///
    /// * `cutoff_frequency` - The cutoff $\omega_c$, in rad/s; positive.
    ///
    /// # Returns
    ///
    /// The filter.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if the cutoff is NaN or $\pm\infty$, and
    /// [`ControlError::InvalidParameter`] if it is not positive.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::compensator::LowPass;
    /// use regulate::ControlError;
    ///
    /// assert!(LowPass::new(50.0_f32).is_ok());
    /// assert_eq!(LowPass::new(0.0), Err(ControlError::InvalidParameter));
    /// ```
    pub fn new(cutoff_frequency: T) -> Result<Self, ControlError> {
        Ok(Self {
            cutoff_frequency: positive(cutoff_frequency)?,
            memory: FirstOrderMemory::new(),
        })
    }

    /// Returns the cutoff frequency $\omega_c$, in rad/s.
    ///
    /// # Returns
    ///
    /// $\omega_c$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::compensator::LowPass;
    /// use regulate::ControlError;
    ///
    /// assert_eq!(LowPass::new(50.0)?.cutoff_frequency(), 50.0);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn cutoff_frequency(&self) -> T {
        self.cutoff_frequency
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
    /// The filtered sample $y_k$.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if an input is NaN or $\pm\infty$ or the output would be, and
    /// [`ControlError::InvalidParameter`] if `time_step` is not positive or reaches the Nyquist
    /// limit $\omega_c \Delta t \ge \pi$. The state is unchanged on error.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::compensator::LowPass;
    /// use regulate::ControlError;
    ///
    /// let mut filter = LowPass::new(100.0)?;
    /// let smoothed = filter.update(1.0, 0.001)?;
    /// assert!(smoothed > 0.0 && smoothed < 0.1);
    /// assert_eq!(filter.update(f64::NAN, 0.001), Err(ControlError::NonFinite));
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn update(&mut self, input: T, time_step: T) -> Result<T, ControlError> {
        let parameters = *self;
        self.memory
            .update(input, time_step, |step| parameters.compute_coefficients(step))
    }

    /// Starts the filter as if its input had been constant for a long time.
    ///
    /// Call it with the first measurement, so the filter does not have to rise from zero to it.
    ///
    /// # Arguments
    ///
    /// * `value` - The constant input the filter has settled at.
    ///
    /// # Returns
    ///
    /// Nothing, or an error for a value that is not finite.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if `value` is NaN or $\pm\infty$. The state is unchanged on error.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::compensator::LowPass;
    /// use regulate::ControlError;
    ///
    /// let mut filter = LowPass::new(10.0_f64)?;
    /// filter.reset_to(20.0)?; // the first reading
    /// assert!((filter.update(20.0, 0.01)? - 20.0).abs() < 1e-12);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn reset_to(&mut self, value: T) -> Result<(), ControlError> {
        if !value.is_finite() {
            return Err(ControlError::NonFinite);
        }
        self.memory.settle_at(value, value);
        Ok(())
    }

    /// Clears the filter memory to zero. Parameters are kept.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::compensator::LowPass;
    /// use regulate::ControlError;
    ///
    /// let mut filter = LowPass::new(10.0)?;
    /// let first = filter.update(1.0, 0.01)?;
    /// filter.reset();
    /// assert_eq!(filter.update(1.0, 0.01)?, first);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn reset(&mut self) {
        self.memory.settle_at(T::ZERO, T::ZERO);
    }

    /// Computes the prewarped Tustin coefficients for one time step.
    fn compute_coefficients(&self, time_step: T) -> Result<FirstOrder<T>, ControlError> {
        let tangent = tustin_tangent(self.cutoff_frequency, time_step)?;
        let a0 = tangent + T::ONE;
        Ok(FirstOrder {
            b0: tangent / a0,
            b1: tangent / a0,
            a1: (tangent - T::ONE) / a0,
        })
    }
}

/// A second-order low-pass filter $H(s) = \frac{\omega_n^2}{s^2 + 2 \zeta \omega_n s + \omega_n^2}$.
///
/// Above $\omega_n$ it attenuates twice as steeply as [`LowPass`], at the price of more lag. A
/// damping of $\zeta = 1 / \sqrt{2}$ (Butterworth) is the flattest below $\omega_n$; less damping
/// amplifies signals near it. The Tustin transform is prewarped at $\omega_n$.
///
/// # Examples
///
/// ```
/// use regulate::compensator::SecondOrderLowPass;
/// use regulate::ControlError;
///
/// let mut filter = SecondOrderLowPass::new(100.0_f64, 0.707)?;
/// let mut output = 0.0;
/// for _ in 0..1_000 {
///     output = filter.update(3.0, 0.001)?;
/// }
/// assert!((output - 3.0).abs() < 1e-9); // a constant passes unchanged
/// # Ok::<(), ControlError>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SecondOrderLowPass<T: Real> {
    natural_frequency: T,
    damping: T,
    memory: SecondOrderMemory<T>,
}

impl<T: Real> SecondOrderLowPass<T> {
    /// Creates a second-order low-pass filter with zero state.
    ///
    /// # Arguments
    ///
    /// * `natural_frequency` - The natural frequency $\omega_n$, in rad/s; positive.
    /// * `damping` - The damping ratio $\zeta$; positive.
    ///
    /// # Returns
    ///
    /// The filter.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if a parameter is NaN or $\pm\infty$, and
    /// [`ControlError::InvalidParameter`] if one is not positive.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::compensator::SecondOrderLowPass;
    /// use regulate::ControlError;
    ///
    /// assert!(SecondOrderLowPass::new(100.0_f32, 0.7).is_ok());
    /// assert_eq!(SecondOrderLowPass::new(100.0, 0.0), Err(ControlError::InvalidParameter));
    /// ```
    pub fn new(natural_frequency: T, damping: T) -> Result<Self, ControlError> {
        Ok(Self {
            natural_frequency: positive(natural_frequency)?,
            damping: positive(damping)?,
            memory: SecondOrderMemory::new(),
        })
    }

    /// Returns the natural frequency $\omega_n$, in rad/s.
    ///
    /// # Returns
    ///
    /// $\omega_n$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::compensator::SecondOrderLowPass;
    /// use regulate::ControlError;
    ///
    /// assert_eq!(SecondOrderLowPass::new(100.0, 0.7)?.natural_frequency(), 100.0);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn natural_frequency(&self) -> T {
        self.natural_frequency
    }

    /// Returns the damping ratio $\zeta$.
    ///
    /// # Returns
    ///
    /// $\zeta$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::compensator::SecondOrderLowPass;
    /// use regulate::ControlError;
    ///
    /// assert_eq!(SecondOrderLowPass::new(100.0, 0.7)?.damping(), 0.7);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn damping(&self) -> T {
        self.damping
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
    /// The filtered sample $y_k$.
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
    /// use regulate::compensator::SecondOrderLowPass;
    /// use regulate::ControlError;
    ///
    /// let mut filter = SecondOrderLowPass::new(100.0, 0.7)?;
    /// assert!(filter.update(1.0, 0.001)? < 0.01);
    /// assert_eq!(filter.update(1.0, -0.001), Err(ControlError::InvalidParameter));
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn update(&mut self, input: T, time_step: T) -> Result<T, ControlError> {
        let (frequency, damping) = (self.natural_frequency, self.damping);
        self.memory.update(
            input,
            time_step,
            |step| second_order_coefficients(frequency, damping, step),
            |bands| bands.low,
        )
    }

    /// Starts the filter as if its input had been constant for a long time.
    ///
    /// Call it with the first measurement, so the filter does not have to rise from zero to it.
    ///
    /// # Arguments
    ///
    /// * `value` - The constant input the filter has settled at.
    ///
    /// # Returns
    ///
    /// Nothing, or an error for a value that is not finite.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if `value` is NaN or $\pm\infty$. The state is unchanged on error.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::compensator::SecondOrderLowPass;
    /// use regulate::ControlError;
    ///
    /// let mut filter = SecondOrderLowPass::new(100.0_f64, 0.7)?;
    /// filter.reset_to(20.0)?; // the first reading
    /// assert!((filter.update(20.0, 0.001)? - 20.0).abs() < 1e-9);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn reset_to(&mut self, value: T) -> Result<(), ControlError> {
        if !value.is_finite() {
            return Err(ControlError::NonFinite);
        }
        self.memory.settle_at(value);
        Ok(())
    }

    /// Clears the filter memory to zero. Parameters are kept.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::compensator::SecondOrderLowPass;
    /// use regulate::ControlError;
    ///
    /// let mut filter = SecondOrderLowPass::new(100.0, 0.7)?;
    /// let first = filter.update(1.0, 0.001)?;
    /// filter.reset();
    /// assert_eq!(filter.update(1.0, 0.001)?, first);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn reset(&mut self) {
        self.memory.clear();
    }
}

/// A filtered derivative $H(s) = \frac{s}{s / \omega_c + 1}$, the rate of change of a noisy signal.
///
/// A difference of successive samples turns noise of size $\sigma$ into noise of about
/// $\sqrt{2} \sigma / \Delta t$, worse the faster the loop runs. This filter differentiates up to
/// the cutoff $\omega_c$ and holds its gain there at $\omega_c$, at the price of a lag of about
/// $1 / \omega_c$ seconds. The filter's lag is prewarped at $\omega_c$, with $r = c / \omega_c$:
///
/// ```math
/// y_k = \frac{\frac{2}{\Delta t} (x_k - x_{k-1}) - (1 - r) y_{k-1}}{1 + r}
/// ```
///
/// The difference is not prewarped, so the rate of a ramp comes out exact at any time step.
///
/// Use it for the rate that [`SlidingMode`](crate::nonlinear::SlidingMode) needs, or a velocity from
/// a position sensor. [`Pid`](crate::pid::Pid) has its own.
///
/// # Examples
///
/// The slope of a ramp:
///
/// ```
/// use regulate::compensator::FilteredDerivative;
/// use regulate::ControlError;
///
/// let mut derivative = FilteredDerivative::new(50.0_f64)?;
/// let mut rate = 0.0;
/// for step in 0..1_000 {
///     rate = derivative.update(3.0 * f64::from(step) * 0.001, 0.001)?;
/// }
/// assert!((rate - 3.0).abs() < 1e-9);
/// # Ok::<(), ControlError>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FilteredDerivative<T: Real> {
    cutoff_frequency: T,
    memory: FirstOrderMemory<T>,
}

impl<T: Real> FilteredDerivative<T> {
    /// Creates a filtered derivative with zero state.
    ///
    /// Unless the signal starts at zero, call [`reset_to`](Self::reset_to) with its first sample.
    ///
    /// # Arguments
    ///
    /// * `cutoff_frequency` - The cutoff $\omega_c$, in rad/s; positive.
    ///
    /// # Returns
    ///
    /// The filter.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if the cutoff is NaN or $\pm\infty$, and
    /// [`ControlError::InvalidParameter`] if it is not positive.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::compensator::FilteredDerivative;
    /// use regulate::ControlError;
    ///
    /// assert!(FilteredDerivative::new(50.0_f32).is_ok());
    /// assert_eq!(FilteredDerivative::new(-1.0), Err(ControlError::InvalidParameter));
    /// ```
    pub fn new(cutoff_frequency: T) -> Result<Self, ControlError> {
        Ok(Self {
            cutoff_frequency: positive(cutoff_frequency)?,
            memory: FirstOrderMemory::new(),
        })
    }

    /// Returns the cutoff frequency $\omega_c$, in rad/s.
    ///
    /// # Returns
    ///
    /// $\omega_c$.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::compensator::FilteredDerivative;
    /// use regulate::ControlError;
    ///
    /// assert_eq!(FilteredDerivative::new(50.0)?.cutoff_frequency(), 50.0);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn cutoff_frequency(&self) -> T {
        self.cutoff_frequency
    }

    /// Differentiates one sample.
    ///
    /// # Arguments
    ///
    /// * `input` - The input $x_k$.
    /// * `time_step` - The time $\Delta t_k$ since the previous update, in seconds.
    ///
    /// # Returns
    ///
    /// The filtered rate $y_k$, in units of the input per second.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if an input is NaN or $\pm\infty$ or the output would be, and
    /// [`ControlError::InvalidParameter`] if `time_step` is not positive or reaches the Nyquist
    /// limit $\omega_c \Delta t \ge \pi$. The state is unchanged on error.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::compensator::FilteredDerivative;
    /// use regulate::ControlError;
    ///
    /// let mut derivative = FilteredDerivative::new(50.0)?;
    /// assert_eq!(derivative.update(0.0, 0.001)?, 0.0);
    /// assert!(derivative.update(0.01, 0.001)? > 0.0);
    /// assert_eq!(derivative.update(0.0, 0.0), Err(ControlError::InvalidParameter));
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn update(&mut self, input: T, time_step: T) -> Result<T, ControlError> {
        let parameters = *self;
        self.memory
            .update(input, time_step, |step| parameters.compute_coefficients(step))
    }

    /// Starts the filter as if its input had been constant for a long time, with a rate of zero.
    ///
    /// Call it with the first measurement, so the filter does not take the jump from zero for a rate.
    ///
    /// # Arguments
    ///
    /// * `value` - The constant input the filter has settled at.
    ///
    /// # Returns
    ///
    /// Nothing, or an error for a value that is not finite.
    ///
    /// # Errors
    ///
    /// [`ControlError::NonFinite`] if `value` is NaN or $\pm\infty$. The state is unchanged on error.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::compensator::FilteredDerivative;
    /// use regulate::ControlError;
    ///
    /// let mut derivative = FilteredDerivative::new(50.0)?;
    /// derivative.reset_to(20.0)?; // the first reading
    /// assert_eq!(derivative.update(20.0, 0.001)?, 0.0);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub fn reset_to(&mut self, value: T) -> Result<(), ControlError> {
        if !value.is_finite() {
            return Err(ControlError::NonFinite);
        }
        self.memory.settle_at(value, T::ZERO);
        Ok(())
    }

    /// Clears the filter memory to zero. Parameters are kept.
    ///
    /// # Examples
    ///
    /// ```
    /// use regulate::compensator::FilteredDerivative;
    /// use regulate::ControlError;
    ///
    /// let mut derivative = FilteredDerivative::new(50.0)?;
    /// let first = derivative.update(1.0, 0.001)?;
    /// derivative.reset();
    /// assert_eq!(derivative.update(1.0, 0.001)?, first);
    /// # Ok::<(), ControlError>(())
    /// ```
    pub const fn reset(&mut self) {
        self.memory.settle_at(T::ZERO, T::ZERO);
    }

    /// Computes the Tustin coefficients for one time step, with only the pole prewarped.
    fn compute_coefficients(&self, time_step: T) -> Result<FirstOrder<T>, ControlError> {
        let tangent = tustin_tangent(self.cutoff_frequency, time_step)?;
        let a0 = tangent + T::ONE;
        // 2 / (dt (1 + 1 / t)), with t / dt formed first: it tends to w / 2 as dt goes to zero.
        let tangent_rate = if tangent == T::ZERO {
            self.cutoff_frequency * T::HALF
        } else {
            tangent / time_step
        };
        let difference_gain = (T::ONE + T::ONE) * tangent_rate / a0;
        Ok(FirstOrder {
            b0: difference_gain,
            b1: -difference_gain,
            a1: (tangent - T::ONE) / a0,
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
        let cached = lead.memory.coefficients;
        lead.update(1.0, 0.01).unwrap();
        assert_eq!(lead.memory.coefficients, cached);
        lead.update(1.0, 0.02).unwrap();
        assert_ne!(lead.memory.coefficients, cached);
        assert_eq!(lead.memory.coefficients.map(|(step, _)| step), Some(0.02));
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

    /// The steady-state gain and phase of a filter at one frequency, by correlating its output with
    /// the input's sine and cosine over whole periods: `samples_per_period` must divide 10,000.
    fn frequency_response(
        mut filter: impl FnMut(f64, f64) -> Result<f64, ControlError>,
        frequency: f64,
        samples_per_period: u32,
    ) -> (f64, f64) {
        let time_step = 2.0 * core::f64::consts::PI / (frequency * f64::from(samples_per_period));
        let (mut in_phase, mut quadrature) = (0.0, 0.0);
        for sample in 0..30_000_u32 {
            let angle = frequency * time_step * f64::from(sample);
            let output = filter(angle.sin(), time_step).unwrap();
            if sample >= 20_000 {
                in_phase += 2.0 * output * angle.sin() / 10_000.0;
                quadrature += 2.0 * output * angle.cos() / 10_000.0;
            }
        }
        (in_phase.hypot(quadrature), quadrature.atan2(in_phase))
    }

    #[test]
    fn new_filters_match_the_continuous_response_at_the_prewarp_frequency() {
        let quarter_turn = core::f64::consts::FRAC_PI_4;
        // Ten samples per period: coarse, so an unwarped Tustin would visibly miss.
        let (frequency, damping) = (50.0, 0.6);
        let samples_per_period = 10;
        let mut low_pass = LowPass::new(frequency).unwrap();
        let mut second_order = SecondOrderLowPass::new(frequency, damping).unwrap();
        let mut derivative = FilteredDerivative::new(frequency).unwrap();
        let half_power = core::f64::consts::FRAC_1_SQRT_2;
        // The derivative's difference is not prewarped, which raises its gain by tan(x) / x.
        let half_angle = core::f64::consts::PI / f64::from(samples_per_period);
        let difference_gain = half_angle.tan() / half_angle;
        for ((gain, phase), (expected_gain, expected_phase)) in [
            (
                frequency_response(|x, dt| low_pass.update(x, dt), frequency, samples_per_period),
                (half_power, -quarter_turn),
            ),
            (
                frequency_response(|x, dt| second_order.update(x, dt), frequency, samples_per_period),
                (0.5 / damping, -2.0 * quarter_turn),
            ),
            (
                frequency_response(|x, dt| derivative.update(x, dt), frequency, samples_per_period),
                (frequency * half_power * difference_gain, quarter_turn),
            ),
        ] {
            assert!((gain / expected_gain - 1.0).abs() < 1e-9, "{gain} vs {expected_gain}");
            assert!((phase - expected_phase).abs() < 1e-9, "{phase} vs {expected_phase}");
        }
    }

    #[test]
    fn low_pass_filters_roll_off_at_their_order() {
        let (cutoff, frequency) = (10.0, 200.0);
        let mut first = LowPass::new(cutoff).unwrap();
        let mut second = SecondOrderLowPass::new(cutoff, 0.7).unwrap();
        let (gain, _) = frequency_response(|x, dt| first.update(x, dt), frequency, 100);
        assert!((gain * 20.0 - 1.0).abs() < 0.01, "{gain}");
        let (gain, _) = frequency_response(|x, dt| second.update(x, dt), frequency, 100);
        assert!((gain * 400.0 - 1.0).abs() < 0.01, "{gain}");
    }

    #[test]
    fn filters_reset_to_a_value_stay_there() {
        let mut low_pass = LowPass::new(30.0_f64).unwrap();
        let mut second_order = SecondOrderLowPass::new(30.0_f64, 0.7).unwrap();
        let mut derivative = FilteredDerivative::new(30.0_f64).unwrap();
        low_pass.reset_to(5.0).unwrap();
        second_order.reset_to(5.0).unwrap();
        derivative.reset_to(5.0).unwrap();
        // A jittery loop rate changes nothing at rest.
        for time_step in [0.01, 0.013, 0.007, 0.01] {
            assert!((low_pass.update(5.0, time_step).unwrap() - 5.0).abs() < 1e-12);
            assert!((second_order.update(5.0, time_step).unwrap() - 5.0).abs() < 1e-12);
            assert_eq!(derivative.update(5.0, time_step), Ok(0.0));
        }
    }

    #[test]
    fn a_notch_reset_to_a_value_stays_there_at_a_high_sample_rate() {
        let mut notch = Notch::new(core::f32::consts::TAU, 0.5, 0.0).unwrap();
        notch.reset_to(3.3).unwrap();
        for _ in 0..200_000 {
            assert_eq!(notch.update(3.3, 0.0001), Ok(3.3));
        }
    }

    #[test]
    fn compensators_reset_to_a_value_stay_there() {
        let mut lag = LeadLag::new(4.0_f64, 20.0, 2.0).unwrap();
        let mut notch = Notch::new(30.0_f64, 0.5, 0.1).unwrap();
        lag.reset_to(5.0).unwrap();
        notch.reset_to(5.0).unwrap();
        for time_step in [0.01, 0.013, 0.007, 0.01] {
            assert!((lag.update(5.0, time_step).unwrap() - 20.0).abs() < 1e-12);
            assert!((notch.update(5.0, time_step).unwrap() - 5.0).abs() < 1e-12);
        }
        let before = (lag, notch);
        assert_eq!(lag.reset_to(f64::NAN), Err(ControlError::NonFinite));
        assert_eq!(lag.reset_to(f64::MAX), Err(ControlError::NonFinite));
        assert_eq!(notch.reset_to(f64::INFINITY), Err(ControlError::NonFinite));
        assert_eq!((lag, notch), before);
    }

    #[test]
    fn filtered_derivative_follows_a_ramp_at_a_varying_rate() {
        let mut derivative = FilteredDerivative::new(40.0_f64).unwrap();
        let (mut time, mut rate) = (0.0, 0.0);
        for step in 0..2_000 {
            let time_step = if step % 2 == 0 { 0.001 } else { 0.0015 };
            time += time_step;
            rate = derivative.update(1.0 - 2.0 * time, time_step).unwrap();
        }
        assert!((rate + 2.0).abs() < 1e-9, "{rate}");
    }

    #[test]
    fn new_filters_leave_their_state_unchanged_on_error() {
        let mut low_pass = LowPass::new(100.0_f64).unwrap();
        let mut second_order = SecondOrderLowPass::new(100.0_f64, 0.7).unwrap();
        let mut derivative = FilteredDerivative::new(100.0_f64).unwrap();
        low_pass.update(0.5, 0.001).unwrap();
        second_order.update(0.5, 0.001).unwrap();
        derivative.update(0.5, 0.001).unwrap();
        let before = (low_pass, second_order, derivative);
        for (input, time_step, error) in [
            (f64::NAN, 0.001, ControlError::NonFinite),
            (1.0, f64::NAN, ControlError::NonFinite),
            (1.0, 0.0, ControlError::InvalidParameter),
            (1.0, 0.04, ControlError::InvalidParameter), // beyond Nyquist
        ] {
            assert_eq!(low_pass.update(input, time_step), Err(error));
            assert_eq!(second_order.update(input, time_step), Err(error));
            assert_eq!(derivative.update(input, time_step), Err(error));
        }
        assert_eq!(derivative.update(f64::MAX, 0.001), Err(ControlError::NonFinite));
        assert_eq!(low_pass.reset_to(f64::NAN), Err(ControlError::NonFinite));
        assert_eq!(second_order.reset_to(f64::INFINITY), Err(ControlError::NonFinite));
        assert_eq!(derivative.reset_to(f64::NAN), Err(ControlError::NonFinite));
        assert_eq!((low_pass, second_order, derivative), before);
    }
}
