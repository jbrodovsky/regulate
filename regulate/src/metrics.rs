//! Step-response metrics: rise time, overshoot, settling time and steady-state error.
//!
//! The metrics follow the usual textbook definitions (and MATLAB's `stepinfo`), measured
//! against the final value $y_\infty$ (the last sample) of a response that starts at $y_0$.
//! With the normalized response
//!
//! ```math
//! z(t) = \frac{y(t) - y_0}{y_\infty - y_0}
//! ```
//!
//! rise time is the time $z$ takes to go from 10% to 90%, overshoot is $\max_t z(t) - 1$, and
//! settling time is the time after which $\lvert z(t) - 1 \rvert$ stays within 2%. Steady-state
//! error is $r - y_\infty$ for the setpoint $r$. The thresholds are set in [`StepConfig`].
//!
//! # Examples
//!
//! ```
//! use regulate::metrics::{step_metrics, StepConfig};
//! # use regulate::ControlError;
//!
//! // A first-order lag y = 1 - e^{-t}, sampled every millisecond for 10 s.
//! let times: Vec<f64> = (0..=10_000).map(|k| f64::from(k) * 1e-3).collect();
//! let outputs: Vec<f64> = times.iter().map(|t| 1.0 - (-t).exp()).collect();
//!
//! let metrics = step_metrics(&times, &outputs, 1.0, &StepConfig::default())?;
//! // Analytic rise time ln(9) ≈ 2.197 s; no overshoot.
//! assert!((metrics.rise_time - 9.0_f64.ln()).abs() < 1e-3);
//! assert_eq!(metrics.overshoot, 0.0);
//! # Ok::<(), ControlError>(())
//! ```

use crate::{ControlError, Real};

/// Thresholds for [`step_metrics`], as fractions of the step size $y_\infty - y_0$.
///
/// The default is a 10%–90% rise time and a 2% settling band.
///
/// # Examples
///
/// ```
/// use regulate::metrics::StepConfig;
///
/// let five_percent = StepConfig { settling_band: 0.05, ..StepConfig::default() };
/// assert_eq!(five_percent.rise_start, 0.1);
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct StepConfig<T: Real> {
    /// Where the rise starts, as a fraction of the step. Default 0.1.
    pub rise_start: T,
    /// Where the rise ends, as a fraction of the step. Default 0.9.
    pub rise_end: T,
    /// Half-width of the settling band, as a fraction of the step. Default 0.02.
    pub settling_band: T,
}

impl Default for StepConfig<f64> {
    fn default() -> Self {
        Self {
            rise_start: 0.1,
            rise_end: 0.9,
            settling_band: 0.02,
        }
    }
}

impl Default for StepConfig<f32> {
    fn default() -> Self {
        Self {
            rise_start: 0.1,
            rise_end: 0.9,
            settling_band: 0.02,
        }
    }
}

/// The metrics of one step response, from [`step_metrics`].
///
/// The struct is `#[non_exhaustive]`: a new metric can come without a breaking change, so only this
/// crate can build one with a struct literal.
///
/// # Examples
///
/// ```
/// use regulate::metrics::{step_metrics, StepConfig};
/// # use regulate::ControlError;
///
/// let metrics = step_metrics(&[0.0_f64, 1.0, 2.0, 3.0], &[0.0, 1.5, 0.9, 1.0], 1.0, &StepConfig::default())?;
/// assert!((metrics.overshoot - 0.5).abs() < 1e-12);
/// assert_eq!(metrics.steady_state_error, 0.0);
/// # Ok::<(), ControlError>(())
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[non_exhaustive]
pub struct StepMetrics<T: Real> {
    /// Time from the rise start to the rise end, in seconds, interpolated between samples.
    pub rise_time: T,
    /// Peak overshoot past the final value, as a fraction of the step ($0.1$ is 10%).
    pub overshoot: T,
    /// Time after which the response stays in the settling band, in seconds.
    ///
    /// Measured from the first sample.
    pub settling_time: T,
    /// The setpoint minus the final value, $r - y_\infty$.
    pub steady_state_error: T,
}

/// Computes the step-response metrics of a sampled response.
///
/// # Arguments
///
/// * `times` - Sample times, in seconds, strictly increasing.
/// * `outputs` - The response $y$ at each time. The first sample is $y_0$, the last
///   $y_\infty$.
/// * `setpoint` - The commanded final value $r$.
/// * `config` - The rise and settling thresholds.
///
/// # Returns
///
/// The [`StepMetrics`] of the response.
///
/// # Errors
///
/// - [`ControlError::DimensionMismatch`] if `times` and `outputs` differ in length.
/// - [`ControlError::NonFinite`] if any input is NaN or $\pm\infty$, or the samples are so far
///   apart that a difference between them, and so a metric, would overflow.
/// - [`ControlError::InvalidParameter`] if there are fewer than two samples, the times are not
///   strictly increasing, the response does not move ($y_\infty = y_0$), or the thresholds are
///   not $0 < \text{start} < \text{end} \le 1$ and $\text{band} > 0$.
///
/// # Examples
///
/// ```
/// use regulate::metrics::{step_metrics, StepConfig};
/// use regulate::ControlError;
///
/// let flat = step_metrics(&[0.0, 1.0], &[1.0, 1.0], 1.0, &StepConfig::default());
/// assert_eq!(flat, Err(ControlError::InvalidParameter));
/// ```
pub fn step_metrics<T: Real>(
    times: &[T],
    outputs: &[T],
    setpoint: T,
    config: &StepConfig<T>,
) -> Result<StepMetrics<T>, ControlError> {
    validate(times, outputs, setpoint, config)?;
    let (Some(&initial), Some(&final_value)) = (outputs.first(), outputs.last()) else {
        return Err(ControlError::InvalidParameter);
    };
    let step = final_value - initial;
    if !step.is_finite() {
        return Err(ControlError::NonFinite);
    }
    if step == T::ZERO {
        return Err(ControlError::InvalidParameter);
    }
    let normalized = |output: T| (output - initial) / step;
    let peak = outputs
        .iter()
        .map(|&output| normalized(output))
        .fold(T::ZERO, Real::max);
    let metrics = StepMetrics {
        rise_time: rise_time(times, outputs, &normalized, config),
        overshoot: Real::max(peak - T::ONE, T::ZERO),
        settling_time: settling_time(times, outputs, &normalized, config.settling_band),
        steady_state_error: setpoint - final_value,
    };
    let all_finite = [
        metrics.rise_time,
        metrics.overshoot,
        metrics.settling_time,
        metrics.steady_state_error,
    ]
    .iter()
    .all(|value| value.is_finite());
    if all_finite {
        Ok(metrics)
    } else {
        Err(ControlError::NonFinite)
    }
}

/// Checks lengths, finiteness, time ordering and thresholds.
fn validate<T: Real>(times: &[T], outputs: &[T], setpoint: T, config: &StepConfig<T>) -> Result<(), ControlError> {
    if times.len() != outputs.len() {
        return Err(ControlError::DimensionMismatch {
            expected: times.len(),
            found: outputs.len(),
        });
    }
    let thresholds = [config.rise_start, config.rise_end, config.settling_band];
    let all_finite = times
        .iter()
        .chain(outputs)
        .chain(&thresholds)
        .all(|value| value.is_finite());
    if !all_finite || !setpoint.is_finite() {
        return Err(ControlError::NonFinite);
    }
    let increasing = times
        .windows(2)
        .all(|pair| matches!(pair, [earlier, later] if later > earlier));
    let valid_config = T::ZERO < config.rise_start
        && config.rise_start < config.rise_end
        && config.rise_end <= T::ONE
        && config.settling_band > T::ZERO;
    if times.len() < 2 || !increasing || !valid_config {
        return Err(ControlError::InvalidParameter);
    }
    Ok(())
}

/// Returns the time between the first crossings of the rise start and rise end.
fn rise_time<T: Real>(times: &[T], outputs: &[T], normalized: &impl Fn(T) -> T, config: &StepConfig<T>) -> T {
    // The last sample has z = 1 and both levels are at most 1, so both crossings exist; the
    // fallback only keeps this total.
    let crossing = |level| first_crossing(times, outputs, normalized, level).unwrap_or(T::ZERO);
    crossing(config.rise_end) - crossing(config.rise_start)
}

/// Returns the time the normalized response first reaches `level`, interpolated linearly
/// between the two samples that straddle it.
fn first_crossing<T: Real>(times: &[T], outputs: &[T], normalized: &impl Fn(T) -> T, level: T) -> Option<T> {
    times
        .windows(2)
        .zip(outputs.windows(2))
        .find_map(|(time_pair, output_pair)| {
            let ([before_time, after_time], [before, after]) = (time_pair, output_pair) else {
                return None;
            };
            let (before, after) = (normalized(*before), normalized(*after));
            if before >= level {
                Some(*before_time)
            } else if after >= level {
                let fraction = (level - before) / (after - before);
                Some(*before_time + fraction * (*after_time - *before_time))
            } else {
                None
            }
        })
}

/// Returns the time, from the first sample, of the first sample after the last one outside
/// the band $\lvert z - 1 \rvert > \text{band}$.
fn settling_time<T: Real>(times: &[T], outputs: &[T], normalized: &impl Fn(T) -> T, band: T) -> T {
    let start = times.first().copied().unwrap_or(T::ZERO);
    let last_outside = outputs
        .iter()
        .rposition(|&output| Real::abs(normalized(output) - T::ONE) > band);
    let settled_index = last_outside.map_or(0, |index| index.saturating_add(1));
    times.get(settled_index).map_or(start, |&time| time - start)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sampled(response: impl Fn(f64) -> f64) -> (Vec<f64>, Vec<f64>) {
        let times: Vec<f64> = (0..=20_000).map(|k| f64::from(k) * 1e-3).collect();
        let outputs = times.iter().map(|&t| response(t)).collect();
        (times, outputs)
    }

    #[test]
    fn first_order_matches_analytic() {
        let tau = 0.5;
        let (times, outputs) = sampled(|t| 2.0 * (1.0 - (-t / tau).exp()));
        let metrics = step_metrics(&times, &outputs, 2.0, &StepConfig::default()).unwrap();
        assert!((metrics.rise_time - tau * 9.0_f64.ln()).abs() < 1e-6);
        assert_eq!(metrics.overshoot, 0.0);
        // Settles to 2% at tau ln(50); the final sample is not exactly 2, so allow a sample.
        assert!((metrics.settling_time - tau * 50.0_f64.ln()).abs() < 2e-3);
        assert!(metrics.steady_state_error.abs() < 1e-8);
    }

    #[test]
    fn underdamped_second_order_overshoot() {
        let zeta: f64 = 0.3;
        let omega = 2.0;
        let damped = omega * (1.0 - zeta * zeta).sqrt();
        let phase = (1.0 - zeta * zeta).sqrt().atan2(zeta);
        let (times, outputs) =
            sampled(|t| 1.0 - (-zeta * omega * t).exp() / (1.0 - zeta * zeta).sqrt() * (damped * t + phase).sin());
        let metrics = step_metrics(&times, &outputs, 1.0, &StepConfig::default()).unwrap();
        let expected = (-zeta * core::f64::consts::PI / (1.0 - zeta * zeta).sqrt()).exp();
        assert!((metrics.overshoot - expected).abs() < 1e-5);
    }

    #[test]
    fn steady_state_error_and_negative_steps() {
        let (times, outputs) = sampled(|t| -0.8 * (1.0 - (-t).exp()));
        let metrics = step_metrics(&times, &outputs, -1.0, &StepConfig::default()).unwrap();
        assert!((metrics.steady_state_error + 0.2).abs() < 1e-6);
        assert!((metrics.rise_time - 9.0_f64.ln()).abs() < 1e-4);
    }

    #[test]
    fn already_settled_response() {
        let metrics = step_metrics(&[1.0, 2.0, 3.0], &[0.0, 1.0, 1.0], 1.0, &StepConfig::default()).unwrap();
        assert_eq!(metrics.settling_time, 1.0);
        assert!((metrics.rise_time - 0.8).abs() < 1e-12);
    }

    #[test]
    fn rejects_bad_inputs() {
        let config = StepConfig::default();
        assert_eq!(
            step_metrics(&[0.0, 1.0], &[0.0], 1.0, &config),
            Err(ControlError::DimensionMismatch { expected: 2, found: 1 })
        );
        assert_eq!(
            step_metrics(&[0.0], &[0.0], 1.0, &config),
            Err(ControlError::InvalidParameter)
        );
        assert_eq!(
            step_metrics(&[1.0, 0.0], &[0.0, 1.0], 1.0, &config),
            Err(ControlError::InvalidParameter)
        );
        assert_eq!(
            step_metrics(&[0.0, 1.0], &[0.0, f64::NAN], 1.0, &config),
            Err(ControlError::NonFinite)
        );
        assert_eq!(
            step_metrics(&[0.0, 1.0], &[0.0, 1.0], f64::INFINITY, &config),
            Err(ControlError::NonFinite)
        );
        let reversed = StepConfig {
            rise_start: 0.9,
            rise_end: 0.1,
            ..config
        };
        assert_eq!(
            step_metrics(&[0.0, 1.0], &[0.0, 1.0], 1.0, &reversed),
            Err(ControlError::InvalidParameter)
        );
    }

    #[test]
    fn overflowing_differences_are_non_finite() {
        let config = StepConfig::default();
        // Finite samples whose step y_inf - y_0 overflows.
        assert_eq!(
            step_metrics(&[0.0, 1.0], &[-f64::MAX, f64::MAX], 1.0, &config),
            Err(ControlError::NonFinite)
        );
        // A finite step, but a peak whose distance from y_0 overflows.
        assert_eq!(
            step_metrics(&[0.0, 1.0, 2.0], &[-f64::MAX, f64::MAX, -0.5 * f64::MAX], 1.0, &config),
            Err(ControlError::NonFinite)
        );
        // Settling time measured across a time span that overflows.
        assert_eq!(
            step_metrics(&[-f64::MAX, 0.0, f64::MAX], &[0.0, 2.0, 1.0], 1.0, &config),
            Err(ControlError::NonFinite)
        );
        // r - y_inf overflows.
        assert_eq!(
            step_metrics(&[0.0, 1.0], &[0.0, -f64::MAX], f64::MAX, &config),
            Err(ControlError::NonFinite)
        );
    }
}
