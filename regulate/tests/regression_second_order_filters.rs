//! Regression tests for <https://github.com/jbrodovsky/regulate/issues/111>.
#![cfg(any(feature = "std", feature = "libm"))]

use core::f32::consts::TAU;

use regulate::ControlError;
use regulate::compensator::{Notch, SecondOrderLowPass};

/// Sample rates and filter frequencies, in hertz, and the samples in 20 periods of the filter.
const RATES: [(f32, f32, u32); 6] = [
    (1e3, 1.0, 20_000),
    (1e4, 10.0, 20_000),
    (1e4, 2.0, 100_000),
    (1e4, 1.0, 200_000),
    (2e4, 1.0, 400_000),
    (5e4, 1.0, 1_000_000),
];

/// The filters' largest allowed error at DC, in `f32`.
const TOLERANCE: f32 = 1e-3;

#[test]
fn a_step_settles_at_one_at_any_sample_rate() {
    for (sample_rate, frequency, samples) in RATES {
        let time_step = 1.0 / sample_rate;
        let mut low_pass = SecondOrderLowPass::new(TAU * frequency, 0.707).unwrap();
        let mut notch = Notch::new(TAU * frequency, 0.5, 0.0).unwrap();
        let (mut smoothed, mut notched) = (0.0, 0.0);
        for _ in 0..samples {
            smoothed = low_pass.update(1.0, time_step).unwrap();
            notched = notch.update(1.0, time_step).unwrap();
        }
        assert!(
            (smoothed - 1.0_f32).abs() < TOLERANCE,
            "{sample_rate} {frequency}: {smoothed}"
        );
        assert!(
            (notched - 1.0_f32).abs() < TOLERANCE,
            "{sample_rate} {frequency}: {notched}"
        );
    }
}

#[test]
fn a_settled_low_pass_stays_exactly_where_it_is() {
    for (sample_rate, frequency, _) in RATES {
        let mut low_pass = SecondOrderLowPass::new(TAU * frequency, 0.707).unwrap();
        low_pass.reset_to(3.3).unwrap();
        for _ in 0..100_000 {
            assert_eq!(low_pass.update(3.3, 1.0 / sample_rate), Ok(3.3));
        }
    }
}

/// Filters a 5 Hz sine with a 20 Hz low-pass, at time steps that vary by up to 30% either way
/// around 1 ms, and returns the largest distance from the continuous filter's output.
fn error_under_jitter() -> Result<f64, ControlError> {
    let (natural, input_frequency) = (40.0 * core::f64::consts::PI, 10.0 * core::f64::consts::PI);
    let damping = 0.707;
    let ratio: f64 = input_frequency / natural;
    let (real, imaginary) = (1.0 - ratio * ratio, 2.0 * damping * ratio);
    let (gain, lag) = (1.0 / real.hypot(imaginary), imaginary.atan2(real));

    let mut low_pass = SecondOrderLowPass::new(natural, damping)?;
    let (mut time, mut worst) = (0.0_f64, 0.0_f64);
    for step in 0..5_000 {
        let time_step = 1e-3 * (1.0 + 0.3 * (1.7 * f64::from(step)).sin());
        time += time_step;
        let output = low_pass.update((input_frequency * time).sin(), time_step)?;
        if time > 1.0 {
            worst = worst.max((output - gain * (input_frequency * time - lag).sin()).abs());
        }
    }
    Ok(worst)
}

#[test]
fn a_jittery_loop_rate_does_not_disturb_the_output() {
    let error = error_under_jitter().unwrap();
    assert!(error < 1e-3, "{error}");
}

/// Steps a filter from one end of the range of its inputs to the other and back.
fn swing_across_the_range(
    mut update: impl FnMut(f32) -> Result<f32, ControlError>,
    samples: u32,
) -> Result<(), ControlError> {
    for input in [f32::MAX, -f32::MAX, f32::MAX] {
        for _ in 0..samples {
            update(input)?;
        }
    }
    Ok(())
}

#[test]
fn the_largest_inputs_do_not_overflow_inside_the_filters() {
    let time_step = 0.01;
    let mut low_pass = SecondOrderLowPass::new(1.0_f32, 1.0).unwrap();
    let first = low_pass.update(f32::MAX, time_step).unwrap();
    let second = low_pass.update(-f32::MAX, time_step).unwrap();
    assert!((first / 8.42e33 - 1.0).abs() < 1e-2, "{first}");
    assert!((second / 2.51e34 - 1.0).abs() < 1e-2, "{second}");

    // Swinging every sample, and after the filter has all but settled at an end.
    for samples in [1, 700] {
        let mut low_pass = SecondOrderLowPass::new(1.0_f32, 1.5).unwrap();
        assert_eq!(
            swing_across_the_range(|input| low_pass.update(input, time_step), samples),
            Ok(())
        );
    }
}

#[test]
fn a_notch_does_not_overflow_when_a_large_input_changes_sign() {
    let mut notch = Notch::new(1.0_f32, 1.0, 0.0).unwrap();
    let swing = swing_across_the_range(|input| notch.update(0.9 * input, 0.01), 700);
    assert_eq!(swing, Ok(()));
}
