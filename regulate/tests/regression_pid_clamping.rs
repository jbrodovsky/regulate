//! Regression tests for <https://github.com/jbrodovsky/regulate/issues/92>.

use regulate::limits::{Saturating, Saturation};
use regulate::pid::{AntiWindup, Gains, Pid};
use regulate::{ControlError, Controller, OutputLimits};

#[test]
fn a_pure_integrator_reaches_a_command_inside_its_limits() {
    let limits = OutputLimits::symmetric(1.0).unwrap();
    let mut controller = Pid::new(Gains::parallel(0.0, 20.0, 0.0).unwrap(), limits);
    let mut output = 0.0_f64;
    for _ in 0..10 {
        output = controller.update(&0.8, &0.0, 0.1).unwrap();
    }
    assert!((output - 1.0).abs() < 1e-12, "{output}");
    assert_eq!(controller.saturation(), Saturation::Upper);
}

#[test]
fn a_rate_limited_command_keeps_ramping() {
    let mut controller = Pid::builder(
        Gains::parallel(1.0, 5.0, 0.0).unwrap(),
        OutputLimits::symmetric(10.0).unwrap(),
    )
    .rate_limit(1.0)
    .build()
    .unwrap();
    let first = controller.update(&0.5_f64, &0.0, 0.1).unwrap();
    let mut output = first;
    for step in 1..=20_u8 {
        output = controller.update(&0.5, &0.0, 0.1).unwrap();
        let ramp = first + 0.1 * f64::from(step);
        assert!((output - ramp).abs() < 1e-9, "step {step}: {output}");
    }
    assert!(output > 2.7);
}

#[test]
fn back_calculation_still_reports_saturation() {
    let mut controller = Pid::builder(
        Gains::parallel(1.0_f32, 1.0, 0.0).unwrap(),
        OutputLimits::symmetric(1.0).unwrap(),
    )
    .anti_windup(AntiWindup::BackCalculation { tracking_time: 1e-10 })
    .build()
    .unwrap();
    controller.update(&100.0, &0.0, 0.01).unwrap();
    assert_eq!(controller.saturation(), Saturation::Upper);
}

#[test]
fn an_overflowing_increment_is_reported_while_clamping() {
    let limits = OutputLimits::symmetric(1.0).unwrap();
    let mut controller = Pid::new(Gains::parallel(0.0, 1e200, 0.0).unwrap(), limits);
    assert_eq!(controller.update(&1e200_f64, &0.0, 1.0), Err(ControlError::NonFinite));
}
