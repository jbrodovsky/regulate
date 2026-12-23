//! Regression tests for <https://github.com/jbrodovsky/regulate/issues/98>.
#![cfg(any(feature = "std", feature = "libm"))]

use regulate::compensator::{FilteredDerivative, LeadLag, LowPass, Notch, SecondOrderLowPass};
use regulate::loops::Schedule;
use regulate::plants::DcMotor;

#[test]
fn filters_accept_time_steps_whose_tangent_underflows() {
    assert!(LowPass::new(1.0_f64).unwrap().update(1.0, 1e-310).is_ok());
    assert!(LowPass::new(1.0_f32).unwrap().update(1.0, 1e-40).is_ok());
    let mut derivative = FilteredDerivative::new(100.0_f32).unwrap();
    assert!(derivative.update(1.0, 1e-40).is_ok());
}

#[test]
fn second_order_filters_do_not_square_large_constants() {
    let mut notch = Notch::new(1e20_f32, 0.5, 0.0).unwrap();
    assert!(notch.update(1.0, 1e-21).is_ok());
    let mut low_pass = SecondOrderLowPass::new(1e20_f32, 0.7).unwrap();
    assert!(low_pass.update(1.0, 1e-21).is_ok());
    let mut slow = Notch::new(100.0_f32, 0.5, 0.0).unwrap();
    assert!(slow.update(1.0, 1e-20).is_ok());
}

#[test]
fn lead_lag_does_not_multiply_its_frequencies() {
    let mut fast = LeadLag::new(1.0_f32, 1e20, 2e20).unwrap();
    assert!(fast.update(1.0, 1e-21).is_ok());
    let mut slow = LeadLag::new(1.0_f32, 1e-25, 2e-25).unwrap();
    assert!(slow.update(1.0, 1.0).is_ok());
}

#[test]
fn a_schedule_spans_the_whole_float_range() {
    let schedule = Schedule::new([-1e308_f64, 1e308], [0.0, 10.0]).unwrap();
    assert_eq!(schedule.evaluate(0.0), Ok(5.0));
    assert_eq!(schedule.evaluate(1e308), Ok(10.0));
}

#[test]
fn dc_gain_does_not_square_a_tiny_motor_constant() {
    let motor = DcMotor::new(0.01_f64, 0.0, 1e-200, 0.0, 0.5).unwrap();
    assert!((motor.dc_gain() / 1e200 - 1.0).abs() < 1e-12);
}

#[test]
fn pointing_accepts_very_large_and_very_small_vectors() {
    use nalgebra::Vector3;
    use regulate::geometric::{PointingFrame, VectorDerivatives};

    let frame = PointingFrame::new(Vector3::z(), Vector3::x()).unwrap();
    for (pointing, heading) in [(1.0, 1e200), (1e-200_f64, 1.0), (1e200, 1.0)] {
        let reference = frame.reference(
            &VectorDerivatives::constant(Vector3::new(0.0, 0.0, pointing)),
            &VectorDerivatives::constant(Vector3::new(heading, 0.0, 0.0)),
        );
        assert!(reference.is_ok(), "{pointing} {heading}");
    }
}

#[cfg(any(feature = "std", feature = "libm"))]
#[test]
fn a_pointing_vector_longer_than_the_largest_number_is_accepted() {
    use nalgebra::Vector3;
    use regulate::geometric::{PointingFrame, VectorDerivatives};

    let frame = PointingFrame::new(Vector3::z(), Vector3::x()).unwrap();
    let huge = Vector3::repeat(1.5e308_f64);
    for (pointing, heading) in [
        (huge, Vector3::x()),
        (Vector3::z(), Vector3::new(1.5e308, -1.5e308, 1.5e308)),
    ] {
        let reference = frame.reference(
            &VectorDerivatives::constant(pointing),
            &VectorDerivatives::constant(heading),
        );
        assert!(reference.is_ok(), "{pointing} {heading}: {reference:?}");
    }
}
