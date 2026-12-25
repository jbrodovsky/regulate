//! Regression tests for <https://github.com/jbrodovsky/regulate/issues/110>.

use regulate::pid::{AntiWindup, Gains, Pid, PidBuilder};
use regulate::plants::{DoubleIntegrator, rk4_step};
use regulate::{ControlError, Controller, OutputLimits};

const BACK_CALCULATION: AntiWindup<f64> = AntiWindup::BackCalculation { tracking_time: 0.5 };

fn builder(proportional: f64, integral: f64, derivative: f64) -> Result<PidBuilder<f64>, ControlError> {
    let gains = Gains::parallel(proportional, integral, derivative)?;
    Ok(Pid::builder(gains, OutputLimits::symmetric(1.0)?).anti_windup(BACK_CALCULATION))
}

#[test]
fn a_saturated_pd_loop_settles_at_the_setpoint() {
    let mut pid = builder(4.0, 0.0, 4.0).unwrap().build().unwrap();
    let mut state = [0.0, 0.0];
    for _ in 0..60_000 {
        let command = pid.update(&5.0, &state[0], 0.001).unwrap();
        state = rk4_step(&DoubleIntegrator, &state, &command, 0.001);
    }
    assert!((state[0] - 5.0).abs() < 1e-6, "{}", state[0]);
}

#[test]
fn a_rate_limit_leaves_no_bias_on_a_proportional_loop() {
    let mut pid = builder(0.1, 0.0, 0.0).unwrap().rate_limit(0.1).build().unwrap();
    pid.update(&0.0, &0.0, 0.01).unwrap();
    for _ in 0..100 {
        pid.update(&5.0, &0.0, 0.01).unwrap();
    }
    let mut command = f64::NAN;
    for _ in 0..1_000 {
        command = pid.update(&0.0, &0.0, 0.01).unwrap();
    }
    assert_eq!(command, 0.0);
}

#[test]
fn a_tracked_bias_survives_saturation() {
    let mut pid = builder(1.0, 0.0, 0.0).unwrap().build().unwrap();
    pid.track(0.0, 0.0, 0.5, 0.01).unwrap();
    for _ in 0..100 {
        assert_eq!(pid.update(&5.0, &0.0, 0.01), Ok(1.0));
    }
    assert_eq!(pid.update(&0.0, &0.0, 0.01), Ok(0.5));
}

#[test]
fn a_schedule_passing_through_zero_integral_gain_holds_the_integrator_there() {
    let mut pid = builder(1.0, 1.0, 0.0).unwrap().build().unwrap();
    pid.track(0.0, 0.0, 0.5, 0.01).unwrap();
    pid.set_gains(Gains::parallel(1.0, 0.0, 0.0).unwrap());
    pid.update(&5.0, &0.0, 0.01).unwrap();
    assert_eq!(pid.update(&0.0, &0.0, 0.01), Ok(0.5));

    // Back-calculation works again as soon as there is integral action.
    pid.set_gains(Gains::parallel(1.0, 1.0, 0.0).unwrap());
    pid.update(&5.0, &0.0, 0.01).unwrap();
    assert!(pid.update(&0.0, &0.0, 0.01).unwrap() < 0.5);
}
