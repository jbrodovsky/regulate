//! The program shown on the user guide's "Getting started" page.
//!
//! `docs/getting-started.md` includes the region between the `--8<--` markers, so the page always
//! shows code that compiles and passes.

// --8<-- [start:program]
use regulate::metrics::{StepConfig, StepMetrics, step_metrics};
use regulate::pid::{Gains, Pid};
use regulate::plants::{Plant, rk4_step};
use regulate::{ControlError, Controller, OutputLimits};

// 1. Describe the plant. Here it is a motor that follows its voltage with a lag. The controller
//    never sees this type: on hardware, the real motor takes its place.
struct Motor {
    gain: f64,          // rad/s per volt
    time_constant: f64, // seconds
}

impl Plant<f64> for Motor {
    type State = [f64; 1];
    type Input = f64;
    type Output = f64;

    fn derivative(&self, state: &[f64; 1], voltage: &f64) -> [f64; 1] {
        let [speed] = *state;
        [(self.gain * voltage - speed) / self.time_constant]
    }

    fn output(&self, state: &[f64; 1]) -> f64 {
        let [speed] = *state;
        speed
    }
}

fn run() -> Result<StepMetrics<f64>, ControlError> {
    let motor = Motor {
        gain: 47.6,
        time_constant: 0.095,
    };

    // 2. Build the controller: a PI law, and the limits of the actuator it drives.
    let gains = Gains::parallel(0.1, 1.05, 0.0)?; // V/(rad/s), V/rad
    let mut controller = Pid::new(gains, OutputLimits::symmetric(12.0)?);

    // 3. Close the loop: measure, update, actuate.
    let (setpoint, time_step) = (300.0, 1e-3);
    let mut state = [0.0];
    let mut voltage = 0.0;
    let (mut times, mut speeds) = (Vec::new(), Vec::new());
    for step in 0..=1_000 {
        let speed = motor.output(&state);
        times.push(f64::from(step) * time_step);
        speeds.push(speed);
        match controller.update(&setpoint, &speed, time_step) {
            Ok(command) => voltage = command, // finite, and within ±12 V
            Err(error) => eprintln!("bad sample, holding the last command: {error}"),
        }
        state = rk4_step(&motor, &state, &voltage, time_step);
    }

    step_metrics(&times, &speeds, setpoint, &StepConfig::default())
}

fn main() -> Result<(), ControlError> {
    let metrics = run()?;
    println!("rise time:          {:.0} ms", 1e3 * metrics.rise_time);
    println!("overshoot:          {:.1} %", 1e2 * metrics.overshoot);
    println!("steady-state error: {:.3} rad/s", metrics.steady_state_error);
    Ok(())
}
// --8<-- [end:program]

#[test]
fn the_program_prints_what_the_page_says() {
    main().unwrap();
    let metrics = run().unwrap();
    assert_eq!(format!("{:.0}", 1e3 * metrics.rise_time), "89");
    assert_eq!(format!("{:.1}", 1e2 * metrics.overshoot), "0.0");
    assert_eq!(format!("{:.3}", metrics.steady_state_error), "0.002");
}
