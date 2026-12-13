//! A cascaded position servo: a position loop drives a speed loop, which drives the motor voltage.
//!
//! The plant is the motor from the `dc_motor_speed` example with its shaft angle added as a third
//! state, and a brake. The speed loop is that example's PI, with the 12 V supply limit inside it.
//! The position loop is a PI too, so it follows a constant-speed move without lag. Its command, a
//! speed setpoint, is limited to the motor's rated 1000 rad/s. The example runs three scenarios
//! and exits with an error if a result leaves the bounds it states:
//!
//! 1. A 10 rad step with the brake released: the reference response.
//! 2. The same step commanded half a second before the brake releases, as if the drive were enabled
//!    too early, with the loops connected by a [`Cascade`]. The speed loop saturates against the
//!    brake, and the cascade holds the position loop's integrator while it does, so after the
//!    release the shaft moves as it does in the reference.
//! 3. The same, with the loops called by hand and no saturation feedback. The position loop's
//!    integrator winds up for the whole half second, and after the release the shaft nearly
//!    doubles its move before coming back.
//!
//! Run it with `cargo run -p regulate --example dc_motor_position`.

use std::error::Error;

use regulate::loops::Cascade;
use regulate::metrics::{StepConfig, StepMetrics, step_metrics};
use regulate::pid::{Gains, Pid};
use regulate::plants::{DcMotor, Plant, rk4_step};
use regulate::{ControlError, Controller, OutputLimits};

/// The controller's period $\Delta t$, in seconds: both loops run at 1 kHz.
const TIME_STEP: f64 = 1e-3;
/// RK4 sub-steps of the servo per control period, with the voltage held across them.
const PLANT_SUBSTEPS: u32 = 10;
/// Control periods the brake holds the shaft in the late-release runs: half a second.
const BRAKE_STEPS: u32 = 500;
/// Control periods simulated after the release: 4 s, long enough for the last sample to be the
/// final value even after windup.
const RESPONSE_STEPS: u32 = 4_000;
/// One trace row every this many periods.
const ROW_EVERY: u32 = 250;
/// The position step, in radians: about 1.6 turns.
const TARGET: f64 = 10.0;
/// The supply voltage, in volts: the speed loop's limit.
const SUPPLY_VOLTAGE: f64 = 12.0;
/// The motor's rated speed, in rad/s: the position loop's limit. On 12 V the motor reaches only
/// about 570 rad/s.
const RATED_SPEED: f64 = 1_000.0;
/// The speed loop's closed-loop time constant, in seconds, as in `dc_motor_speed`.
const SPEED_LOOP_TIME_CONSTANT: f64 = 0.02;
/// The position loop's proportional gain $k_p$, in (rad/s)/rad.
const POSITION_PROPORTIONAL_GAIN: f64 = 15.0;
/// The position loop's integral gain $k_i$, in (rad/s)/(rad·s).
const POSITION_INTEGRAL_GAIN: f64 = 30.0;

/// Rotor inertia $J$, in kg·m².
const INERTIA: f64 = 2e-5;
/// Viscous friction $b$, in N·m·s.
const FRICTION: f64 = 1e-5;
/// Torque and back-EMF constant $K_t$, in N·m/A.
const MOTOR_CONSTANT: f64 = 0.02;
/// Armature resistance $R$, in ohms.
const RESISTANCE: f64 = 2.0;
/// Armature inductance $L$, in henries.
const INDUCTANCE: f64 = 1e-3;

// --8<-- [start:servo]
/// The motor with its shaft angle as a third state, $x = [\theta, \omega, i]$, and a brake.
///
/// ```math
/// \dot{\theta} = \omega, \qquad
/// J \dot{\omega} = K_t i - b \omega, \qquad
/// L \dot{i} = V - R i - K_t \omega
/// ```
///
/// An engaged brake supplies whatever torque holds the shaft, so $\dot{\theta} = \dot{\omega} = 0$.
/// It is only engaged with the shaft at rest.
#[derive(Debug, Clone, Copy)]
struct Servo {
    /// The motor's speed and current dynamics.
    motor: DcMotor<f64>,
    /// Whether the brake holds the shaft.
    braked: bool,
}

impl Plant<f64, 3> for Servo {
    fn derivative(&self, state: &[f64; 3], voltage: f64) -> [f64; 3] {
        let [_, speed, current] = *state;
        let [angular_acceleration, current_rate] = self.motor.derivative(&[speed, current], voltage);
        if self.braked {
            [0.0, 0.0, current_rate]
        } else {
            [speed, angular_acceleration, current_rate]
        }
    }

    fn output(&self, state: &[f64; 3]) -> f64 {
        let [angle, _, _] = *state;
        angle
    }
}
// --8<-- [end:servo]

/// The sampled response of one run.
#[derive(Debug, Default)]
struct Response {
    /// Sample times $t_k$, in seconds.
    times: Vec<f64>,
    /// Measured shaft angles $\theta_k$, in radians.
    angles: Vec<f64>,
}

impl Response {
    /// Returns the step-response metrics of the samples from `start` on, timed from `start`.
    fn metrics_from(&self, start: f64) -> Result<StepMetrics<f64>, ControlError> {
        let (times, angles): (Vec<f64>, Vec<f64>) = self
            .times
            .iter()
            .zip(&self.angles)
            .filter(|&(&time, _)| time >= start)
            .map(|(&time, &angle)| (time - start, angle))
            .unzip();
        step_metrics(&times, &angles, TARGET, &StepConfig::default())
    }
}

/// Designs the speed loop's PI gains to cancel the motor's mechanical pole, as in
/// `dc_motor_speed`.
///
/// ```math
/// \tau_m = \frac{J R}{R b + K_t^2}, \qquad
/// k_p = \frac{\tau_m}{K \tau_{cl}}, \qquad
/// k_i = \frac{k_p}{\tau_m}
/// ```
fn speed_gains(motor: &DcMotor<f64>) -> Result<Gains<f64>, ControlError> {
    let mechanical_time_constant = INERTIA * RESISTANCE / (RESISTANCE * FRICTION + MOTOR_CONSTANT * MOTOR_CONSTANT);
    let proportional_gain = mechanical_time_constant / (motor.dc_gain() * SPEED_LOOP_TIME_CONSTANT);
    let integral_gain = proportional_gain / mechanical_time_constant;
    Gains::parallel(proportional_gain, integral_gain, 0.0)
}

/// Runs a step to [`TARGET`] from rest, with the brake released after `brake_steps` periods,
/// and records the response.
///
/// Each period `control` reads the angle and speed and returns a voltage, which the drive
/// clamps to the supply and holds while the servo integrates over the period.
fn simulate(
    motor: DcMotor<f64>,
    brake_steps: u32,
    mut control: impl FnMut(f64, f64) -> Result<f64, ControlError>,
) -> Result<Response, ControlError> {
    let supply = OutputLimits::symmetric(SUPPLY_VOLTAGE)?;
    let mut state = [0.0; 3];
    let mut response = Response::default();
    for step in 0..=brake_steps.saturating_add(RESPONSE_STEPS) {
        let servo = Servo {
            motor,
            braked: step < brake_steps,
        };
        let [angle, speed, _] = state;
        let voltage = supply.clamp(control(angle, speed)?);
        response.times.push(f64::from(step) * TIME_STEP);
        response.angles.push(servo.output(&state));
        state = hold(&servo, &state, voltage);
    }
    Ok(response)
}

/// Integrates the servo over one control period with the voltage held: $n$ RK4 sub-steps.
fn hold(servo: &Servo, state: &[f64; 3], voltage: f64) -> [f64; 3] {
    let substep = TIME_STEP / f64::from(PLANT_SUBSTEPS);
    (0..PLANT_SUBSTEPS).fold(*state, |state, _| rk4_step(servo, &state, voltage, substep))
}

/// Prints one row of the metrics table.
fn print_metrics(label: &str, metrics: &StepMetrics<f64>) {
    println!(
        "{label:<30} {:>8.1} ms {:>8.1} % {:>8.1} ms {:>9.4} rad",
        1e3 * metrics.rise_time,
        1e2 * metrics.overshoot,
        1e3 * metrics.settling_time,
        metrics.steady_state_error,
    );
}

/// Returns an error carrying `message` unless `condition` holds.
fn check(condition: bool, message: &str) -> Result<(), Box<dyn Error>> {
    if condition { Ok(()) } else { Err(message.into()) }
}

fn main() -> Result<(), Box<dyn Error>> {
    let motor = DcMotor::new(INERTIA, FRICTION, MOTOR_CONSTANT, RESISTANCE, INDUCTANCE)?;
    let release = f64::from(BRAKE_STEPS) * TIME_STEP;

    // --8<-- [start:cascade]
    let position_gains = Gains::parallel(POSITION_PROPORTIONAL_GAIN, POSITION_INTEGRAL_GAIN, 0.0)?;
    let position_loop = Pid::new(position_gains, OutputLimits::symmetric(RATED_SPEED)?);
    let speed_loop = Pid::new(speed_gains(&motor)?, OutputLimits::symmetric(SUPPLY_VOLTAGE)?);
    // The cascade's measurement is the pair (angle, speed), and its command is the voltage.
    let mut servo = Cascade::new(position_loop, speed_loop);
    let cascaded = simulate(motor, BRAKE_STEPS, |angle, speed| {
        servo.update(&TARGET, &(angle, speed), TIME_STEP)
    })?;
    // --8<-- [end:cascade]

    servo.reset();
    let reference = simulate(motor, 0, |angle, speed| {
        servo.update(&TARGET, &(angle, speed), TIME_STEP)
    })?;

    // --8<-- [start:by_hand]
    // The same two loops called by hand. `Cascade` adds one call before the outer update,
    // `outer.inhibit(inner.saturation())`, which this run leaves out.
    let (mut outer, mut inner) = (position_loop, speed_loop);
    let unprotected = simulate(motor, BRAKE_STEPS, |angle, speed| {
        let speed_setpoint = outer.update(&TARGET, &angle, TIME_STEP)?;
        inner.update(&speed_setpoint, &speed, TIME_STEP)
    })?;
    // --8<-- [end:by_hand]

    let reference_metrics = reference.metrics_from(0.0)?;
    let cascaded_metrics = cascaded.metrics_from(release)?;
    let unprotected_metrics = unprotected.metrics_from(release)?;

    println!("DC motor position servo: position PI over speed PI, +/-{SUPPLY_VOLTAGE} V supply, 1 kHz");
    println!(
        "position loop: k_p = {POSITION_PROPORTIONAL_GAIN} /s, k_i = {POSITION_INTEGRAL_GAIN} /s^2, \
         limit {RATED_SPEED} rad/s; speed loop: k_p = {:.4} V/(rad/s), k_i = {:.4} V/rad",
        speed_loop.gains().proportional(),
        speed_loop.gains().integral(),
    );
    println!();
    println!(
        "{TARGET} rad step commanded at 0 ms, brake released at {:.0} ms",
        1e3 * release
    );
    println!("{:>8} {:>14} {:>14}", "time", "cascade", "by hand");
    let samples = cascaded.times.iter().zip(&cascaded.angles).zip(&unprotected.angles);
    for (step, ((time, angle), unprotected_angle)) in (0_u32..).zip(samples) {
        if step.is_multiple_of(ROW_EVERY) {
            println!("{:>5.0} ms {angle:>10.3} rad {unprotected_angle:>10.3} rad", 1e3 * time);
        }
    }
    println!();
    println!("metrics from the brake release");
    println!(
        "{:<30} {:>11} {:>10} {:>11} {:>13}",
        "", "rise time", "overshoot", "settling", "ss error"
    );
    print_metrics("brake released, reference", &reference_metrics);
    print_metrics("released late, cascade", &cascaded_metrics);
    print_metrics("released late, by hand", &unprotected_metrics);

    check(
        (cascaded_metrics.overshoot - reference_metrics.overshoot).abs() < 0.01
            && (cascaded_metrics.settling_time / reference_metrics.settling_time - 1.0).abs() < 0.1,
        "with saturation feedback, the late release should move like the reference: overshoot within \
         1 point and settling time within 10%",
    )?;
    check(
        unprotected_metrics.overshoot > 0.5,
        "without saturation feedback, the wound-up position integrator should overshoot by more than 50%",
    )?;
    check(
        cascaded_metrics.settling_time < unprotected_metrics.settling_time,
        "with saturation feedback, the late release should settle sooner than without",
    )?;
    let errors =
        [reference_metrics, cascaded_metrics, unprotected_metrics].map(|metrics| metrics.steady_state_error.abs());
    check(
        errors.iter().all(|&error| error < 0.01),
        "integral action should remove the steady-state error",
    )?;
    Ok(())
}
