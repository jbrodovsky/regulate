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
//! Run it with `cargo run -p regulate-examples --example dc_motor_position`.

use std::error::Error;

use regulate::loops::Cascade;
use regulate::pid::{Gains, Pid};
use regulate::plants::{DcMotor, Plant};
use regulate::{ControlError, Controller, OutputLimits};
use regulate_examples::dc_motor::{HOBBY_MOTOR, SUPPLY_VOLTAGE};
use regulate_examples::figure::{Color, Corner, Figure};
use regulate_examples::harness::{Options, Response, check, print_metrics, print_metrics_header};
use regulate_examples::hold;

/// The controller's period $\Delta t$, in seconds: both loops run at 1 kHz.
const TIME_STEP: f64 = 1e-3;
/// RK4 sub-steps of the servo per control period, with the voltage held across them.
const PLANT_SUBSTEPS: u16 = 10;
/// Control periods the brake holds the shaft in the late-release runs: half a second.
const BRAKE_STEPS: u32 = 500;
/// Control periods simulated after the release: 4 s, long enough for the last sample to be the
/// final value even after windup.
const RESPONSE_STEPS: u32 = 4_000;
/// One trace row every this many periods.
const ROW_EVERY: u32 = 250;
/// The position step, in radians: about 1.6 turns.
const TARGET: f64 = 10.0;
/// The motor's rated speed, in rad/s: the position loop's limit. On 12 V the motor reaches only
/// about 570 rad/s.
const RATED_SPEED: f64 = 1_000.0;
/// The speed loop's closed-loop time constant, in seconds, as in `dc_motor_speed`.
const SPEED_LOOP_TIME_CONSTANT: f64 = 0.02;
/// The position loop's proportional gain $k_p$, in (rad/s)/rad.
const POSITION_PROPORTIONAL_GAIN: f64 = 15.0;
/// The position loop's integral gain $k_i$, in (rad/s)/(rad·s).
const POSITION_INTEGRAL_GAIN: f64 = 30.0;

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

impl Plant<f64> for Servo {
    type State = [f64; 3];
    type Input = f64;
    type Output = f64;

    fn derivative(&self, state: &[f64; 3], voltage: &f64) -> [f64; 3] {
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
        response.record(f64::from(step) * TIME_STEP, servo.output(&state), voltage);
        state = hold(&servo, &state, &voltage, TIME_STEP, PLANT_SUBSTEPS);
    }
    Ok(response)
}

/// The first 3 s of a response.
fn first_seconds(points: impl Iterator<Item = (f64, f64)>) -> impl Iterator<Item = (f64, f64)> {
    points.take_while(|&(time, _)| time <= 3.0)
}

fn main() -> Result<(), Box<dyn Error>> {
    let options = Options::from_env()?;
    let motor = HOBBY_MOTOR.plant()?;
    let release = f64::from(BRAKE_STEPS) * TIME_STEP;

    // --8<-- [start:cascade]
    let position_gains = Gains::parallel(POSITION_PROPORTIONAL_GAIN, POSITION_INTEGRAL_GAIN, 0.0)?;
    let position_loop = Pid::new(position_gains, OutputLimits::symmetric(RATED_SPEED)?);
    let speed_loop = Pid::new(
        HOBBY_MOTOR.pi_gains(SPEED_LOOP_TIME_CONSTANT)?,
        OutputLimits::symmetric(SUPPLY_VOLTAGE)?,
    );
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

    let reference_metrics = reference.metrics_from(0.0, TARGET)?;
    let cascaded_metrics = cascaded.metrics_from(release, TARGET)?;
    let unprotected_metrics = unprotected.metrics_from(release, TARGET)?;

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
    let samples = cascaded.times.iter().zip(&cascaded.outputs).zip(&unprotected.outputs);
    for (step, ((time, angle), unprotected_angle)) in (0_u32..).zip(samples) {
        if step.is_multiple_of(ROW_EVERY) {
            println!("{:>5.0} ms {angle:>10.3} rad {unprotected_angle:>10.3} rad", 1e3 * time);
        }
    }
    println!();
    println!("metrics from the brake release");
    print_metrics_header();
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
    options.save(
        "dc_motor_position",
        &Figure::new("time (s)", "shaft angle (rad)")
            .line("setpoint", Color::Black, [(0.0, TARGET), (3.0, TARGET)])
            .line(
                "by hand, no saturation feedback",
                Color::Orange,
                first_seconds(unprotected.output_points()),
            )
            .line("cascade", Color::Blue, first_seconds(cascaded.output_points()))
            .legend(Corner::UpperRight)
            .panel("voltage (V)")
            .line("", Color::Orange, first_seconds(unprotected.command_points()))
            .line("", Color::Blue, first_seconds(cascaded.command_points()))
            .limit("supply", SUPPLY_VOLTAGE)
            .limit("", -SUPPLY_VOLTAGE)
            .legend(Corner::UpperRight),
    )?;

    let errors =
        [reference_metrics, cascaded_metrics, unprotected_metrics].map(|metrics| metrics.steady_state_error.abs());
    check(
        errors.iter().all(|&error| error < 0.01),
        "integral action should remove the steady-state error",
    )?;
    Ok(())
}
