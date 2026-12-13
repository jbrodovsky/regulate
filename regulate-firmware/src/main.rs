//! The DC motor speed loop on a Cortex-M4F, in `f32`, reporting over semihosting.
//!
//! This is the `dc_motor_speed` example's 300 rad/s step with the supply limit inside the
//! controller, as firmware. A [`Pid<f32>`] closes the loop around a [`DcMotor<f32>`] that the
//! microcontroller simulates itself; on real hardware the speed would come from an encoder and the
//! command would set a PWM duty cycle, and those two lines are all that change. The binary prints
//! a `row` line every 50 ms, computes the step-response metrics from a fixed buffer (no
//! allocator), and reports the controller's size and, on the target, its cost per update.
//!
//! Built for `thumbv7em-none-eabihf` it is `no_std` and `no_main`, with cortex-m-rt and
//! semihosting, and runs under `qemu-system-arm -machine mps2-an386`. Built for the host it runs
//! the same loop with std and prints the same rows. `--compare FILE` then checks a target run's
//! output against them, which is what CI does.

#![cfg_attr(target_os = "none", no_std)]
#![cfg_attr(target_os = "none", no_main)]

use core::fmt::{self, Write};

use regulate::metrics::{StepConfig, step_metrics};
use regulate::pid::{Gains, Pid};
use regulate::plants::{DcMotor, Plant, rk4_step};
use regulate::{ControlError, Controller, OutputLimits};

/// The controller's period $\Delta t$, in seconds: a 1 kHz loop.
const TIME_STEP: f32 = 1e-3;
/// RK4 sub-steps of the simulated motor per control period, with the voltage held across them.
const PLANT_SUBSTEPS: u16 = 10;
/// Samples recorded: 1 s of control periods and the initial one.
const SAMPLES: usize = 1_001;
/// One `row` line every this many periods.
const ROW_EVERY: u16 = 50;
/// The supply voltage, in volts: the drive can apply $\pm 12$ V and no more.
const SUPPLY_VOLTAGE: f32 = 12.0;
/// The speed setpoint $r$, in rad/s (about 2900 rpm).
const SETPOINT: f32 = 300.0;
/// The closed-loop time constant the PI gains are designed for, in seconds.
const CLOSED_LOOP_TIME_CONSTANT: f32 = 0.02;
/// The largest steady-state error accepted, in rad/s.
const SETTLED: f32 = 0.01;

/// Rotor inertia $J$, in kg·m².
const INERTIA: f32 = 2e-5;
/// Viscous friction $b$, in N·m·s.
const FRICTION: f32 = 1e-5;
/// Torque and back-EMF constant $K_t$, in N·m/A.
const MOTOR_CONSTANT: f32 = 0.02;
/// Armature resistance $R$, in ohms.
const RESISTANCE: f32 = 2.0;
/// Armature inductance $L$, in henries.
const INDUCTANCE: f32 = 1e-3;

/// The largest difference allowed between a target run's numbers and the host's.
#[cfg(not(target_os = "none"))]
const TOLERANCE: f32 = 1e-4;

/// Why a run stopped.
#[derive(Debug)]
enum Failure {
    /// The controller, the plant or the metrics rejected an input.
    Control(ControlError),
    /// The loop did not settle on the setpoint: the steady-state error, in rad/s.
    Unsettled(f32),
    /// Writing the report failed.
    Output,
}

impl From<ControlError> for Failure {
    fn from(error: ControlError) -> Self {
        Self::Control(error)
    }
}

impl From<fmt::Error> for Failure {
    fn from(_: fmt::Error) -> Self {
        Self::Output
    }
}

impl fmt::Display for Failure {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Control(error) => write!(formatter, "control: {error}"),
            Self::Unsettled(error) => write!(formatter, "steady-state error {error} rad/s"),
            Self::Output => formatter.write_str("could not write the report"),
        }
    }
}

/// A free-running timer, for the cost per update.
trait Clock {
    /// The current timestamp.
    fn now(&mut self) -> u32;
    /// The ticks from `start` to `end`.
    fn ticks(&self, start: u32, end: u32) -> u32;
}

/// What a run measures besides its report.
#[derive(Clone, Copy, Debug)]
struct Totals {
    /// Controller updates run.
    updates: u32,
    /// Clock ticks spent in [`Controller::update`], summed in `f64`: exact below $2^{53}$.
    ticks: f64,
}

/// Designs PI gains that cancel the motor's mechanical pole, as in the desktop example.
///
/// ```math
/// \tau_m = \frac{J R}{R b + K_t^2}, \qquad
/// k_p = \frac{\tau_m}{K \tau_{cl}}, \qquad
/// k_i = \frac{k_p}{\tau_m}
/// ```
fn pi_gains(motor: &DcMotor<f32>) -> Result<Gains<f32>, ControlError> {
    let mechanical_time_constant = INERTIA * RESISTANCE / (RESISTANCE * FRICTION + MOTOR_CONSTANT * MOTOR_CONSTANT);
    let proportional_gain = mechanical_time_constant / (motor.dc_gain() * CLOSED_LOOP_TIME_CONSTANT);
    let integral_gain = proportional_gain / mechanical_time_constant;
    Gains::parallel(proportional_gain, integral_gain, 0.0)
}

/// Integrates the simulated motor over one control period with the voltage held.
fn hold(motor: &DcMotor<f32>, state: [f32; 2], voltage: f32) -> [f32; 2] {
    let substep = TIME_STEP / f32::from(PLANT_SUBSTEPS);
    (0..PLANT_SUBSTEPS).fold(state, |state, _| rk4_step(motor, &state, voltage, substep))
}

// --8<-- [start:loop]
/// Runs the step, writing a `row` line (period, speed, voltage) every [`ROW_EVERY`] periods and
/// then a `metrics` line (rise time, overshoot, settling time, steady-state error).
fn run(out: &mut impl Write, clock: &mut impl Clock) -> Result<Totals, Failure> {
    let motor = DcMotor::new(INERTIA, FRICTION, MOTOR_CONSTANT, RESISTANCE, INDUCTANCE)?;
    let mut controller = Pid::new(pi_gains(&motor)?, OutputLimits::symmetric(SUPPLY_VOLTAGE)?);
    let mut times = [0.0_f32; SAMPLES];
    let mut speeds = [0.0_f32; SAMPLES];
    let mut state = [0.0_f32; 2];
    let mut totals = Totals { updates: 0, ticks: 0.0 };
    for ((period, time), recorded_speed) in (0_u16..).zip(&mut times).zip(&mut speeds) {
        // On hardware: read the encoder.
        let speed = motor.output(&state);
        let start = clock.now();
        let voltage = controller.update(&SETPOINT, &speed, TIME_STEP)?;
        let end = clock.now();
        // On hardware: set the PWM duty cycle to voltage / SUPPLY_VOLTAGE.
        state = hold(&motor, state, voltage);
        totals.updates = totals.updates.saturating_add(1);
        totals.ticks += f64::from(clock.ticks(start, end));
        *time = f32::from(period) * TIME_STEP;
        *recorded_speed = speed;
        if period.is_multiple_of(ROW_EVERY) {
            writeln!(out, "row {period} {speed} {voltage}")?;
        }
    }
    let metrics = step_metrics(&times, &speeds, SETPOINT, &StepConfig::default())?;
    writeln!(
        out,
        "metrics {} {} {} {}",
        metrics.rise_time, metrics.overshoot, metrics.settling_time, metrics.steady_state_error
    )?;
    writeln!(
        out,
        "rise time {:.1} ms, overshoot {:.2} %, settling time {:.1} ms, steady-state error {:.4} rad/s",
        1e3 * metrics.rise_time,
        1e2 * metrics.overshoot,
        1e3 * metrics.settling_time,
        metrics.steady_state_error,
    )?;
    writeln!(out, "controller state {} bytes", core::mem::size_of::<Pid<f32>>())?;
    if metrics.steady_state_error.abs() > SETTLED {
        return Err(Failure::Unsettled(metrics.steady_state_error));
    }
    Ok(totals)
}
// --8<-- [end:loop]

/// The bare-metal entry point, timer and output.
#[cfg(target_os = "none")]
mod target {
    use core::fmt::Write;

    use cortex_m::peripheral::SYST;
    use cortex_m::peripheral::syst::SystClkSource;
    use cortex_m_rt::entry;
    use cortex_m_semihosting::{debug, hio};
    use panic_semihosting as _;

    use super::{Clock, Failure, run};

    /// The SysTick reload: its counter is 24 bits wide.
    const RELOAD: u32 = 0x00FF_FFFF;
    /// Instructions in the calibration delay loop.
    const CALIBRATION: u32 = 10_000_000;

    /// SysTick, counting down from [`RELOAD`] at the core clock.
    struct SysTick;

    impl Clock for SysTick {
        fn now(&mut self) -> u32 {
            SYST::get_current()
        }

        fn ticks(&self, start: u32, end: u32) -> u32 {
            start.wrapping_sub(end) & RELOAD
        }
    }

    #[entry]
    fn main() -> ! {
        let status = match report() {
            Ok(()) => debug::EXIT_SUCCESS,
            Err(failure) => {
                if let Ok(mut out) = hio::hstderr() {
                    let _ = writeln!(out, "error: {failure}");
                }
                debug::EXIT_FAILURE
            }
        };
        debug::exit(status);
        loop {
            cortex_m::asm::wfi();
        }
    }

    // --8<-- [start:target]
    /// Runs the loop, then measures the cost per update against a delay loop of known length.
    fn report() -> Result<(), Failure> {
        let mut out = hio::hstdout().map_err(|()| Failure::Output)?;
        let peripherals = cortex_m::Peripherals::take().ok_or(Failure::Output)?;
        let mut systick = peripherals.SYST;
        systick.set_clock_source(SystClkSource::Core);
        systick.set_reload(RELOAD);
        systick.clear_current();
        systick.enable_counter();
        writeln!(out, "regulate firmware: PI speed loop in f32 on a Cortex-M4F")?;
        let mut clock = SysTick;
        let totals = run(&mut out, &mut clock)?;
        // `delay(n)` runs n / 2 iterations of a two-instruction loop. Under QEMU's `-icount`,
        // SysTick advances in proportion to instructions executed, so the ratio of tick counts
        // is a ratio of instruction counts. On hardware it would be a ratio of cycles to the
        // delay loop's, which is not one instruction per cycle.
        let start = clock.now();
        cortex_m::asm::delay(CALIBRATION);
        let end = clock.now();
        let calibration = clock.ticks(start, end);
        let per_update = f64::from(CALIBRATION) * totals.ticks / (f64::from(calibration) * f64::from(totals.updates));
        writeln!(
            out,
            "SysTick: {:.0} ticks for {} updates, {calibration} for the delay loop",
            totals.ticks, totals.updates
        )?;
        writeln!(out, "instructions per update (QEMU -icount): {per_update:.0}")?;
        Ok(())
    }
    // --8<-- [end:target]
}

/// The host build: runs the loop with std and optionally compares a target run's numbers.
#[cfg(not(target_os = "none"))]
fn main() -> Result<(), Box<dyn std::error::Error>> {
    /// No timer on the host.
    struct NoClock;

    impl Clock for NoClock {
        fn now(&mut self) -> u32 {
            0
        }

        fn ticks(&self, _start: u32, _end: u32) -> u32 {
            0
        }
    }

    let mut report = String::new();
    run(&mut report, &mut NoClock).map_err(|failure| failure.to_string())?;
    print!("{report}");
    let arguments: Vec<String> = std::env::args().skip(1).collect();
    if let [flag, path] = arguments.as_slice()
        && flag == "--compare"
    {
        let target = std::fs::read_to_string(path)?;
        compare(&report, &target)?;
    } else if !arguments.is_empty() {
        return Err("usage: regulate-firmware [--compare FILE]".into());
    }
    Ok(())
}

/// A tagged line of numbers: `row` (period, speed, voltage) or `metrics`.
#[cfg(not(target_os = "none"))]
type Record = (String, Vec<f32>);

/// The `row` and `metrics` lines of a report.
#[cfg(not(target_os = "none"))]
fn records(report: &str) -> Result<Vec<Record>, Box<dyn std::error::Error>> {
    report
        .lines()
        .filter_map(|line| {
            let (tag, numbers) = line.split_once(' ')?;
            matches!(tag, "row" | "metrics").then_some((tag, numbers))
        })
        .map(|(tag, numbers)| {
            let values = numbers
                .split_whitespace()
                .map(str::parse)
                .collect::<Result<Vec<f32>, _>>()?;
            Ok((tag.to_owned(), values))
        })
        .collect()
}

/// Fails unless the target's `row` and `metrics` lines match the host's to [`TOLERANCE`].
#[cfg(not(target_os = "none"))]
fn compare(host: &str, target: &str) -> Result<(), Box<dyn std::error::Error>> {
    let (host, target) = (records(host)?, records(target)?);
    if host.len() != target.len() {
        return Err(format!("{} records on the host, {} from the target", host.len(), target.len()).into());
    }
    let mut largest = 0.0_f32;
    for ((tag, values), (target_tag, target_values)) in host.iter().zip(&target) {
        if tag != target_tag || values.len() != target_values.len() {
            return Err(format!("host record {tag} {values:?} against target {target_tag} {target_values:?}").into());
        }
        for (value, target_value) in values.iter().zip(target_values) {
            largest = largest.max((value - target_value).abs());
        }
    }
    println!(
        "target matches host on {} records: largest difference {largest:.1e} (tolerance {TOLERANCE:.0e})",
        host.len()
    );
    if largest > TOLERANCE {
        return Err("the target's numbers differ from the host's".into());
    }
    Ok(())
}
