//! Instructions per controller update on a Cortex-M4F, in `f32`, counted under QEMU.
//!
//! The same cases as the desktop suite in `regulate/benches/controllers.rs`. Built for
//! `thumbv7em-none-eabihf`, the binary runs each case [`UPDATES`] times on warm state and prints a
//! Markdown table, which is committed as `baseline.md` and included in docs/benchmarks.md.
//!
//! Built for the host, it runs every case once through to show that none fails, and
//! `--compare REPORT BASELINE` checks a new table against the committed one, which is what CI does.

#![cfg_attr(target_os = "none", no_std)]
#![cfg_attr(target_os = "none", no_main)]

use core::fmt;
use core::hint::black_box;

use nalgebra::{
    Matrix2, Matrix2x4, Matrix2x6, Matrix3, Matrix4, Matrix4x2, UnitQuaternion, Vector2, Vector3, Vector4, Vector6,
};
use regulate::allocation::{WlsConfig, redistributed_pseudo_inverse, weighted_least_squares};
use regulate::compensator::{FilteredDerivative, LeadLag, LowPass, SecondOrderLowPass};
use regulate::geometric::{
    AttitudeController, AttitudeGains, AttitudeReference, AttitudeState, PoseController, PoseReference, PoseState,
    PositionGains,
};
use regulate::limits::RateLimiter;
use regulate::linear::{DiscreteStateSpace, StateFeedback, lqr_gain};
use regulate::loops::HeadingLoop;
use regulate::nonlinear::{Indi, IndiMeasurement, PhaseState, SlidingMode, SlidingModeConfig};
use regulate::pid::{AntiWindup, Gains, Pid};
use regulate::{ControlError, Controller, OutputLimits};

/// Updates per case. One SysTick tick spans many instructions under QEMU, so a single update is too
/// short to time.
const UPDATES: u32 = 1_000;

/// Why a run stopped.
#[derive(Debug)]
enum Failure {
    /// A case was set up wrongly, or its controller rejected an input.
    Control(ControlError),
    /// Writing the report failed.
    #[cfg(target_os = "none")]
    Output,
}

impl From<ControlError> for Failure {
    fn from(error: ControlError) -> Self {
        Self::Control(error)
    }
}

#[cfg(target_os = "none")]
impl From<fmt::Error> for Failure {
    fn from(_: fmt::Error) -> Self {
        Self::Output
    }
}

impl fmt::Display for Failure {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Control(error) => write!(formatter, "control: {error}"),
            #[cfg(target_os = "none")]
            Self::Output => formatter.write_str("could not write the report"),
        }
    }
}

/// What to do with each case.
trait Meter {
    /// Measures one case: its name, what it runs, and one update on warm state.
    fn measure(
        &mut self,
        name: &str,
        description: &str,
        update: impl FnMut() -> Result<(), ControlError>,
    ) -> Result<(), Failure>;
}

/// Runs an update [`UPDATES`] times.
#[inline(never)]
fn repeat(mut update: impl FnMut() -> Result<(), ControlError>) -> Result<(), ControlError> {
    for _ in 0..UPDATES {
        update()?;
    }
    Ok(())
}

/// Measures every case. Controllers and inputs go through [`black_box`], so the compiler cannot fold
/// their values into the code.
fn run(meter: &mut impl Meter) -> Result<(), Failure> {
    pid(meter)?;
    heading(meter)?;
    filters(meter)?;
    state_feedback(meter)?;
    nonlinear(meter)?;
    geometric(meter)?;
    allocation(meter)
}

/// PID with derivative filter, rate limit and back-calculation anti-windup.
fn pid(meter: &mut impl Meter) -> Result<(), Failure> {
    let gains = Gains::parallel(2.0_f32, 0.5, 0.1)?;
    let mut controller = black_box(
        Pid::builder(gains, OutputLimits::symmetric(10.0)?)
            .derivative_filter(0.01)
            .rate_limit(100.0)
            .anti_windup(AntiWindup::BackCalculation { tracking_time: 0.1 })
            .build()?,
    );
    meter.measure(
        "pid_update",
        "PID with derivative filter, rate limit and back-calculation",
        || {
            black_box(controller.update(black_box(&1.0), black_box(&0.9), black_box(0.001))?);
            Ok(())
        },
    )
}

/// A heading loop, with an error that has to be wrapped.
fn heading(meter: &mut impl Meter) -> Result<(), Failure> {
    let mut controller = black_box(HeadingLoop::new(0.5_f32, OutputLimits::symmetric(0.3)?)?);
    meter.measure("heading_loop_update", "Heading loop, across ±180°", || {
        black_box(controller.update(black_box(&-3.0), black_box(&3.0), black_box(0.001))?);
        Ok(())
    })
}

/// Filters at a fixed step (coefficients cached).
fn filters(meter: &mut impl Meter) -> Result<(), Failure> {
    let mut lead_lag = black_box(LeadLag::new(2.0_f32, 5.0, 50.0)?);
    meter.measure(
        "lead_lag_update",
        "Lead-lag at a fixed step (cached coefficients)",
        || {
            black_box(lead_lag.update(black_box(0.3), black_box(0.001))?);
            Ok(())
        },
    )?;
    let mut low_pass = black_box(LowPass::new(50.0_f32)?);
    meter.measure("low_pass_update", "First-order low-pass (cached coefficients)", || {
        black_box(low_pass.update(black_box(0.3), black_box(0.001))?);
        Ok(())
    })?;
    let mut second_order = black_box(SecondOrderLowPass::new(50.0_f32, 0.7)?);
    meter.measure(
        "second_order_low_pass_update",
        "Second-order low-pass (cached coefficients)",
        || {
            black_box(second_order.update(black_box(0.3), black_box(0.001))?);
            Ok(())
        },
    )?;
    let mut derivative = black_box(FilteredDerivative::new(50.0_f32)?);
    meter.measure(
        "filtered_derivative_update",
        "Filtered derivative (cached coefficients)",
        || {
            black_box(derivative.update(black_box(0.3), black_box(0.001))?);
            Ok(())
        },
    )?;
    let mut ramp = black_box(RateLimiter::new(0.1_f32)?);
    meter.measure("rate_limiter_update", "Rate limiter, while ramping", || {
        black_box(ramp.update(black_box(1.0), black_box(0.001))?);
        Ok(())
    })
}

/// Saturated full-state feedback, 4 states and 2 inputs, alone and with reference feedforward.
fn state_feedback(meter: &mut impl Meter) -> Result<(), Failure> {
    let a = Matrix4::new(
        1.0_f32, 0.01, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.01, 0.0, 0.0, 0.0, 1.0,
    );
    let b = Matrix4x2::new(0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.0, 0.01);
    let gain = lqr_gain(&a, &b, &Matrix4::identity(), &Matrix2::identity())?;
    let mut controller = black_box(StateFeedback::new(gain, [OutputLimits::symmetric(1.0)?; 2])?);
    let reference = Vector4::zeros();
    let state = Vector4::new(0.1, 0.0, -0.1, 0.0);
    meter.measure(
        "state_feedback_4x2_update",
        "Saturated LQR state feedback, 4 states, 2 inputs",
        || {
            black_box(controller.update(black_box(&reference), black_box(&state), black_box(0.01))?);
            Ok(())
        },
    )?;

    let positions = Matrix2x4::new(1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0);
    let plant = DiscreteStateSpace::new(a, b, positions, Matrix2::zeros(), 0.01)?;
    let gains = black_box(plant.reference_gains()?);
    let setpoint = Vector2::new(0.2, -0.2);
    meter.measure(
        "reference_feedforward_4x2_update",
        "The same with reference feedforward, for a moving setpoint",
        || {
            let (reference, feedforward) = gains.equilibrium(black_box(&setpoint));
            black_box(controller.update_with_feedforward(
                &reference,
                black_box(&state),
                &feedforward,
                black_box(0.01),
            )?);
            Ok(())
        },
    )
}

/// Sliding mode control inside the boundary layer, and INDI on 3 axes with 3 actuators.
fn nonlinear(meter: &mut impl Meter) -> Result<(), Failure> {
    let config = SlidingModeConfig {
        surface_slope: 2.0_f32,
        switching_gain: 1.0,
        boundary_layer: 0.1,
    };
    let mut sliding_mode = black_box(SlidingMode::new(config, OutputLimits::symmetric(10.0)?)?);
    let target = PhaseState { value: 0.0, rate: 0.0 };
    let state = PhaseState {
        value: 0.02,
        rate: 0.02,
    };
    meter.measure(
        "sliding_mode_update",
        "Sliding mode control inside the boundary layer",
        || {
            black_box(sliding_mode.update(black_box(&target), black_box(&state), black_box(0.01))?);
            Ok(())
        },
    )?;

    let effectiveness = Matrix3::new(2.0_f32, 0.1, 0.0, 0.0, 1.5, 0.2, 0.1, 0.0, 1.0);
    let mut indi = black_box(Indi::new(effectiveness, [OutputLimits::symmetric(1.0)?; 3])?);
    let desired = Vector3::new(0.3, -0.1, 0.2);
    let measured = IndiMeasurement {
        acceleration: Vector3::new(0.1, 0.0, -0.1),
        actuator: Vector3::new(0.2, 0.1, 0.0),
    };
    meter.measure("indi_3x3_update", "INDI, 3 axes and 3 actuators", || {
        black_box(indi.update(black_box(&desired), black_box(&measured), black_box(0.01))?);
        Ok(())
    })
}

/// Geometric attitude tracking on SO(3), and pose tracking on SE(3) around it.
fn geometric(meter: &mut impl Meter) -> Result<(), Failure> {
    let inertia = Matrix3::from_diagonal(&Vector3::new(0.02_f32, 0.02, 0.04));
    let gains = AttitudeGains {
        attitude: 0.5,
        rate: 0.2,
    };
    let mut attitude = black_box(AttitudeController::new(
        gains,
        inertia,
        [OutputLimits::symmetric(1.0)?; 3],
    )?);
    let reference = AttitudeReference {
        attitude: UnitQuaternion::from_euler_angles(0.1, -0.2, 0.3),
        angular_velocity: Vector3::new(0.0, 0.5, 0.0),
        angular_acceleration: Vector3::new(0.1, 0.0, 0.0),
    };
    let state = AttitudeState {
        attitude: UnitQuaternion::from_euler_angles(0.0, 0.1, 0.2),
        angular_velocity: Vector3::new(0.1, 0.0, -0.1),
    };
    meter.measure(
        "attitude_update",
        "Geometric attitude tracking on SO(3), with feedforward",
        || {
            black_box(attitude.update(black_box(&reference), black_box(&state), black_box(0.01))?);
            Ok(())
        },
    )?;

    let position_gains = PositionGains {
        position: 2.0,
        velocity: 4.0,
    };
    let gravity = Vector3::new(0.0, 0.0, -9.81);
    let mut pose = black_box(PoseController::new(
        position_gains,
        2.0,
        gravity,
        [OutputLimits::symmetric(40.0)?; 3],
        attitude,
    )?);
    let pose_reference = PoseReference {
        position: Vector3::new(1.0, 0.0, 10.0),
        velocity: Vector3::new(0.5, 0.0, 0.0),
        acceleration: Vector3::zeros(),
        attitude: reference,
    };
    let pose_state = PoseState {
        position: Vector3::new(0.9, 0.1, 9.8),
        velocity: Vector3::new(0.4, 0.0, 0.1),
        attitude: state,
    };
    meter.measure(
        "pose_update",
        "Pose tracking on SE(3) (position loop around the attitude loop)",
        || {
            black_box(pose.update(black_box(&pose_reference), black_box(&pose_state), black_box(0.01))?);
            Ok(())
        },
    )
}

/// Control allocation, 2 virtual axes and 6 actuators, with saturation active.
fn allocation(meter: &mut impl Meter) -> Result<(), Failure> {
    let effectiveness = Matrix2x6::new(1.0_f32, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, -1.0, 0.5, -0.5, 0.0, 0.0);
    let limits = black_box([OutputLimits::symmetric(0.3)?; 6]);
    let desired = Vector2::new(1.5, 0.4);
    let config = black_box(WlsConfig {
        virtual_weights: Vector2::new(1.0, 1.0),
        actuator_weights: Vector6::repeat(1.0),
        preferred: Vector6::zeros(),
        priority: 1.0e4,
    });
    meter.measure(
        "redistributed_pinv_2x6",
        "Redistributed pseudo-inverse, 2 axes, 6 actuators, saturating",
        || {
            black_box(redistributed_pseudo_inverse(
                black_box(&effectiveness),
                black_box(&desired),
                &limits,
            )?);
            Ok(())
        },
    )?;
    meter.measure("wls_2x6", "Active-set weighted least squares, same problem", || {
        black_box(weighted_least_squares(
            &config,
            black_box(&effectiveness),
            black_box(&desired),
            &limits,
        )?);
        Ok(())
    })
}

/// The bare-metal entry point and the instruction counter.
#[cfg(target_os = "none")]
mod target {
    use core::fmt::Write;
    use core::hint::black_box;

    use cortex_m::peripheral::SYST;
    use cortex_m::peripheral::syst::SystClkSource;
    use cortex_m_rt::entry;
    use cortex_m_semihosting::hio::{self, HostStream};
    use cortex_m_semihosting::{debug, hprintln};
    use panic_semihosting as _;
    use regulate::ControlError;

    use super::{Failure, Meter, UPDATES, repeat, run};

    /// The SysTick reload: its counter is 24 bits wide.
    const RELOAD: u32 = 0x00FF_FFFF;
    /// Turns of the calibration delay loop.
    const DELAY_TURNS: u32 = 10_000_000;
    /// Instructions in one turn: a decrement and a branch.
    const INSTRUCTIONS_PER_TURN: f64 = 2.0;

    /// SysTick ticks spent in `work`.
    fn ticks(work: impl FnOnce() -> Result<(), ControlError>) -> Result<u32, ControlError> {
        let start = SYST::get_current();
        work()?;
        Ok(start.wrapping_sub(SYST::get_current()) & RELOAD) // it counts down
    }

    /// Counts instructions with SysTick, and writes a table row per case.
    struct InstructionCounter {
        /// The report.
        out: HostStream,
        /// Instructions per tick.
        instructions_per_tick: f64,
        /// Ticks for [`UPDATES`] turns of an empty loop.
        empty: u32,
    }

    impl Meter for InstructionCounter {
        fn measure(
            &mut self,
            name: &str,
            description: &str,
            mut update: impl FnMut() -> Result<(), ControlError>,
        ) -> Result<(), Failure> {
            repeat(&mut update)?; // to reach warm state
            let measured = ticks(|| repeat(&mut update))?;
            let net = f64::from(measured) - f64::from(self.empty);
            let per_update = self.instructions_per_tick * net / f64::from(UPDATES);
            writeln!(self.out, "| `{name}` | {description} | {per_update:.0} |")?;
            Ok(())
        }
    }

    // --8<-- [start:report]
    /// Calibrates SysTick against a delay loop of known length, then measures every case.
    fn report() -> Result<(), Failure> {
        let peripherals = cortex_m::Peripherals::take().ok_or(Failure::Output)?;
        let mut systick = peripherals.SYST;
        systick.set_clock_source(SystClkSource::Core);
        systick.set_reload(RELOAD);
        systick.clear_current();
        systick.enable_counter();
        // `delay(n)` runs n + 1 turns of a two-instruction loop. Under QEMU's `-icount`, SysTick
        // advances in proportion to the instructions executed: one tick is 40 of them here, since
        // each takes 1 ns and the board's clock runs at 25 MHz.
        let calibration = ticks(|| {
            cortex_m::asm::delay(DELAY_TURNS);
            Ok(())
        })?;
        let empty = ticks(|| {
            repeat(|| {
                black_box(0.0_f32);
                Ok(())
            })
        })?;
        let mut out = hio::hstdout().map_err(|()| Failure::Output)?;
        writeln!(out, "| Benchmark | What it runs | Instructions |\n|---|---|---:|")?;
        run(&mut InstructionCounter {
            out,
            instructions_per_tick: INSTRUCTIONS_PER_TURN * f64::from(DELAY_TURNS) / f64::from(calibration),
            empty,
        })
    }
    // --8<-- [end:report]

    #[entry]
    fn main() -> ! {
        let status = match report() {
            Ok(()) => debug::EXIT_SUCCESS,
            Err(failure) => {
                hprintln!("error: {}", failure);
                debug::EXIT_FAILURE
            }
        };
        debug::exit(status);
        loop {
            cortex_m::asm::wfi();
        }
    }
}

/// The host build: runs every case, and optionally compares two tables.
#[cfg(not(target_os = "none"))]
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let arguments: Vec<String> = std::env::args().skip(1).collect();
    match arguments.as_slice() {
        [] => {
            run(&mut Rehearsal).map_err(|failure| failure.to_string())?;
            Ok(())
        }
        [flag, report, baseline] if flag == "--compare" => {
            let summary = compare(&std::fs::read_to_string(report)?, &std::fs::read_to_string(baseline)?)?;
            println!("{summary}");
            Ok(())
        }
        _ => Err("usage: regulate-benchmarks [--compare REPORT BASELINE]".into()),
    }
}

/// The largest change in a count that passes, relative to the baseline.
#[cfg(not(target_os = "none"))]
const TOLERANCE: f64 = 0.1;

/// Runs each case without measuring it.
#[cfg(not(target_os = "none"))]
#[derive(Debug)]
struct Rehearsal;

#[cfg(not(target_os = "none"))]
impl Meter for Rehearsal {
    fn measure(
        &mut self,
        name: &str,
        _description: &str,
        update: impl FnMut() -> Result<(), ControlError>,
    ) -> Result<(), Failure> {
        repeat(update)?;
        println!("{name}: ok");
        Ok(())
    }
}

/// The name and instruction count of each row of a table.
#[cfg(not(target_os = "none"))]
fn counts(table: &str) -> Result<Vec<(&str, f64)>, Box<dyn std::error::Error>> {
    table
        .lines()
        .filter(|line| line.starts_with("| `"))
        .map(|line| {
            let mut cells = line.trim_matches('|').split('|').map(str::trim);
            let (Some(name), Some(count)) = (cells.next(), cells.next_back()) else {
                return Err(format!("not a row: {line}").into());
            };
            Ok((name, count.parse()?))
        })
        .collect()
}

/// Fails unless both tables have the same cases, each within [`TOLERANCE`] of the baseline.
#[cfg(not(target_os = "none"))]
fn compare(report: &str, baseline: &str) -> Result<String, Box<dyn std::error::Error>> {
    let (report, baseline) = (counts(report)?, counts(baseline)?);
    let names = |rows: &[(&str, f64)]| rows.iter().map(|(name, _)| (*name).to_owned()).collect::<Vec<_>>();
    if report.is_empty() || names(&report) != names(&baseline) {
        return Err("the report and the baseline have different cases: update baseline.md".into());
    }
    let moved: Vec<String> = report
        .iter()
        .zip(&baseline)
        .filter(|((_, count), (_, expected))| (count - expected).abs() > TOLERANCE * expected)
        .map(|((name, count), (_, expected))| format!("{name}: {count}, was {expected}"))
        .collect();
    if moved.is_empty() {
        Ok(format!(
            "{} counts within {:.0}% of the baseline",
            report.len(),
            100.0 * TOLERANCE
        ))
    } else {
        Err(format!(
            "moved by more than {:.0}%, update baseline.md if intended: {}",
            100.0 * TOLERANCE,
            moved.join("; ")
        )
        .into())
    }
}

#[cfg(test)]
mod tests {
    use super::{Rehearsal, compare, run};

    const BASELINE: &str = "| Benchmark | Instructions |\n|---|---:|\n| `a` | 100 |\n| `b` | 2000 |\n";

    #[test]
    fn every_case_runs() {
        run(&mut Rehearsal).unwrap();
    }

    #[test]
    fn small_changes_pass_and_large_ones_fail_in_both_directions() {
        assert!(compare(BASELINE, BASELINE).is_ok());
        assert!(compare(&BASELINE.replace("100", "109"), BASELINE).is_ok());
        assert!(compare(&BASELINE.replace("100", "111"), BASELINE).is_err());
        assert!(compare(&BASELINE.replace("2000", "1700"), BASELINE).is_err());
    }

    #[test]
    fn missing_renamed_or_unreadable_rows_fail() {
        assert!(compare("", BASELINE).is_err());
        assert!(compare("", "").is_err());
        assert!(compare(&BASELINE.replace("`b`", "`c`"), BASELINE).is_err());
        assert!(compare(&BASELINE.replace("2000", "not yet measured"), BASELINE).is_err());
    }
}
