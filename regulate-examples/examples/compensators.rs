//! Classical compensators: a lead that damps a double integrator, and a notch for a resonance.
//!
//! 1. Proportional feedback on a double integrator oscillates forever, since the loop has no phase
//!    margin. A [`LeadLag`] adds 60° at crossover and the oscillation dies out.
//! 2. A speed loop on a machine with a lightly damped structural mode excites the mode until it
//!    grows without bound. A [`Notch`] ahead of the same loop removes that frequency.
//!
//! Run it with `cargo run -p regulate-examples --example compensators`.

use std::error::Error;

use regulate::compensator::{LeadLag, Notch};
use regulate::pid::{Gains, Pid};
use regulate::plants::{DoubleIntegrator, Plant};
use regulate::{Controller, OutputLimits};
use regulate_examples::figure::{Color, Corner, Figure};
use regulate_examples::harness::{Options, check, simulate};

/// The control period $\Delta t$, in seconds.
const TIME_STEP: f64 = 2e-3;
/// Control periods simulated: 10 s.
const STEPS: u32 = 5_000;
/// The lead design's crossover frequency $\omega_c$, in rad/s.
const CROSSOVER: f64 = 2.0;
/// The phase the lead adds at crossover, in degrees.
const PHASE_MARGIN: f64 = 60.0;
/// The structural mode's frequency, in rad/s.
const RESONANCE: f64 = 20.0;

/// A first-order machine with an actuator lag and a flexible mode seen by its sensor.
///
/// With the state $x = [v, a, q, \dot{q}]$ (speed, actuator, mode and its rate):
///
/// ```math
/// \dot{v} = a - v, \qquad 0.05 \dot{a} = u - a, \qquad
/// \ddot{q} + 2 \zeta \omega_r \dot{q} + \omega_r^2 q = \omega_r^2 g a, \qquad y = v + q
/// ```
#[derive(Debug, Clone, Copy)]
struct FlexibleMachine;

impl Plant<f64> for FlexibleMachine {
    type State = [f64; 4];
    type Input = f64;
    type Output = f64;

    fn derivative(&self, state: &[f64; 4], command: &f64) -> [f64; 4] {
        let (damping, participation) = (0.01, 0.05);
        let [speed, force, mode, mode_rate] = *state;
        [
            force - speed,
            (command - force) / 0.05,
            mode_rate,
            RESONANCE * RESONANCE * (participation * force - mode) - 2.0 * damping * RESONANCE * mode_rate,
        ]
    }

    fn output(&self, state: &[f64; 4]) -> f64 {
        let [speed, _, mode, _] = *state;
        speed + mode
    }
}

fn main() -> Result<(), Box<dyn Error>> {
    let options = Options::from_env()?;
    let duration = f64::from(STEPS) * TIME_STEP;

    // --8<-- [start:lead]
    // The pole-zero ratio that peaks at φ, centred on the crossover: sin φ = (α - 1) / (α + 1).
    let sine = PHASE_MARGIN.to_radians().sin();
    let spread = ((1.0 + sine) / (1.0 - sine)).sqrt(); // √α
    // On 1 / s², unit loop gain at ω_c takes |C| = ω_c², and the lead contributes √α of it.
    let gain = CROSSOVER * CROSSOVER / spread;
    let mut lead = LeadLag::new(gain, CROSSOVER / spread, CROSSOVER * spread)?;
    let force = OutputLimits::symmetric(20.0)?; // a compensator has no limits of its own
    let with_lead = simulate(&DoubleIntegrator, [0.0; 2], TIME_STEP, STEPS, |_, [position, _]| {
        Ok(force.clamp(lead.update(1.0 - position, TIME_STEP)?))
    })?;
    // --8<-- [end:lead]
    let proportional = simulate(&DoubleIntegrator, [0.0; 2], TIME_STEP, STEPS, |_, [position, _]| {
        Ok(CROSSOVER * CROSSOVER * (1.0 - position))
    })?;

    // --8<-- [start:notch]
    let machine = FlexibleMachine;
    let speed_loop = Pid::new(Gains::parallel(4.0, 4.0, 0.0)?, OutputLimits::symmetric(10.0)?);

    let mut notch = Notch::new(RESONANCE, 0.5, 0.05)?;
    let mut controller = speed_loop;
    let with_notch = simulate(&machine, [0.0; 4], TIME_STEP, STEPS, |_, state| {
        let filtered = notch.update(machine.output(&state), TIME_STEP)?;
        controller.update(&1.0, &filtered, TIME_STEP)
    })?;
    // --8<-- [end:notch]
    let mut controller = speed_loop;
    let without_notch = simulate(&machine, [0.0; 4], TIME_STEP, STEPS, |_, state| {
        controller.update(&1.0, &machine.output(&state), TIME_STEP)
    })?;

    let late = |response: &regulate_examples::harness::Response| response.worst_error(0.8 * duration, |_| 1.0);
    println!("worst error over the last 2 s");
    println!("double integrator, P only:    {:.4}", late(&proportional));
    println!("double integrator, lead:      {:.4}", late(&with_lead));
    println!("flexible machine, PI only:    {:.4}", late(&without_notch));
    println!("flexible machine, PI + notch: {:.4}", late(&with_notch));

    options.save(
        "compensators_lead",
        &Figure::new("time (s)", "position (m)")
            .line("setpoint", Color::Black, [(0.0, 1.0), (duration, 1.0)])
            .line("proportional", Color::Orange, proportional.output_points())
            .line("lead", Color::Blue, with_lead.output_points())
            .y_range(-0.1..2.9)
            .legend(Corner::UpperRight),
    )?;
    options.save(
        "compensators_notch",
        &Figure::new("time (s)", "measured speed")
            .line("setpoint", Color::Black, [(0.0, 1.0), (duration, 1.0)])
            .line("PI", Color::Orange, without_notch.output_points())
            .line("PI + notch", Color::Blue, with_notch.output_points())
            .legend(Corner::LowerLeft)
            .panel("command")
            .line("", Color::Orange, without_notch.command_points())
            .line("", Color::Blue, with_notch.command_points())
            .limit("limit", 10.0)
            .limit("", -10.0)
            .legend(Corner::LowerLeft),
    )?;

    check(
        late(&proportional) > 0.9,
        "without damping, the oscillation should persist",
    )?;
    check(late(&with_lead) < 0.01, "with the lead, it should die out")?;
    check(
        late(&without_notch) > 0.5,
        "without the notch, the mode should be unstable",
    )?;
    check(late(&with_notch) < 0.05, "with the notch, the loop should settle")
}
