<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="https://raw.githubusercontent.com/jbrodovsky/regulate/main/docs/assets/brand/banner-dark.svg">
    <img alt="regulate: Feedback control in Rust. Written the way the math is written." src="https://raw.githubusercontent.com/jbrodovsky/regulate/main/docs/assets/brand/banner-light.svg" width="100%">
  </picture>
</p>

<p align="center">
  <a href="https://crates.io/crates/regulate"><img alt="crates.io" src="https://img.shields.io/crates/v/regulate?style=flat-square&logo=rust&color=9B1C2C"></a>
  <a href="https://docs.rs/regulate"><img alt="docs.rs" src="https://img.shields.io/docsrs/regulate?style=flat-square&logo=docsdotrs&label=docs.rs"></a>
  <a href="https://github.com/jbrodovsky/regulate/actions/workflows/ci.yml"><img alt="CI" src="https://img.shields.io/github/actions/workflow/status/jbrodovsky/regulate/ci.yml?branch=main&style=flat-square&logo=github&label=CI"></a>
  <a href="https://jbrodovsky.github.io/regulate/"><img alt="user guide" src="https://img.shields.io/badge/guide-GitHub%20Pages-9B1C2C?style=flat-square&logo=materialformkdocs&logoColor=white"></a>
  <a href="https://docs.rs/regulate"><img alt="no_std, allocation-free" src="https://img.shields.io/badge/no__std-allocation--free-9B1C2C?style=flat-square"></a>
  <a href="https://github.com/jbrodovsky/regulate/blob/main/rust-toolchain.toml"><img alt="MSRV" src="https://img.shields.io/crates/msrv/regulate?style=flat-square&label=MSRV"></a>
  <a href="https://github.com/jbrodovsky/regulate#license"><img alt="license" src="https://img.shields.io/crates/l/regulate?style=flat-square"></a>
</p>

# regulate

Feedback control in Rust, written the way the math is written.

> **Status:** 0.8, tiers 1 to 3. Tier 1: the `Controller` trait, a PID controller (anti-windup,
> derivative filter, output and rate limits, bumpless transfer), cascaded loops with saturation
> feedback, feedforward, gain scheduling, filters, and lead-lag and notch compensators. Tier 2: discrete
> state-space models, the discrete Riccati equation, LQR and LQI state feedback, reference
> feedforward, and pole placement. Tier 3: geometric attitude, pose and translational control on SO(3) and SE(3), with
> pointing references for thrust vectoring, sliding mode control, INDI and control allocation. Canonical plants and step-response metrics check a loop.
> Gains, limits and configs serialize with the `serde` feature. The crate builds for desktop and
> bare-metal targets. The `Controller` trait is frozen for 1.0; the rest of the API may change
> between minor versions before 1.0. See the [roadmap](#roadmap) for what comes next.

## Thesis

**regulate** is a library for feedback control in Rust, written the way the math is written. Controllers only ever see the plant through its model and its measurements, and never know what vehicle or process they are driving. Building blocks (PID, feedforward, gain schedules, compensators, state feedback) compose by plain function calls, so a cascaded attitude loop and a furnace temperature loop are written the same way. One `no_std`, panic-free API runs from a desktop simulation to a flight controller.

It is the control half of an open GNC stack, and the companion to [`estimate`](https://github.com/jbrodovsky/estimate): `estimate` answers "where am I?", `regulate` answers "what do I command?". The two share conventions (nalgebra, `no_std`, manifolds, error contracts) so an LQG loop or a geometric attitude controller is an `estimate` filter feeding a `regulate` controller, with nothing in between.

**Positioning:** the breadth of a controls textbook, with embedded deployability and safety guarantees. Existing Rust crates cover a single PID loop or desktop-only analysis; none offers a coherent, embedded-first family from PID through LQR to geometric control and allocation.

## Quick start

```toml
[dependencies]
regulate = "0.8"
# On a microcontroller: regulate = { version = "0.8", default-features = false }
```

```rust
use regulate::pid::{Gains, Pid};
use regulate::{ControlError, Controller, OutputLimits};

fn main() -> Result<(), ControlError> {
    // A PI speed loop: k_p = 0.1 V/(rad/s), k_i = 1.05 V/rad, output limited to ±12 V.
    let mut pid = Pid::new(Gains::parallel(0.1, 1.05, 0.0)?, OutputLimits::symmetric(12.0)?);
    let (setpoint, time_step) = (300.0_f64, 1e-3);
    let mut speed = 0.0;
    for _ in 0..1_000 {
        let voltage = pid.update(&setpoint, &speed, time_step)?; // bounded and finite, or an Err
        speed += time_step * (47.6 * voltage - speed) / 0.095; // the motor, as a first-order lag
    }
    println!("speed after 1 s: {speed:.2} rad/s");
    Ok(())
}
```

The [user guide](https://jbrodovsky.github.io/regulate/) has a
[page per controller](https://jbrodovsky.github.io/regulate/controllers/), each with the theory in
brief and a small example with plots
(`cargo run -p regulate-examples --example pid`). Its
[worked examples](https://jbrodovsky.github.io/regulate/examples/) are longer: a DC motor, on the
desktop and as `no_std` firmware, a cart-pole, a quadrotor, an aircraft's pitch axis and a furnace.

## Scope and non-goals

Scope is **feedback control of dynamical systems**: computing a bounded command $u_k$ from a setpoint and a measurement or state estimate, one step at a time, for any domain: aircraft, rovers, robot arms, motors, thermal and process loops.

Non-goals for v1, stated up front to prevent scope creep:

- State estimation. That is `estimate`'s job; `regulate` consumes its output
- Guidance and trajectory generation (path planning, minimum-snap, optimal guidance laws). These produce setpoints and belong in their own crate
- System identification and automatic tuning
- Nonlinear MPC and a built-in QP solver. Linear MPC arrives after v1, behind a solver trait
- Domain-specific vehicle models and mixers. These belong in downstream crates, or in examples
- Classical frequency-domain design tools (Bode, Nyquist, root locus). The core ships step-response metrics, but not frequency-domain design tools

## Design principles

1. **Math-first API.** Code reads like the equations, with descriptive names (`setpoint`, `measurement`, `time_step`, `integral_gain`, not `r`, `y`, `dt`, `ki`). Each controller's rustdoc states its control law next to the code that implements it.
2. **Embedded first.** The core is `no_std`, allocation-free and panic-free; `std` and `alloc` are opt-in features. CI builds it for `thumbv7em-none-eabihf` on every PR.
3. **Safety first.** A controller's output is always bounded and always finite. Output limits, rate limits and anti-windup are part of the controller, not an afterthought; a NaN in a measurement or gain returns `ControlError::NonFinite` instead of reaching an actuator; and a step that returns `Err` leaves the controller's state unchanged, so the caller can hold the last command or switch to a fallback.
4. **Composition over configuration.** Cascades, feedforward and gain scheduling are built from small blocks that call each other, not from a monolithic controller with dozens of flags.
5. **Static dispatch.** Generic, monomorphized code; no `dyn Controller`. Deterministic timing and inlinable inner loops.
6. **Correctness is verified, not claimed.** Every controller ships with tests against analytic results: closed-loop poles, step-response metrics, stability margins, and saturation and anti-windup behavior.

## Architecture

Three layers, each depending only on the one below: **systems** (plant models and signals), **controllers** (control laws), and **structures** (how controllers combine). Every controller implements one trait; [docs/design.md](docs/design.md) records why it has this shape.

```rust
pub trait Controller {
    type Scalar: Real;                   // f32 or f64
    type Setpoint;
    type Measurement;                    // a raw sensor value, or a state estimate from `estimate`
    type Output;                         // always bounded
    fn update(
        &mut self,
        setpoint: &Self::Setpoint,
        measurement: &Self::Measurement,
        time_step: Self::Scalar,
    ) -> Result<Self::Output, ControlError>;
    fn reset(&mut self);                 // clears the state, keeps gains and limits
}
```

- **Time is explicit.** Controllers are discrete-time and take the time step on every update, so jittery embedded schedulers and variable-rate simulations both work, and a non-positive step is a `ControlError`, not a division by zero.
- **Scalars first, matrices second.** Tier 1 (PID and friends) is generic over a float scalar and needs no linear algebra. Tier 2 brings in nalgebra, pinned to the same minor version as `estimate`, so a state estimate and a gain matrix can be multiplied without conversion.
- **No dependency on `estimate`.** Controllers take a state estimate as a plain vector, so LQG is an `estimate` filter's output passed to `StateFeedback` or `Lqi`, and neither crate depends on the other.

### Crate layout

```
regulate/           core: controllers, structures, plants, metrics, ControlError (no_std)
regulate-examples/  worked examples, their figures, two firmware builds and embedded benchmarks (unpublished)
xtask/              repository tooling (`cargo xtask doc-lint`)
docs/               user guide (MkDocs); docs/design.md records design decisions
```

## Dimensions and embedded strategy

Matrix-valued controllers use nalgebra's statically sized `SMatrix` with const generics: stack-allocated, `no_std` controllers whose gain shapes are checked at compile time. Heap-backed `Dyn` sizes behind the `alloc` feature are planned, with shapes checked at runtime and reported as `ControlError::DimensionMismatch`.

Feature flags:

| Flag        | Default | Enables                                                     |
| ----------- | ------- | ----------------------------------------------------------- |
| `std`       | on      | `std` support (implies `alloc`)                             |
| `alloc`     | on      | `Dyn` dimensions (planned, tier 2)                          |
| `libm`      | off     | float math for `no_std` targets                             |
| `serde`     | off     | serialize gains, limits and configs (validated on load)     |

**Enforcement:** clippy denies `unwrap`, `expect`, `panic`, unchecked indexing, lossy `as` casts and unchecked integer arithmetic in the core, and `unsafe` is forbidden workspace-wide.

## Roadmap

Controllers arrive in three tiers. Tier 1 is what most embedded loops need; tier 2 adds model-based design; tier 3 is advanced control for aerospace and robotics. MPC comes after v1.

### Tier 1: the everyday loop

| Building block   | Details                                                                                   |
| ---------------- | ----------------------------------------------------------------------------------------- |
| PID              | Parallel and ideal forms, anti-windup (clamping, back-calculation), filtered derivative on measurement, output and rate limits, bumpless transfer |
| Cascaded loops   | Outer output drives inner setpoint, with inner saturation propagated outward to stop windup |
| Heading loop     | Turns the short way round, across ±180° too, at a limited turn rate |
| Feedforward      | Model-based $u_{\text{ff}}(r, \dot{r})$ added to any feedback law                         |
| Gain scheduling  | Interpolated controller parameters over a scheduling variable (airspeed, altitude, load)  |

### Tier 2: model-based design

| Building block        | Details                                                                              |
| --------------------- | ------------------------------------------------------------------------------------ |
| Discrete LQR / LQI    | Gains from the discrete algebraic Riccati equation; LQI adds integral action on the tracking error |
| LQG                   | LQR or LQI fed any estimator's state estimate (composition, no extra type)           |
| Reference feedforward | The state and input that hold an output setpoint, added before saturation            |
| Pole placement        | Direct assignment of closed-loop eigenvalues                                         |
| Filters               | Low-pass, filtered derivative and setpoint rate limiter                              |
| Lead-lag and notch    | Classical compensators discretized with Tustin (and prewarping)                      |

### Tier 3: advanced control

| Building block               | Details                                                                       |
| ---------------------------- | ----------------------------------------------------------------------------- |
| Geometric control            | Attitude, pose and translational tracking on SO(3) and SE(3), and pointing references that compose thrust-vectored control, sharing `estimate`'s Lie group conventions |
| Sliding mode control (SMC)   | Finite-time convergence to a sliding surface, with a boundary layer against chattering |
| INDI                         | Incremental nonlinear dynamic inversion from measured acceleration           |
| Control allocation           | Virtual command to actuators: pseudo-inverse, redistribution, weighted least squares, with limits |
| MPC *(after v1)*             | Linear MPC over a finite horizon, with the QP behind a solver trait so embedded and desktop solvers are interchangeable |

## Verification strategy

Every controller merges only with evidence that it does what its equation says.

- **Analytic ground truth:** closed-loop poles match the design; LQR gains match a reference DARE solution; Tustin-discretized compensators match their continuous frequency response below Nyquist.
- **Closed-loop metrics:** step responses (`regulate::plants`, `regulate::metrics`) checked for rise time, overshoot, settling time and steady-state error against the analytic values for canonical plants (first-order lag, mass-spring-damper, DC motor, double integrator).
- **Safety properties:** property-based tests (`proptest`) that outputs stay within limits and finite for any finite input, that the integrator does not wind up under saturation, and that a failed step leaves the controller unchanged.
- **Embedded:** the `no_std` bare-metal build, the panic lints from the previous section, and the PID firmware example, run on an emulated Cortex-M4F under QEMU and checked against the same loop on the host. The instructions per update of every controller are counted there too, and a change of more than 10% fails CI.

## Layout

```
regulate/           core crate (no_std): controllers, structures, plants, metrics, ControlError
regulate-examples/  worked examples, their figures, two firmware builds and embedded benchmarks (unpublished)
xtask/              repository tooling (`cargo xtask doc-lint`)
docs/               user guide (MkDocs); docs/design.md records design decisions
mkdocs.yml          docs site config
```

Preview the docs with `just serve` (`uvx --with-requirements docs/requirements.txt mkdocs serve`).

## Running the full CI locally

To use or change `regulate`, you need [Rust](https://rustup.rs) and the linker that its installer
asks for (on Ubuntu, `sudo apt install build-essential`): `cargo build` and `cargo test` need
nothing else. The tools below are optional. With all of them, `just ci` runs the checks of every job
of [`ci.yml`](.github/workflows/ci.yml) on your computer, the embedded ones included, and each
recipe also runs alone. The commands are for Ubuntu, and the recipes need a Linux with bash and
coreutils, for `timeout` around the emulator.

| Tool | Recipes that need it | Install |
|---|---|---|
| [just](https://github.com/casey/just) | all of them | `cargo install --locked just` |
| [cargo-deny](https://github.com/EmbarkStudios/cargo-deny) | `just deny`, `just audit` | `cargo install --locked cargo-deny` |
| [cargo-tarpaulin](https://github.com/xd009642/tarpaulin) | `just coverage` | `cargo install --locked cargo-tarpaulin` |
| [uv](https://docs.astral.sh/uv/) | `just user-guide`, `just serve` | from its site |
| A nightly Rust and [cargo-public-api](https://github.com/cargo-public-api/cargo-public-api) | `just api-audit` | `rustup toolchain install nightly --profile minimal`, `cargo install --locked cargo-public-api` |
| [cargo-semver-checks](https://github.com/obi1kenobi/cargo-semver-checks) | `just semver` | `cargo install --locked cargo-semver-checks` |
| GNU `size` | `just bare-metal`, for the size of the firmware | `sudo apt install binutils` |
| [QEMU](https://www.qemu.org) | `just qemu`: the PID firmware and the benchmarks on an emulated Cortex-M4F | `sudo apt install --no-install-recommends qemu-system-arm` |

The ARM builds need no cross compiler: [`rust-toolchain.toml`](rust-toolchain.toml) adds the
`thumbv7em-none-eabihf` target with the first `cargo` command, and Rust's own linker links the
firmware, so there is no `arm-none-eabi-gcc` to install. The nightly toolchain only lists the public
API; everything is built and linted with the pinned one.

One thing stays with GitHub Actions: on a pull request, the `api-audit` job also writes the
difference of the public API from the base branch into its summary. That is a report and not a
check, and no recipe makes it.

## Contributing

Contributions are welcome. See [CONTRIBUTING.md](CONTRIBUTING.md) for setup, the code rules and
the pull request checklist. Everyone taking part follows the [Code of Conduct](CODE_OF_CONDUCT.md).

## Citing

If you use regulate in research, please cite it. [CITATION.cff](CITATION.cff) has the metadata,
and GitHub's "Cite this repository" button exports it as BibTeX or APA.

## License

Dual-licensed under [MIT](LICENSE-MIT) or [Apache-2.0](LICENSE-APACHE), at your option.

Unless you explicitly state otherwise, any contribution intentionally submitted for inclusion in
the work by you, as defined in the Apache-2.0 license, shall be dual licensed as above, without
any additional terms or conditions.
