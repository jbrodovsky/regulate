# regulate

Feedback control in Rust, written the way the math is written.

> **Status:** placeholder, not yet published. The workspace, CI, lint policy and design
> philosophy are in place; the crate builds for desktop and bare-metal targets, but no controller
> is implemented yet. See the [roadmap](#roadmap).

## Thesis

**regulate** is a library for feedback control in Rust, written the way the math is written. Controllers only ever see the plant through its model and its measurements, and never know what vehicle or process they are driving. Building blocks (PID, feedforward, gain schedules, compensators, state feedback) compose by plain function calls, so a cascaded attitude loop and a furnace temperature loop are written the same way. One `no_std`, panic-free API runs from a desktop simulation to a flight controller.

It is the control half of an open GNC stack, and the companion to [`estimate`](https://github.com/jbrodovsky/estimate): `estimate` answers "where am I?", `regulate` answers "what do I command?". The two share conventions (nalgebra, `no_std`, manifolds, error contracts) so an LQG loop or a geometric attitude controller is an `estimate` filter feeding a `regulate` controller, with nothing in between.

**Positioning:** the breadth of a controls textbook, with embedded deployability and safety guarantees. Existing Rust crates cover a single PID loop or desktop-only analysis; none offers a coherent, embedded-first family from PID through LQR to geometric control and allocation.

## Scope and non-goals

Scope is **feedback control of dynamical systems**: computing a bounded command $u_k$ from a setpoint and a measurement or state estimate, one step at a time, for any domain: aircraft, rovers, robot arms, motors, thermal and process loops.

Non-goals for v1, stated up front to prevent scope creep:

- State estimation. That is `estimate`'s job; `regulate` consumes its output
- Guidance and trajectory generation (path planning, minimum-snap, optimal guidance laws). These produce setpoints and belong in their own crate
- System identification and automatic tuning
- Nonlinear MPC and a built-in QP solver. Linear MPC arrives after v1, behind a solver trait
- Domain-specific vehicle models and mixers. These belong in downstream crates, or in `regulate-sim` as examples
- Classical frequency-domain design tools (Bode, Nyquist, root locus). The desktop simulator may grow analysis helpers, but the core does not

## Design principles

1. **Math-first API.** Code reads like the equations, with descriptive names (`setpoint`, `measurement`, `time_step`, `integral_gain`, not `r`, `y`, `dt`, `ki`). Each controller's rustdoc states its control law next to the code that implements it.
2. **Embedded first.** The core is `no_std`, allocation-free and panic-free; `std` and `alloc` are opt-in features. CI builds it for `thumbv7em-none-eabihf` on every PR.
3. **Safety first.** A controller's output is always bounded and always finite. Output limits, rate limits and anti-windup are part of the controller, not an afterthought; a NaN in a measurement or gain returns `ControlError::NonFinite` instead of reaching an actuator; and a step that returns `Err` leaves the controller's state unchanged, so the caller can hold the last command or switch to a fallback.
4. **Composition over configuration.** Cascades, feedforward and gain scheduling are built from small blocks that call each other, not from a monolithic controller with dozens of flags.
5. **Static dispatch.** Generic, monomorphized code; no `dyn Controller`. Deterministic timing and inlinable inner loops.
6. **Correctness is verified, not claimed.** Every controller ships with tests against analytic results: closed-loop poles, step-response metrics, stability margins, and saturation and anti-windup behavior.

## Architecture

Three layers, each depending only on the one below: **systems** (plant models and signals), **controllers** (control laws), and **structures** (how controllers combine). The trait sketch below is a starting point, not a commitment; [docs/design.md](docs/design.md) records what is decided.

```rust
pub trait Controller {
    type Setpoint;
    type Measurement;                    // a raw sensor value, or a state estimate from `estimate`
    type Output;                         // always bounded
    fn update(
        &mut self,
        setpoint: &Self::Setpoint,
        measurement: &Self::Measurement,
        time_step: Self::Scalar,
    ) -> Result<Self::Output, ControlError>;
    fn reset(&mut self);                 // bumpless transfer and mode switches
}
```

- **Time is explicit.** Controllers are discrete-time and take the time step on every update, so jittery embedded schedulers and variable-rate simulations both work, and a non-positive step is a `ControlError`, not a division by zero.
- **Scalars first, matrices second.** Tier 1 (PID and friends) is generic over a float scalar and needs no linear algebra. Tier 2 brings in nalgebra, pinned to the same minor version as `estimate`, so a state estimate and a gain matrix can be multiplied without conversion.
- **`estimate` integration is a feature.** LQG and estimate-fed controllers live behind an `estimate` feature, so a PID-only firmware build never pulls in the filter crate.

### Crate layout

```
regulate/       core: controllers, structures, ControlError (no_std)
regulate-sim/   desktop closed-loop simulator: plants, scenarios, metrics, figures (unpublished)
xtask/          repository tooling (`cargo xtask doc-lint`)
docs/           user guide (MkDocs); docs/design.md records design decisions
```

## Dimensions and embedded strategy

The same strategy as `estimate`: every matrix-valued controller is written against nalgebra's `D: Dim`. `Const<N>` gives stack-allocated, `no_std` controllers whose gain shapes are checked at compile time; `Dyn` gives heap-backed research controllers behind the `alloc` feature, with shapes checked at runtime and reported as `ControlError::DimensionMismatch`.

Feature flags:

| Flag        | Default | Enables                                                     |
| ----------- | ------- | ----------------------------------------------------------- |
| `std`       | on      | `std` support (implies `alloc`)                             |
| `alloc`     | on      | `Dyn` dimensions                                            |
| `libm`      | off     | float math for `no_std` targets                             |
| `estimate`  | off     | LQG and estimate-fed controllers (planned, tier 2)          |
| `serde`     | off     | serialization of gains and controller state (planned)       |

**Enforcement:** clippy denies `unwrap`, `expect`, `panic`, unchecked indexing, lossy `as` casts and unchecked integer arithmetic in the core, and `unsafe` is forbidden workspace-wide.

## Roadmap

Controllers arrive in three tiers. Tier 1 is what most embedded loops need; tier 2 adds model-based design; tier 3 is advanced control for aerospace and robotics. MPC comes after v1.

### Tier 1: the everyday loop

| Building block   | Details                                                                                   |
| ---------------- | ----------------------------------------------------------------------------------------- |
| PID              | Parallel and ideal forms, anti-windup (clamping, back-calculation), filtered derivative on measurement, output and rate limits, bumpless transfer |
| Cascaded loops   | Outer output drives inner setpoint, with inner saturation propagated outward to stop windup |
| Feedforward      | Model-based $u_{\text{ff}}(r, \dot{r})$ added to any feedback law                         |
| Gain scheduling  | Interpolated controller parameters over a scheduling variable (airspeed, altitude, load)  |

### Tier 2: model-based design

| Building block        | Details                                                                              |
| --------------------- | ------------------------------------------------------------------------------------ |
| Discrete LQR / LQI    | Gains from the discrete algebraic Riccati equation; LQI adds integral action on the tracking error |
| LQG                   | LQR closed on an `estimate` Kalman filter's state estimate                           |
| Pole placement        | Direct assignment of closed-loop eigenvalues                                         |
| Lead-lag and notch    | Classical compensators discretized with Tustin (and prewarping)                      |

### Tier 3: advanced control

| Building block               | Details                                                                       |
| ---------------------------- | ----------------------------------------------------------------------------- |
| Geometric control            | Attitude and pose tracking on SO(3) and SE(3), sharing `estimate`'s Lie group conventions |
| Sliding mode control (SMC)   | Finite-time convergence to a sliding surface, with a boundary layer against chattering |
| INDI                         | Incremental nonlinear dynamic inversion from measured acceleration           |
| Control allocation           | Virtual command to actuators: pseudo-inverse, redistribution, weighted least squares, with limits |
| MPC *(after v1)*             | Linear MPC over a finite horizon, with the QP behind a solver trait so embedded and desktop solvers are interchangeable |

## Verification strategy

Every controller merges only with evidence that it does what its equation says.

- **Analytic ground truth:** closed-loop poles match the design; LQR gains match a reference DARE solution; Tustin-discretized compensators match their continuous frequency response below Nyquist.
- **Closed-loop metrics:** step responses in `regulate-sim` checked for rise time, overshoot, settling time and steady-state error against the analytic values for canonical plants (first-order lag, mass-spring-damper, DC motor, double integrator).
- **Safety properties:** property-based tests (`proptest`) that outputs stay within limits and finite for any finite input, that the integrator does not wind up under saturation, and that a failed step leaves the controller unchanged.
- **Embedded:** the `no_std` bare-metal build and the panic lints from the previous section.

## Layout

```
regulate/       core crate (no_std): controllers, structures, ControlError
regulate-sim/   desktop closed-loop simulator (unpublished)
xtask/          repository tooling (`cargo xtask doc-lint`)
docs/           user guide (MkDocs); docs/design.md records design decisions
mkdocs.yml      docs site config
```

Preview the docs with `uvx --with-requirements docs/requirements.txt mkdocs serve`.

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
