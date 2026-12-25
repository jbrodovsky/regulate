# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this
project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html). Before 1.0, a
minor version bump (0.x) may contain breaking changes.

## [Unreleased]

## [0.8.0] - 2026-12-25

### Changed

- **Breaking:** `pid::AntiWindup` and `metrics::StepMetrics` are `#[non_exhaustive]`, so that a new
  scheme or metric won't be a breaking change. A `match` on `AntiWindup` needs a wildcard arm, and
  `StepMetrics` can no longer be built with a struct literal: take it from `step_metrics`, and end a
  pattern on it with `..`.
- **Breaking:** the `mpc` module, which was empty, is removed until there is an implementation. Delete
  any import of it.
- `SecondOrderLowPass` and `Notch` have a new internal form (see #111 below), so their outputs differ
  from 0.7 by rounding at a fixed time step, and are more accurate under a varying one.

### Added

- `loops::HeadingLoop`, from a heading to a turn rate: the short way round, at a limited rate. The
  `heading_and_speed` example steers a boat with it (#109).
- `limits()` on `StateFeedback`, `Lqi`, `SlidingMode` and `Indi`.
- `reset_to` on `LeadLag` and `Notch`.

### Fixed

- `Pid` with back-calculation holds its integrator when the integral gain is zero, instead of settling
  at the wrong value after it has saturated (#110).
- `SecondOrderLowPass` and `Notch` keep their DC gain in `f32` at high sample rates (#111).
- `redistributed_pseudo_inverse` returns `InvalidParameter` for a rank-deficient effectiveness instead of
  zero commands (#112).
- Use relative convergence tolerances in `solve_dare`, `lqr_gain`, and `Lqi` to improve accuracy with
  small or uneven weights, and reject asymmetric matrices relative to their scale (#113).
- `Pid`'s clamping anti-windup integrates up to the limit instead of stalling below it or freezing
  under a rate limit, and `saturation()` reports what the law asked for (#92).
- `StateFeedback` and `SlidingMode` return `NonFinite` instead of clamping a NaN (#93).
- `Lqi` holds saturated channels while the others keep integrating (#94).
- `solve_dare`, and what builds on it, returns `NotConverged` instead of a gain that does not
  stabilize, and overflow no longer defeats the symmetry check (#95).
- `ackermann_gain`, `pseudo_inverse` and `Indi::new` reject matrices singular to working precision,
  and `ackermann_gain` rejects unpaired complex poles (#96).
- Attitudes that are not unit quaternions are rejected, on loading and by the controllers (#97).
- Compensators, `Schedule`, `PointingFrame` and `DcMotor::dc_gain` no longer overflow or underflow
  on valid inputs (#98).
- The `no_std` tests pass (#99).

## [0.7.0] - 2026-12-21

### Changed

- **Breaking:** `plants::Plant` supports any number of inputs and outputs (#76). It is now
  `Plant<T>` with associated `State`, `Input` and `Output` types, and `derivative` and `rk4_step`
  take the input by reference. To update an implementation with one input and one output:

  ```rust
  impl Plant<f64> for Motor {      // was Plant<f64, 1>
      type State = [f64; 1];
      type Input = f64;
      type Output = f64;
      fn derivative(&self, state: &[f64; 1], voltage: &f64) -> [f64; 1] { /* ... */ }
      fn output(&self, state: &[f64; 1]) -> f64 { /* ... */ }
  }
  ```

  Calls become `rk4_step(&plant, &state, &input, time_step)`.

### Added

- Reference feedforward for state feedback (#74). `linear::StateFeedback` alone settles short of a
  setpoint that takes a constant input to hold. `DiscreteStateSpace::reference_gains` solves for the
  state and input that hold an output setpoint, as `linear::ReferenceGains`, and
  `StateFeedback::update_with_feedforward` adds that input before saturation.
- Filters for the signals around a loop (#77): `compensator::LowPass`, `SecondOrderLowPass` and
  `FilteredDerivative`, and `limits::RateLimiter` to ramp a setpoint. Each has a `reset_to` that
  starts it settled at the first measurement.
- Instructions per update of every controller on a Cortex-M4F, counted under QEMU and checked in CI
  (#32). The table is on the user guide's Benchmarks page.
- `plants::StateVector`, the operation `rk4_step` needs from a state: arrays, `SVector`, or a struct
  of your own.
- `linear::ContinuousStateSpace` implements `Plant`, so a linear design can be simulated between
  its controller's updates.

### Fixed

- `allocation::weighted_least_squares` converges on ordinary problems with saturated actuators
  (#81). Rounding moved an actuator held at a limit just off it, so the active-set loop kept
  finding the same limit and gave up with `NotConverged`: on 31% of random problems with four
  actuators and 64% with six. Held actuators now stay exactly on their limits. It is also accurate
  at high priority, where with four actuators it could return a wrong command: the working set is
  solved by a Cholesky factorization instead of an explicit inverse.
- `linear::Lqi` no longer latches at an output limit (#73). Its integrator held whenever any
  input saturated, whichever way the error pointed, so once the integrator alone kept the command
  past a limit it could never unwind: one unreachable setpoint sample left the command at the
  limit forever. The hold is now directional, as in `Pid`: with $\Delta v_k = -K_z e_k$ the
  change the step would make to the command, the integrator holds only when every channel the
  step would move is pushed further past a limit, $(v_{k,j} - u_{k,j}) \Delta v_{k,j} > 0$, and
  integrates otherwise. With several inputs it therefore keeps integrating while only some of
  them saturate, where it used to stop and leave a steady-state error. Loops that never saturate
  are unchanged.

### Documentation

- The user guide is reorganized around tasks instead of tiers: Getting started, Concepts, a page per
  controller, and worked examples. Every controller has a runnable example with plots. The old
  `/guide/tier1/`, `/guide/tier2/` and `/guide/tier3/` pages are gone; their text moved to the
  controller pages.
- New worked examples: a cart-pole, an aircraft's pitch axis and a furnace, next to the DC motor and
  the quadrotor.
- Examples moved from `regulate/examples` to the unpublished `regulate-examples` crate, so they run
  with `cargo run -p regulate-examples --example <name>`. `regulate-firmware` moved with them.
- `regulate-motor-drive`: the speed loop as firmware for a Nucleo-F446RE with an encoder and an
  H-bridge. It is built and tested in CI, but has not been run on hardware.
- Brand pass: a logo, a README banner (light and dark) with badges, and a user guide restyled in
  the crate's accent colour, in a look shared with its companion crates.
- Each controller in the user guide opens with a short theory section (the problem, the
  continuous-time law or optimization behind it, and its guarantees) before the details of the
  implementation.
- The user guide's pages are wider, so 120-column lines of code fit without scrolling.

## [0.6.0] - 2026-12-14

Thrust-vectored pose control from generic blocks: a translational force law and pointing
references in `geometric`, composed into a quadrotor that tracks a circle, with no
vehicle-specific controller in the library.

### Added

- `geometric::TranslationController`: the world-frame force
  $F = \operatorname{sat}(m(\ddot{x}_d - g) - k_x e_x - k_v e_v)$ that drives a mass along a
  position reference, with `TranslationReference` and `TranslationState`. `PoseController`
  computes its force with the same law; its API and behavior are unchanged.
- `geometric::PointingFrame`: attitude references that point a chosen body axis along a
  world-frame vector and turn a second toward a heading, with the reference's body rate and
  acceleration differentiated exactly from the vectors' derivatives (`VectorDerivatives`).
  Degenerate inputs are errors. It serves thrust vectoring and antenna or camera pointing.
- The `quadrotor_circle` example: thrust-vectored tracking of a circle composed from
  `TranslationController`, `PointingFrame` and `AttitudeController`, checked in CI, with a
  section in docs/examples.md and "Composing thrust-vectored control" in the tier 3 guide.
- Design decision 20 (pointing references and translational control), and the constraint that
  `regulate/src` holds generic controller families and building blocks only.

## [0.5.0] - 2026-12-14

Toward a stable API: the `Controller` trait is frozen for 1.0, LQI takes separate state and
integrator weights, and gains, limits and configs serialize with the new `serde` feature.

### Added

- User guide chapters for tier 2 (model-based design) and tier 3 (geometric control, sliding
  mode, INDI and allocation), and an API review against the Rust API Guidelines
  (docs/api-review.md).
- Criterion benchmarks (`cargo bench -p regulate`) and docs/benchmarks.md with desktop timings
  and the embedded cycle-count method.
- `serde` feature: `Serialize`/`Deserialize` for gains, limits, configs and plain data types
  (including the geometric gains, references, states and `Wrench`). Validated types deserialize
  through their constructors, so an invalid file is an error. Works on `no_std`.

### Changed

- **Breaking:** `linear::Lqi::new` takes the state weight $Q_x$ ($N \times N$) and the integrator
  weight $Q_z$ ($P \times P$) as separate arguments, `Lqi::new(plant, Q_x, Q_z, R, limits)`,
  instead of one $(N + P) \times (N + P)$ weight with an extra const parameter `NA`. Replace
  `Lqi::new(&plant, &weight, &input_cost, limits)` by passing the diagonal blocks of `weight`; a
  cross term between state and integrator is no longer expressible.
- The `Controller` trait is frozen for 1.0 (design.md decision 18): its associated types and
  required methods will not change.

## [0.4.0] - 2026-12-13

Tier 3 advanced control: geometric attitude control on SO(3) and pose control on SE(3), sliding
mode control, incremental nonlinear dynamic inversion, and control allocation.

### Added

- `geometric`: `AttitudeController`, geometric attitude tracking on SO(3) with the
  singularity-free error $e_R = \tfrac{1}{2}(R_d^\top R - R^\top R_d)^\vee$ and gyroscopic and
  reference feedforward, and `PoseController`, pose tracking on SE(3) for a fully actuated rigid
  body (a body-frame `Wrench`), with `attitude_error` and the reference and state types. Attitudes
  are nalgebra `UnitQuaternion`s with body-frame rates, matching `estimate`'s conventions. Needs
  `std` or `libm`.
- A property-based safety suite for the geometric controllers.
- `allocation`: `pseudo_inverse`, `redistributed_pseudo_inverse` and box-constrained
  `weighted_least_squares` (active set, `WlsConfig`); needs `std` or `libm`.
- `nonlinear::Indi`: incremental nonlinear dynamic inversion $u = u_0 + G^{-1}(\nu - \dot x_0)$
  for square effectiveness, with `nonlinear::IndiMeasurement` (needs `std` or `libm`).
- `nonlinear::SlidingMode`: sliding mode control with a boundary layer on $s = \dot e + \lambda e$,
  with optional equivalent control (`update_with_equivalent`), and the `nonlinear::PhaseState` data type.

### Changed

- The `geometric` and `allocation` modules, placeholders until now, need the `std` or `libm`
  feature, because nalgebra implements `RealField` for floats only with one of them.

## [0.3.0] - 2026-12-12

Tier 2 model-based design: discrete state-space models with exact zero-order-hold
discretization, the discrete algebraic Riccati equation, LQR and LQI state feedback with
saturation, and pole placement, on statically sized nalgebra matrices.

### Added

- `linear::ackermann_gain`: single-input pole placement by Ackermann's formula.
- Discrete LQR and LQI: `linear::lqr_gain`, `linear::StateFeedback` (saturated $u = -K(x - x_r)$)
  and `linear::Lqi` (output-error integrator held while any input saturates).
- `linear::solve_dare`: the discrete algebraic Riccati equation by the structured doubling
  algorithm, and `ControlError::NotConverged` for solvers that fail to converge.
- nalgebra 0.35 (static sizes), re-exported as `regulate::nalgebra`, and `linear`:
  `ContinuousStateSpace`, `DiscreteStateSpace`, and exact zero-order-hold discretization.

### Changed

- nalgebra is now a dependency of every build, since matrices appear in the tier 2 API.
- The `linear` module, a placeholder until now, needs the `std` or `libm` feature, because
  nalgebra implements `RealField` for floats only with one of them.

## [0.2.0] - 2026-12-12

Tier 1 complete: cascaded loops with saturation feedback, feedforward, gain scheduling, and
lead-lag and notch compensators, with a user-guide chapter that walks through each block.

### Added

- Cascaded loops: `loops::Cascade` connects an outer controller's command to an inner
  controller's setpoint and implements `Controller`, so cascades nest. The inner loop reports
  its saturation (`limits::Saturation` through the `limits::Saturating` trait) and the outer
  loop holds its integrator in that direction (`loops::Inhibit`), so it does not wind up while
  the inner loop is saturated. `Pid` implements both traits.
- The `dc_motor_position` example: a position PI cascaded over the speed PI, with a brake that
  releases late. With the cascade's saturation feedback the late release moves like an
  unobstructed step; with the loops called by hand it overshoots by 92%.
- Feedforward: `loops::Feedforward` ($u_{ff} = k_r r + k_v \dot r$) and
  `Pid::update_with_feedforward`, which adds it before saturation so limits and anti-windup see
  the total. `Pid::track_with_feedforward` keeps the manual-to-automatic switch bumpless with
  feedforward active.
- `loops::Schedule`: a fixed-size gain schedule, linearly interpolated and held at its ends,
  over any `loops::Interpolate` value (scalars and `pid::Gains`). `Pid::set_gains` applies it.
- `compensator::LeadLag` and `compensator::Notch`: Tustin-discretized with prewarping,
  coefficients recomputed only when the time step changes. Need the `std` or `libm` feature.
- `Real::PI`.
- The tier 1 user-guide chapter: PID, feedforward, gain scheduling, cascades and compensators,
  with their equations and the contract every block follows.

## [0.1.0] - 2026-12-12

The first release: the `Controller` trait and tier 1 PID, with plants and metrics to check a
loop, and examples on the desktop and a Cortex-M4F.

### Added

- `pid::Pid`: discrete PID in parallel or ideal form (`pid::Gains`), derivative on measurement
  with a first-order derivative filter, and output limits. Built with `Pid::new` or
  `Pid::builder`.
- PID rate limits (`PidBuilder::rate_limit`), anti-windup (`pid::AntiWindup`: clamping, the
  default, or back-calculation) and bumpless transfer (`Pid::track`).
- `OutputLimits`, the output bounds every actuator-commanding controller carries.
- The `Controller` trait: `update(&setpoint, &measurement, time_step)` and `reset`, with
  associated `Scalar`, `Setpoint`, `Measurement` and `Output` types.
- The sealed `Real` scalar trait for `f32` and `f64`. The `libm` feature now pulls in the `libm`
  crate for `Real::sqrt`, `exp` and `tan` on `no_std` targets.
- `plants`: the `Plant` trait for user-defined models, a fixed-step RK4 integrator
  (`rk4_step`), and canonical plants (first-order lag, mass-spring-damper, DC motor, double
  integrator), all generic over `Real`.
- `metrics`: step-response metrics (rise time, overshoot, settling time, steady-state error).
- The `dc_motor_speed` example: a PI speed loop on a DC motor, checked against its first-order
  design, with anti-windup compared against a limit applied as a wrapper, and bumpless transfer
  from manual with `Pid::track`. It exits non-zero if a result leaves its bounds.
- `regulate-firmware` (unpublished): the same loop in `f32` as `no_std` firmware for
  `thumbv7em-none-eabihf`, with no allocator, computing its step-response metrics on the target.
- The `examples` CI job, which runs every example; the `bare-metal` job, which now also lints,
  builds and sizes the firmware; and the `qemu` job, which runs the firmware on an emulated
  Cortex-M4F and checks its output against the same loop on the host.
- A user-guide page for the examples, with code pulled from the compiled sources.
- The workspace: the `no_std` core crate `regulate`, `regulate-firmware` and `xtask`.
- `ControlError`, with the unchanged-on-error contract, and documented placeholder modules for
  the later tiers: `loops`, `linear`, `compensator`, `geometric`, `nonlinear`, `allocation` and
  `mpc`.
- The `std`, `alloc` and `libm` features. The core builds for `thumbv7em-none-eabihf`.
- The lint policy, doc-comment standard (`cargo xtask doc-lint`), KaTeX math in rustdoc, CI and
  a `justfile` that mirrors it, all shared with `estimate`.
- The README (thesis, scope, design principles and roadmap), `docs/design.md` and the MkDocs
  user guide.
- Community files: CONTRIBUTING, CITATION, CODE_OF_CONDUCT, SECURITY, and issue and pull
  request templates.

## [0.0.1] - 2026-12-09

A placeholder release that reserved the crate name on crates.io.

[Unreleased]: https://github.com/jbrodovsky/regulate/compare/v0.8.0...HEAD
[0.8.0]: https://github.com/jbrodovsky/regulate/compare/v0.7.0...v0.8.0
[0.7.0]: https://github.com/jbrodovsky/regulate/compare/v0.6.0...v0.7.0
[0.6.0]: https://github.com/jbrodovsky/regulate/compare/v0.5.0...v0.6.0
[0.5.0]: https://github.com/jbrodovsky/regulate/compare/v0.4.0...v0.5.0
[0.4.0]: https://github.com/jbrodovsky/regulate/compare/v0.3.0...v0.4.0
[0.3.0]: https://github.com/jbrodovsky/regulate/compare/v0.2.0...v0.3.0
[0.2.0]: https://github.com/jbrodovsky/regulate/compare/v0.1.0...v0.2.0
[0.1.0]: https://github.com/jbrodovsky/regulate/releases/tag/v0.1.0
