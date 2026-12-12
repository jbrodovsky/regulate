# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this
project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html). Before 1.0, a
minor version bump (0.x) may contain breaking changes.

## [Unreleased]

### Added

- Criterion benchmarks (`cargo bench -p regulate`) and docs/benchmarks.md with desktop timings
  and the embedded cycle-count method.
- `serde` feature: `Serialize`/`Deserialize` for gains, limits and configs; validated types
  deserialize through their constructors.
- `allocation`: `pseudo_inverse`, `redistributed_pseudo_inverse` and box-constrained
  `weighted_least_squares` (active set, `WlsConfig`); needs `std` or `libm`.
- `nonlinear::Indi`: incremental nonlinear dynamic inversion $u = u_0 + G^{-1}(\nu - \dot x_0)$
  for square effectiveness, with `nonlinear::IndiMeasurement` (needs `std` or `libm`).
- `nonlinear::SlidingMode`: sliding mode control with a boundary layer on $s = \dot e + \lambda e$,
  with optional equivalent control (`update_with_equivalent`), and the `nonlinear::PhaseState` data type.
- `linear::ackermann_gain`: single-input pole placement by Ackermann's formula.
- Discrete LQR and LQI: `linear::lqr_gain`, `linear::StateFeedback` (saturated $u = -K(x - x_r)$)
  and `linear::Lqi` (output-error integrator held while any input saturates).
- `linear::solve_dare`: the discrete algebraic Riccati equation by the structured doubling
  algorithm, and `ControlError::NotConverged` for solvers that fail to converge.
- nalgebra 0.35 (static sizes), re-exported as `regulate::nalgebra`, and `linear`:
  `ContinuousStateSpace`, `DiscreteStateSpace`, and exact zero-order-hold discretization.
- Feedforward: `loops::Feedforward` ($u_{ff} = k_r r + k_v \dot r$) and
  `Pid::update_with_feedforward`, which adds it before saturation so limits and anti-windup see
  the total.
- `loops::Schedule`: a fixed-size gain schedule, linearly interpolated and held at its ends,
  over any `loops::Interpolate` value (scalars and `pid::Gains`). `Pid::set_gains` applies it.
- `pid::Pid`: discrete PID in parallel or ideal form (`pid::Gains`), derivative on measurement
  with a first-order derivative filter, and output limits. Built with `Pid::new` or
  `Pid::builder`.
- PID rate limits (`PidBuilder::rate_limit`), anti-windup (`pid::AntiWindup`: clamping, the
  default, or back-calculation) and bumpless transfer (`Pid::track`).
- `OutputLimits`, the output bounds every actuator-commanding controller carries.
- `compensator::LeadLag` and `compensator::Notch`: Tustin-discretized with prewarping,
  coefficients recomputed only when the time step changes. Need the `std` or `libm` feature.
- `Real::PI`.
- The `Controller` trait: `update(&setpoint, &measurement, time_step)` and `reset`, with
  associated `Scalar`, `Setpoint`, `Measurement` and `Output` types.
- The sealed `Real` scalar trait for `f32` and `f64`. The `libm` feature now pulls in the `libm`
  crate for `Real::sqrt`, `exp` and `tan` on `no_std` targets.
- `plants`: the `Plant` trait for user-defined models, a fixed-step RK4 integrator
  (`rk4_step`), and canonical plants (first-order lag, mass-spring-damper, DC motor, double
  integrator), all generic over `Real`.
- `metrics`: step-response metrics (rise time, overshoot, settling time, steady-state error).
- The workspace: the `no_std` core crate `regulate` and `xtask`.
- `ControlError`, with the unchanged-on-error contract, and documented placeholder modules for
  every roadmap tier: `pid`, `loops`, `linear`, `compensator`, `geometric`, `nonlinear`,
  `allocation` and `mpc`.
- The `std`, `alloc` and `libm` features. The core builds for `thumbv7em-none-eabihf`.
- The lint policy, doc-comment standard (`cargo xtask doc-lint`), KaTeX math in rustdoc, CI and
  a `justfile` that mirrors it, all shared with `estimate`.
- The README (thesis, scope, design principles and roadmap), `docs/design.md` and the MkDocs
  user guide.
- Community files: CONTRIBUTING, CITATION, CODE_OF_CONDUCT, SECURITY, and issue and pull
  request templates.

[Unreleased]: https://github.com/jbrodovsky/regulate/commits/main
