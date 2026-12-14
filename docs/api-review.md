# API review (pre-1.0)

A pass over the public API as of 0.4 plus the `serde` feature, against the
[Rust API Guidelines](https://rust-lang.github.io/api-guidelines/checklist.html) and this
project's design rules. Items marked **Decision** needed the maintainer; their outcome is
recorded with them. The rest are notes.

## What already holds

- **C-COMMON-TRAITS / C-DEBUG:** every public type derives `Debug`, `Clone`, `Copy` and
  `PartialEq`; `Default` where there is a sensible default (`AntiWindup`, `PhaseState`,
  `StepConfig`). Float-carrying types cannot be `Eq` or `Hash`.
- **C-SERDE:** gains, limits, configs and plain data types implement `Serialize` and
  `Deserialize` behind the `serde` feature; validated types deserialize through their
  constructors (design.md decision 17).
- **C-SEND-SYNC:** all types are plain data, so `Send + Sync` automatically.
- **C-GOOD-ERR:** one `ControlError`, `Copy + Eq + Hash`, `Display`, `core::error::Error`,
  `#[non_exhaustive]`.
- **C-SEALED:** `Real` is sealed, so methods can be added without a breaking change.
- **C-CTOR / C-BUILDER:** `new` validates and returns `Result`; `Pid::builder` for the advanced
  options. **C-GETTER:** accessors are named for the field (`gains()`, `limits()`), no `get_`.
- **No panics, no allocation, no `unsafe`, no `dyn`:** enforced by clippy and the bare-metal build.
- **Dependencies:** only nalgebra (and serde, optional) in the public API; audited in CI.

## Findings

1. **Freeze the `Controller` trait as it is.** **Decision: frozen** (James, 2026-12-14;
   design.md decision 18). Four associated types, `update(&setpoint, &measurement, time_step)`
   and infallible `reset` have carried PID, LQR, LQI, sliding mode, INDI and geometric attitude
   and pose control without strain; the attitude controller is the case decision 8 kept
   setpoint and measurement apart for. No provided methods for now (for example `name()` or an
   output-limits accessor); adding one later is non-breaking.
2. **Static laws ignore `time_step`.** `StateFeedback`, `Lqi`, `SlidingMode`, `Indi`,
   `AttitudeController` and `PoseController` validate it but do not use it; the discrete ones'
   gains were designed for one sample period. Options: keep
   (uniform trait, harmless), or store the design period in discrete controllers and reject a
   mismatch. Recommendation: keep, documented as now.
3. **Compensators don't implement `Controller`.** `LeadLag::update(input, time_step)` and
   `Notch::update` shape one signal; there is no setpoint/measurement pair. Consistent with
   decision 11 (they shape signals, not actuators). Note only.
4. **`Config` structs with public fields vs validated types with private fields.**
   `SlidingModeConfig`, `WlsConfig`, `AttitudeGains` and `PositionGains` are public-field data
   checked when used;
   `OutputLimits`, `Gains`, `Feedforward` keep invariants with private fields. That is the rule
   "plain data in, validation at the boundary"; the guide states it. Note only.
5. **`Lqi::new::<NA>`.** The extra const parameter is a stable-Rust workaround for `N + P`. When
   `generic_const_exprs` stabilizes it can go, but removing a parameter is breaking.
   **Decision: replace it** (James, 2026-12-14) with a constructor that takes the augmented
   weights as separate state and integral blocks ($Q_x$, $Q_z$, cross term zero), which needs
   no `NA`. Most users want block-diagonal weights anyway. **Done in 0.5.0:**
   `Lqi::new(plant, Q_x, Q_z, R, limits)`. The $(N + P)$-sized Riccati equation is still solved,
   by the same structured doubling as `solve_dare`, on a private matrix type stored as four
   static blocks with its own pivoted Gauss-Jordan inverse.
6. **Naming.** `Feedforward::command` computes a value without state, so not `update`; fine.
   `loops::Schedule::evaluate` likewise. `allocation` uses free functions because it is
   stateless and $B$ often changes per step. Note only.
7. **Feature-gated modules.** `linear`, `compensator`, `geometric`, `allocation` and
   `nonlinear::Indi` need `std` or `libm`, and the serde impls need `serde`. docs.rs builds
   default features, which include `std`, so the modules appear but the serde impls do not.
   **Action** (small): set `all-features = true` in `[package.metadata.docs.rs]` before the
   next publish.
8. **`ControlError` variants.** `NonFinite`, `InvalidParameter`, `DimensionMismatch`,
   `NotConverged`. `InvalidParameter` is carrying many meanings (uncontrollable plant,
   non-symmetric weight, bad limit). Option: split later; `#[non_exhaustive]` keeps that
   non-breaking. Note only.

## Before 1.0

- The nalgebra 1.0 gate (decision 16, #36).
