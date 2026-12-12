# API review (pre-1.0)

A pass over the public API, as of the full PR stack (through the user guide), against the
[Rust API Guidelines](https://rust-lang.github.io/api-guidelines/checklist.html) and this
project's design rules. Items marked **Decision** need the maintainer; the rest are notes.

## What already holds

- **C-COMMON-TRAITS / C-DEBUG:** every public type derives `Debug`, `Clone`, `Copy` and
  `PartialEq`; `Default` where there is a sensible default (`AntiWindup`, `PhaseState`,
  `StepConfig`). Float-carrying types cannot be `Eq` or `Hash`.
- **C-SEND-SYNC:** all types are plain data, so `Send + Sync` automatically.
- **C-GOOD-ERR:** one `ControlError`, `Copy + Eq + Hash`, `Display`, `core::error::Error`,
  `#[non_exhaustive]`.
- **C-SEALED:** `Real` is sealed, so methods can be added without a breaking change.
- **C-CTOR / C-BUILDER:** `new` validates and returns `Result`; `Pid::builder` for the advanced
  options. **C-GETTER:** accessors are named for the field (`gains()`, `limits()`), no `get_`.
- **No panics, no allocation, no `unsafe`, no `dyn`:** enforced by clippy and the bare-metal build.
- **Dependencies:** only nalgebra (and serde, optional) in the public API; audited in CI.

## Findings

1. **Freeze the `Controller` trait as it is.** **Decision.** Four associated types,
   `update(&setpoint, &measurement, time_step)` and infallible `reset` have carried PID, LQR,
   LQI, sliding mode and INDI without strain. Recommendation: freeze now and record it as a
   design decision. One thing to decide before freezing: whether `Controller` should get a
   provided method (for example `name()` or an output-limits accessor). Recommendation: no;
   adding provided methods later is non-breaking anyway.
2. **Stateless controllers ignore `time_step`.** `StateFeedback`, `Lqi`, `SlidingMode` and `Indi`
   validate it but do not use it; their gains were designed for one sample period. Options: keep
   (uniform trait, harmless), or store the design period in discrete controllers and reject a
   mismatch. Recommendation: keep, documented as now.
3. **Compensators don't implement `Controller`.** `LeadLag::update(input, time_step)` and
   `Notch::update` shape one signal; there is no setpoint/measurement pair. Consistent with
   decision 10 (filters, not controllers). Note only.
4. **`Config` structs with public fields vs validated types with private fields.**
   `SlidingModeConfig` and `WlsConfig` are public-field data checked when used;
   `OutputLimits`, `Gains`, `Feedforward` keep invariants with private fields. That is the rule
   "plain data in, validation at the boundary"; the guide states it. Note only.
5. **`Lqi::new::<NA>`.** The extra const parameter is a stable-Rust workaround for `N + P`. When
   `generic_const_exprs` stabilizes it can go, but removing a parameter is breaking. **Decision**
   at 1.0: accept it, or hide it behind a constructor that takes the augmented weights as
   separate state and integral blocks ($Q_x$, $Q_z$, cross term zero), which needs no `NA`.
   Recommendation: switch to the block constructor before 1.0; most users want block-diagonal
   weights anyway.
6. **Naming.** `Feedforward::command` computes a value without state, so not `update`; fine.
   `loops::Schedule::evaluate` likewise. `allocation` uses free functions because it is
   stateless and $B$ often changes per step. Note only.
7. **Feature-gated modules.** `linear`, `compensator`, `allocation` and `nonlinear::Indi` need
   `std` or `libm`. docs.rs should build with `--features libm` or `all-features` so they
   appear. **Action** (small): add `all-features = true` and the `doc_cfg` badge to
   `[package.metadata.docs.rs]` before the first publish.
8. **`ControlError` variants.** `NonFinite`, `InvalidParameter`, `DimensionMismatch`,
   `NotConverged`. `InvalidParameter` is carrying many meanings (uncontrollable plant,
   non-symmetric weight, bad limit). Option: split later; `#[non_exhaustive]` keeps that
   non-breaking. Note only.

## Before 1.0

- Decide findings 1 and 5.
- Action 7.
- The nalgebra 1.0 gate (decision 12, #36).
