# API review (pre-1.0)

Two passes over the public API, as of 0.5 and 0.7, against the
[Rust API Guidelines](https://rust-lang.github.io/api-guidelines/checklist.html) and this
project's design rules. Items marked **Decision** need the maintainer, and the outcome is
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

## First pass (0.5)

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
   next publish. **Done in 0.5.0.**
8. **`ControlError` variants.** `NonFinite`, `InvalidParameter`, `DimensionMismatch`,
   `NotConverged`. `InvalidParameter` is carrying many meanings (uncontrollable plant,
   non-symmetric weight, bad limit). Option: split later; `#[non_exhaustive]` keeps that
   non-breaking. Note only.

## Second pass (0.7)

What changed since the first pass: `Plant` takes any number of inputs and outputs (breaking,
design.md decision 23), state feedback has a reference feedforward (24), `compensator` has filters and
`limits` a rate limiter (25), and `geometric` has pointing references and a translational controller
(20). The points under "What already holds" still hold.

1. **Types that cannot grow.** Adding a variant to a public enum, or a field to a struct with public
   fields, is a breaking change after 1.0. The configs (`SlidingModeConfig`, `WlsConfig`,
   `AttitudeGains`, `PositionGains`) have one field per symbol of a fixed equation, so they should
   stay as they are. Two may well grow: `AntiWindup` (another scheme) and `StepMetrics` (another
   metric), which callers read but rarely build. **Decision, open.** Recommendation: mark those two
   `#[non_exhaustive]` before 1.0.
2. **The empty `mpc` module.** It is public and holds only a plan, and a 1.0 crate should not promise
   a module it does not have. **Decision, open.** Recommendation: remove it before 1.0, and add it
   back with the implementation, which is not a breaking change. The roadmap says the same thing.
3. **`limits()` is missing on some controllers.** `Pid`, `AttitudeController` and
   `TranslationController` return their limits. `StateFeedback`, `Lqi`, `SlidingMode` and `Indi`
   do not. Adding it does not break anything, so it can come at any time.
4. **`reset_to` is only on the new filters.** `LeadLag` and `Notch` start from zero, which is a
   transient if the signal does not. Adding it does not break anything. A lag's settled output is its
   gain times the input.
5. **Two ways to state a filter's speed.** `PidBuilder::derivative_filter` takes a time constant
   $T_f$, and the filters take a cutoff $\omega_c = 1 / T_f$. Each is what its own literature uses.
   Note only.

## Before 1.0

- **The maintainer's part:** James's own examples (#33) and a full review of the API. They come first.
- **Two open decisions** from the second pass: `#[non_exhaustive]` on `AntiWindup` and `StepMetrics`, and
  the empty `mpc` module. Both are small.
- **The nalgebra gate** (decision 16, #36). nalgebra is at 0.35 and is part of the public API, so either
  1.0 waits for nalgebra 1.0, or a new nalgebra version means a new major version of regulate.
- **An attitude type of its own** (decision 21), if a shared Lie-groups crate exists by then.
- **CI:** make the semver check a gate instead of a report.
