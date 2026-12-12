# Design decisions

This file records the decisions that shape the code. Decisions inherited from
[`estimate`](https://github.com/jbrodovsky/estimate/blob/main/docs/design.md) are marked as such;
the two crates are meant to feel like one stack.

## Resolved

1. **Workspace shape:** one `no_std` core crate (`regulate`) and `xtask` for repository
   tooling, with the same lint policy, doc-comment template, CI jobs and `justfile` as
   `estimate`. There is no separate simulator crate (dropped 2026-12-12): plant models and
   step-response metrics live in the core as `regulate::plants` and `regulate::metrics`,
   generic over `Real` and allocation-free like everything else. Users implement
   `plants::Plant` for their own models; the module ships a few canonical ones.
2. **Errors (inherited):** one non-generic `ControlError` (`Copy`, `Eq`, `#[non_exhaustive]`,
   payloads only `usize`), so signatures stay `Result<_, ControlError>`. New variants land with
   the controller that returns them.
3. **Unchanged-on-error contract (inherited):** a controller that returns `Err` leaves its state
   (integrator, filter memory, previous error) bit-identical. Compute into temporaries and commit
   last.
4. **Naming (inherited):** descriptive names (`setpoint`, `measurement`, `time_step`,
   `proportional_gain`), never bare math symbols. Docs give the symbol next to the name.
5. **Static dispatch (inherited):** no `dyn Controller`; requirements live on the `impl`.
6. **Bounded outputs:** every controller that commands an actuator carries its output limits.
   Saturation is part of the control law, not a wrapper, so anti-windup can see it.
7. **Explicit time step:** controllers are discrete-time and take `time_step` on every update.
   A non-positive or non-finite time step is `ControlError::InvalidParameter` or `NonFinite`.
8. **`Controller` trait shape** (#1): four associated types, `Scalar`, `Setpoint`,
   `Measurement` and `Output`, plus `update(&setpoint, &measurement, time_step)` and `reset`.
   - Setpoint and measurement stay separate types: they differ for an attitude controller
     (desired rotation vs measured rotation and body rate) and for LQR (reference state vs
     estimate), and keeping both matches $u = \kappa(r, y)$.
   - The scalar is an associated type, not a parameter: a controller has exactly one scalar, and
     a parameter would allow several impls per type and break inference at call sites.
   - Inputs are passed by reference so `Dyn` vectors are not moved or cloned; scalar callers
     write `&setpoint`.
   - `reset` is infallible and keeps gains and limits. Bumpless transfer (seeding the
     integrator) is an inherent method on the controllers that support it, not on the trait.
9. **Tier 1 scalar trait** (#2): our own sealed `Real` trait, implemented for `f32` and `f64`
   only. It keeps num-traits and simba out of the tier 1 public API, so a PID-only user never
   sees a pre-1.0 type, and being sealed lets us add methods without a breaking change.
   Arithmetic, comparison, `abs`, `min`, `max`, `clamp` and `is_finite` need no features;
   `sqrt`, `exp` and `tan` need `std` or `libm` (the `libm` crate, internal only). Tier 2 code
   bounds `T: Real + nalgebra::RealField`. Name the generic scalar `T` so clippy's
   `arithmetic_side_effects` allow-list applies.
10. **Compensator time step** (#15, #16): lead-lag and notch filters take `time_step` on every
    update like every other block, and recompute their prewarped Tustin coefficients only when
    it differs from the previous call (one `tan`), so a steady loop rate costs nothing extra
    and a jittery scheduler stays correct. Direct form I state keeps past inputs and outputs
    meaningful across a coefficient change. Compensators carry no output limits: they shape
    signals, not actuators.
11. **Tier 2 matrix sizes** (#18, James 2026-12-12): static sizes only for now. Tier 2 code uses
    nalgebra `SMatrix`/`SVector` with const generics ($N$ states, $M$ inputs, $P$ outputs), so
    shapes are checked at compile time and nothing allocates. `Dyn` sizes behind `alloc` come
    later, in their own change, without breaking static users. nalgebra is 0.35, matching
    `estimate`, re-exported as `regulate::nalgebra`. nalgebra implements `RealField` for floats
    only with `std` or `libm`, so `linear` needs one of them.
12. **Dependency policy** (#34, James 2026-12-09): `regulate` stays 0.x until every crate that
    appears in its public API is 1.0, so a 1.0 `regulate` never forces a breaking upgrade on
    users through a dependency. Today that is nalgebra (re-exported; simba and num-traits come
    with it). We wait for upstream 1.0 rather than wrapping nalgebra in our own types; #36 tracks
    it. Using mature 0.x crates before 1.0 is fine. If nalgebra stays 0.x, pinning one specific
    minor version and declaring 1.0 is the fallback, decided then. Internal-only dependencies
    (`libm`) and dev-dependencies (`proptest`) do not count. `serde` (optional, behind the
    `serde` feature) is public but already 1.0. Every new dependency is justified in
    its PR and, if public, recorded here.
13. **Serialization** (#31): an optional `serde` feature derives `Serialize`/`Deserialize` for
    gains, limits and configuration structs. Types with invariants (`OutputLimits`,
    `pid::Gains`, `loops::Feedforward`) deserialize through their constructors, so an invalid
    file is an error, not an invalid value. Controllers themselves (internal state) are not
    serializable yet.

## Open

- **`estimate` integration.** An optional `estimate` dependency behind a feature, pinned to the
  same nalgebra minor version, so an LQG controller takes a `KalmanFilter` belief directly.
- **Cascade saturation feedback.** How an inner loop's saturation is reported to the outer loop
  for anti-windup without coupling their types.
- **MPC solver trait** (after v1). The minimum interface that both an embedded QP solver and a
  desktop solver can implement.

## Constraints

- `no_std`, allocation-free, panic-free core. Enforced by clippy (`unwrap_used`, `expect_used`,
  `panic`, `indexing_slicing` denied) and a bare-metal CI build.
- Static dispatch only; no `dyn Controller`.
- nalgebra is public API and pinned to the same minor version as `estimate` (0.35).
- Public docs follow one template (summary, `# Arguments`, `# Returns`, `# Errors`, a runnable
  `# Examples`), set out in AGENTS.md and enforced by `cargo xtask doc-lint` in CI.
