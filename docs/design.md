# Design decisions

This file records the decisions that shape the code. Decisions inherited from
[`estimate`](https://github.com/jbrodovsky/estimate/blob/main/docs/design.md) are marked as such;
the two crates are meant to feel like one stack.

## Resolved

1. **Workspace shape (inherited):** a `no_std` core crate (`regulate`), an unpublished
   desktop crate built on top of it (`regulate-sim`), and `xtask` for repository tooling. The
   same lint policy, doc-comment template, CI jobs and `justfile` as `estimate`.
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

## Open

- **`Controller` trait shape.** The README sketch (`update(setpoint, measurement, time_step)` and
  `reset`) is a starting point. To settle with the first PID implementation: whether `Setpoint`
  and `Measurement` are separate associated types or one `Input`, and whether the scalar is an
  associated type or a parameter.
- **Scalar trait for tier 1.** `num_traits::Float` (lighter) or `nalgebra::RealField` (matches
  `estimate`, needed in tier 2 anyway).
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
- nalgebra, once added, is public API and pinned to the same minor version as `estimate`.
- Public docs follow one template (summary, `# Arguments`, `# Returns`, `# Errors`, a runnable
  `# Examples`), set out in AGENTS.md and enforced by `cargo xtask doc-lint` in CI.
