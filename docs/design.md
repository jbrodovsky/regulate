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
   Arithmetic, comparison, `abs`, `min`, `max`, `clamp`, `is_finite` and the constants
   (`ZERO`, `ONE`, `HALF`, `PI`) need no features; `sqrt`, `exp` and `tan` need `std` or
   `libm` (the `libm` crate, internal only). Tier 2 code bounds `T: Real + nalgebra::RealField`.
   Name the generic scalar `T` so clippy's `arithmetic_side_effects` allow-list applies.
10. **Gain schedules** (#14, James 2026-12-12): `loops::Schedule<T, V, N>` is a fixed-size
    table of strictly increasing breakpoints and their values, interpolated linearly and held
    at the ends, with no allocation. It interpolates any value that implements the public
    `loops::Interpolate<T>` trait, which ships for scalars and `pid::Gains`, so users can
    schedule their own parameter structs. A schedule sits outside the controller and is applied
    by a plain call each step, `pid.set_gains(schedule.evaluate(airspeed)?)`. Changing gains
    is bumpless in the integral term because the integrator stores $k_i \int e$, not $\int e$.
11. **Compensator time step** (#15, #16): lead-lag and notch filters take `time_step` on every
    update like every other block, and recompute their prewarped Tustin coefficients only when
    it differs from the previous call (one `tan`), so a steady loop rate costs nothing extra
    and a jittery scheduler stays correct. Direct form I state keeps past inputs and outputs
    meaningful across a coefficient change. Compensators carry no output limits: they shape
    signals, not actuators.
12. **Feedforward** (#13, James 2026-12-12): feedforward enters a PID loop inside the law,
    before saturation. `Pid::update_with_feedforward` computes
    $v_k = k_p e_k + I_k - k_d D_k + u_{\text{ff}}$, and the output limits, rate limit and
    anti-windup act on that total, so the integrator cannot wind up against a feedforward that
    saturates the actuator. `loops::Feedforward` computes the linear term
    $u_{\text{ff}} = k_r r + k_v \dot{r}$, but any model-based term can be passed in.
    `Controller::update` is the same law with $u_{\text{ff}} = 0$, and
    `Pid::track_with_feedforward` keeps the switch from manual bumpless while feedforward is
    active.
13. **Tier 2 matrix sizes** (#18, James 2026-12-12): static sizes only for now. Tier 2 code uses
    nalgebra `SMatrix`/`SVector` with const generics ($N$ states, $M$ inputs, $P$ outputs), so
    shapes are checked at compile time and nothing allocates. `Dyn` sizes behind `alloc` come
    later, in their own change, without breaking static users. nalgebra is 0.35, matching
    `estimate`, re-exported as `regulate::nalgebra`. nalgebra implements `RealField` for floats
    only with `std` or `libm`, so `linear` needs one of them.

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
