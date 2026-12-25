# Design decisions

This file records the decisions that shape the code. Decisions inherited from
[`estimate`](https://github.com/jbrodovsky/estimate/blob/main/docs/design.md) are marked as such;
the two crates are meant to feel like one stack.

## Resolved

1. **Workspace shape:** one `no_std` core crate (`regulate`), an unpublished examples crate
   (decision 22) and `xtask` for repository tooling, with the same lint policy, doc-comment template, CI jobs and `justfile` as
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
    and a jittery scheduler stays correct. The state is past signals, which stay meaningful across a
    coefficient change: the last input and output of a first-order filter, and the outputs of the
    two integrators of a second-order one. The second-order filters are not in direct form, whose
    DC gain is lost to rounding in `f32` at high sample rates (#111). Compensators carry no output limits: they shape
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
13. **Cascade saturation feedback** (#12, James 2026-12-12): the inner loop reports which
    limit held its last command, as a `limits::Saturation` (`Unsaturated`, `Lower`, `Upper`)
    through the `limits::Saturating` trait. The outer loop takes it through the
    `loops::Inhibit` trait: `inhibit(direction)` holds its integrator for the next update in
    the direction the inner loop cannot follow, which is conditional integration across the
    two loops. A rate limit counts as saturation. The loops share no types beyond the enum.
    - The hold is a one-shot call, not an argument to `update`, so it composes with every
      update variant (`update_with_feedforward` included) without multiplying methods. A failed
      update leaves it pending, per the unchanged-on-error contract.
    - `loops::Cascade<Outer, Inner>` makes those calls each step and implements `Controller`,
      with the measurement as the pair `(outer, inner)`. It steps a copy of the outer loop and
      commits it only once the inner loop succeeds, so a failed update leaves both unchanged.
      A cascade is itself `Saturating` and `Inhibit`, so cascades nest.
    - It assumes the inner loop is direct-acting (a higher setpoint raises its command), as a
      `Pid` with non-negative gains is. Both loops run at one rate; a slower outer loop makes
      the same calls by hand.
    - Rejected: back-solving the inner loop's realizable setpoint for the outer loop to track
      (exact, but it inverts the inner law and fails at $k_p = 0$), and setting the outer
      limits each step to the inner loop's unsaturated range (also an inversion, a step late).
14. **Tier 2 matrix sizes** (#18, James 2026-12-12): static sizes only for now. Tier 2 code uses
    nalgebra `SMatrix`/`SVector` with const generics ($N$ states, $M$ inputs, $P$ outputs), so
    shapes are checked at compile time and nothing allocates. `Dyn` sizes behind `alloc` come
    later, in their own change, without breaking static users. nalgebra is 0.35, matching
    `estimate`, re-exported as `regulate::nalgebra`. nalgebra implements `RealField` for floats
    only with `std` or `libm`, so `linear` needs one of them.
15. **Geometric control conventions** (#25, #26): attitudes are nalgebra `UnitQuaternion`s $R$
    mapping body to world, angular velocity and torque are in the body frame, and the attitude
    error is a right (body-frame) perturbation, all as in `estimate`'s `So3<T, Right>`, so an
    `estimate` attitude estimate is a valid measurement with no conversion. There is no
    `estimate` dependency; the shared vocabulary is nalgebra's types.
    - The attitude law is Lee, Leok and McClamroch (2010): $e_R = \frac{1}{2}(R_d^\top R -
      R^\top R_d)^\vee$ rather than $\operatorname{Log}(R_d^\top R)$, because it is smooth
      everywhere (Log is not at a half turn), needs no transcendental functions, and carries
      the almost-global stability proof. Scalar gains $k_R$, $k_\Omega$, as in that proof.
    - `PoseController` is for fully actuated bodies (spacecraft with thrusters, underwater
      vehicles, manipulator end effectors): a world-frame PD force with gravity and reference
      feedforward, rotated into the body frame, alongside the attitude torque. Translation is
      then linear and decoupled from attitude.
    - Not as one controller: Lee's underactuated multirotor law, which builds the reference
      attitude from the desired thrust direction and needs the reference's jerk and snap for
      exact feedforward. Decision 20 splits it into generic blocks instead.
16. **Dependency policy** (#34, James 2026-12-09): `regulate` stays 0.x until every crate that
    appears in its public API is 1.0, so a 1.0 `regulate` never forces a breaking upgrade on
    users through a dependency. Today that is nalgebra (re-exported; simba and num-traits come
    with it). We wait for upstream 1.0 rather than wrapping nalgebra in our own types; #36 tracks
    it. Using mature 0.x crates before 1.0 is fine. If nalgebra stays 0.x, pinning one specific
    minor version and declaring 1.0 is the fallback, decided then. Internal-only dependencies
    (`libm`) and dev-dependencies (`proptest`) do not count. `serde` (optional, behind the
    `serde` feature) is public but already 1.0. Every new dependency is justified in its PR
    and, if public, recorded here.
17. **Serialization** (#31, James 2026-12-12): an optional `serde` feature derives `Serialize`
    and `Deserialize` for gains, limits and configuration structs. Types with invariants
    (`OutputLimits`, `pid::Gains`, `loops::Feedforward`) deserialize through their constructors,
    so an invalid file is an error, not an invalid value. `geometric::AttitudeState` and
    `AttitudeReference` likewise reject a quaternion that is not unit length. Controllers themselves (internal state)
    are not serializable yet.
18. **`Controller` trait frozen** (#30, James 2026-12-14): the trait of decision 8 is the 1.0
    trait. After PID, LQR, LQI, sliding mode, INDI and geometric control it needs no change, so
    the associated types, `update` and `reset` stay as they are through 1.0. Provided methods
    may still be added later, since that is not breaking; none is planned. The API review
    (docs/api-review.md) records the evidence.
19. **LQG and `estimate`** (#23, James 2026-12-12): no `estimate` dependency. LQG is
    composition, by the separation principle: any estimator's state estimate is passed as the
    measurement to `linear::StateFeedback` or `linear::Lqi`. regulate defines no estimator type
    or trait, so it stays independent of `estimate`'s manifold and Lie-group design. Revisit
    once `estimate` ships, if a real use needs more than passing a vector. Geometric control
    shares `estimate`'s conventions (decision 15) the same way, through nalgebra's types.
20. **Pointing references and translational control** (#68, James 2026-12-14): thrust-vectored
    pose control (a multirotor, a gimballed rocket: any body that pushes along one axis) is
    composed, not shipped as a controller. Lee's underactuated SE(3) law splits into two
    generic blocks in `geometric` and some vehicle wiring that lives outside `src`.
    - `TranslationController`: the world-frame force
      $F = \operatorname{sat}(m(\ddot{x}_d - g) - k_x e_x - k_v e_v)$ that drives a mass along a
      position reference. `PoseController` computes its force with the same function, then
      rotates it into the body frame as before.
    - `PointingFrame`: an attitude reference that points one body axis along a world-frame
      vector and turns a second toward a heading, with the reference's body rate and
      acceleration differentiated exactly from the vectors' first two derivatives. Which axes
      are chosen is a parameter, so no frame convention (z-up, NED, FLU, FRD) is built in.
      Degenerate inputs (a vanishing vector, a heading parallel to it) are errors, never a
      wrong attitude.
    - The derivatives come from the caller, and `PointingFrame` differentiates exactly what it
      is given. The `quadrotor_circle` example passes the full commanded force with derivatives
      from the reference alone (differential flatness): $\dot{f}_d = m x_d^{(3)}$,
      $\ddot{f}_d = m x_d^{(4)}$. That is exact feedforward on the reference. Off it, the
      dropped feedback part of $\dot{f}_d$ and $\ddot{f}_d$ makes $\Omega_d$ and
      $\dot{\Omega}_d$ wrong by a term proportional to the tracking errors, which puts the
      closed loop outside the hypotheses of Lee's theorem (exponential stability for an
      attitude error below 90°, almost-global exponential attractiveness below 180°; not
      almost-global stability). It converges in practice when the attitude loop is much faster
      than the translational loop. Zero jerk and snap reduce it to the quasi-static case.
      "Exact on the reference" also needs the translational limits not to clip the reference
      force $m(\ddot{x}_d - g)$.
    - Rejected: a bundled thrust-vector controller (vehicle-specific), and leaving everything
      to the example (the pointing derivatives are error-prone math that deserves tested
      library code).
21. **Attitude representation is provisional** (James 2026-12-15): `geometric` keeps nalgebra's
    `UnitQuaternion` for attitude, with no attitude trait in regulate for now. A shared embedded
    Lie-groups crate may replace it, and its trait would live in that crate, with regulate
    depending on it. A trait defined here would force that crate to depend on regulate, or force
    adapter wrappers (orphan rule), and would guess at an API that does not exist yet.
    - The swap is contained: the controllers convert attitude to a rotation matrix on entry
      (`to_rotation_matrix`) and do the law on `Matrix3` with a private `vee`. The only other
      quaternion operations are `inverse_transform_vector` (`PoseController`) and
      `from_rotation_matrix` (`PointingFrame`); no Exp or Log. Adopting the Lie crate means
      making the attitude field types of `AttitudeState`, `AttitudeReference`, `PoseState` and
      `PoseReference` generic over its trait, plus a type parameter on the controllers and
      `PointingFrame`, all inside `geometric.rs`.
    - Revisit when the Lie-groups crate exists, before 1.0, since the change is breaking.
22. **Examples crate:** worked examples, their plants and their figures live in
    `regulate-examples`, which is never published, as in `estimate`. This keeps plotting, seeded
    noise and the `estimate` dependency of the LQG examples out of the core's manifest, dev
    dependencies included. Both firmwares are members of the workspace under it:
    `regulate-examples/firmware`, which QEMU runs in CI, and `regulate-examples/motor-drive`, for a
    Nucleo-F446RE, which CI can only build. Figures are committed as SVG, drawn by the examples
    themselves, so a diff shows a change in behavior.

23. **Plant shape** (#76, James 2026-12-21): `plants::Plant<T>` has associated `State`, `Input` and
    `Output` types, like `Controller`, so a state-feedback controller's vectors pass straight to
    `rk4_step`. The scalar stays a parameter, not an associated type, because one plant can serve
    both `f32` and `f64` (`DoubleIntegrator` has no parameters to tell them apart).
    - `plants::StateVector` is the one operation RK4 needs, $x + s v$. It is implemented for arrays
      and `SVector`, and is open so a plant can use a struct with named states.
    - `Plant` keeps $y = h(x)$, with no direct term from the input. `ContinuousStateSpace`
      implements it with $y = C x$, and a model with $D \ne 0$ adds $D u$ itself.
    - Rejected: associated input and output with array states (vectors would still convert every
      step), and const input and output counts (one-input plants would wrap every number in an
      array).

24. **Reference feedforward** (#74, James 2026-12-21): `StateFeedback::update_with_feedforward` adds
    $u_r$ inside the saturation, as decision 12 does for `Pid`, and `update` is the same law with
    $u_r = 0$. `DiscreteStateSpace::reference_gains` solves for the gains $N_x$ and $N_u$ once, so a
    moving setpoint costs two small products per step.
    - Only for plants with as many outputs as inputs. Other shapes need a least-squares choice
      that belongs to the user.
    - A plant that cannot hold its output (a zero at $z = 1$) is `InvalidParameter`. Rounding hides
      the singularity from elimination, so it is detected by how much $X^{-1} X$ cancels, a measure
      that does not depend on units.

25. **Filters** (#77, James 2026-12-21): `compensator` also has `LowPass`, `SecondOrderLowPass` and
    `FilteredDerivative`, built like `LeadLag` and `Notch` on one private first-order and one
    second-order memory. `RateLimiter` is in `limits`, because it needs no `tan` and so no `libm`.
    - The new blocks have `reset_to`, since each misbehaves at start-up when it begins from zero. It returns
      `NonFinite` rather than store a value that would poison every later output.
    - `FilteredDerivative` prewarps only its pole. Prewarping the difference too would match the
      gain at the cutoff exactly but scale the slope of a ramp, which is what a derivative is for.
    - One channel each. Several channels are an array of filters, since filters are `Copy`.

26. **Heading** (#109): the core has the one part that is easy to get wrong, `loops::HeadingLoop`, a
    proportional loop on a wrapped angle with a limited turn rate. The rest of a heading and speed
    controller (drag, propellers, rudder) belongs to a vehicle and lives in the
    `heading_and_speed` example, as the constraint below says.
    - It has no integral action. The integral belongs in the turn rate loop, next to the actuator, whose
      saturation it has to hear about.
    - Wrapping needs the remainder, so the sealed `Real` has `Rem` as a supertrait. Both are in
      `core`, so no `libm` is needed.

## Open

- **MPC solver trait** (after v1). The minimum interface that both an embedded QP solver and a
  desktop solver can implement.

## Constraints

- `no_std`, allocation-free, panic-free core. Enforced by clippy (`unwrap_used`, `expect_used`,
  `panic`, `indexing_slicing` denied) and a bare-metal CI build.
- Static dispatch only; no `dyn Controller`.
- `regulate/src` holds generic controller families and building blocks; vehicle-specific loops
  live in examples, tests and the user guide (James 2026-12-14).
- nalgebra is public API and pinned to the same minor version as `estimate` (0.35).
- Public docs follow one template (summary, `# Arguments`, `# Returns`, `# Errors`, a runnable
  `# Examples`), set out in AGENTS.md and enforced by `cargo xtask doc-lint` in CI.
