# Pointing references and translational control Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add two generic geometric blocks, `TranslationController` and `PointingFrame`, and show
thrust-vectored (quadrotor) tracking composed from them in an example, closing #68.

**Architecture:** Both blocks live in `regulate/src/geometric.rs` (the project prefers one large
module file). `PoseController` calls the same crate-private force function as
`TranslationController`. The quadrotor loop exists only in `regulate/examples/quadrotor_circle.rs`
and the docs.

**Tech Stack:** Rust (toolchain pinned), nalgebra 0.35 static types, proptest, mkdocs.

**Spec:** `docs/superpowers/specs/2026-12-14-pointing-and-translation-design.md`

## Global Constraints

- No `unwrap`, `expect`, `panic!`, `todo!` or `[]` indexing in library code; return `ControlError`.
- Float arithmetic only on `T` and nalgebra types (clippy `arithmetic_side_effects`); no `as`.
- `no_std`; the geometric module needs `std` or `libm` (`RealField`).
- Every public item follows the AGENTS.md doc template; `cargo xtask doc-lint` passes.
- Descriptive names (`pointing`, `heading`, `time_step`), with the equation in the doc comment.
- serde derives behind `#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]`.
- The frozen `Controller` trait is used unchanged; existing public types keep their API.
- Tests and examples import `nalgebra::...` directly.

## Review Focus

1. A commanded force pointing below the horizon (descending faster than gravity): `PointingFrame`
   must still return a valid attitude (it points the axis along $v$ whatever its direction); the
   example clamps negative thrust to zero. Test: `pointing_frame_follows_a_downward_vector`.
2. A heading almost parallel to the pointing vector: `InvalidParameter`, not a huge rate. Test:
   `pointing_frame_rejects_degenerate_vectors` includes a heading 1e-12 rad off the pointing axis.
3. `f32` users: `PointingFrame` and `TranslationController` must work in `f32`. Test:
   extend `works_with_f32`.
4. Non-unit or slightly non-perpendicular mounting axes from a config file: normalized on
   construction, rejected only beyond the tolerance. Test: `pointing_frame_new_validates_axes`.
5. Large force magnitudes (1e4 N) with small derivatives: rates scale as $1/\lVert v \rVert$ and
   stay finite. Covered by the property test's ranges (`vector(1e4)` for the value).

---

### Task 1: `TranslationController`, and `PoseController` reusing it

**Files:**
- Modify: `regulate/src/geometric.rs` (new types after `PositionGains`; tests in its `mod tests`)

**Interfaces:**
- Produces:
  - `pub struct TranslationReference<T: Real + RealField> { pub position, pub velocity, pub acceleration: Vector3<T> }` with `pub fn constant(position: Vector3<T>) -> Self`; serde.
  - `pub struct TranslationState<T: Real + RealField> { pub position, pub velocity: Vector3<T> }`; serde.
  - `pub struct TranslationController<T: Real + RealField>`; `pub fn new(gains: PositionGains<T>, mass: T, gravity: Vector3<T>, limits: [OutputLimits<T>; 3]) -> Result<Self, ControlError>`; accessors `gains() -> &PositionGains<T>`, `mass() -> T`, `gravity() -> &Vector3<T>`, `limits() -> &[OutputLimits<T>; 3]`.
  - `impl Controller` with `Setpoint = TranslationReference<T>`, `Measurement = TranslationState<T>`, `Output = Vector3<T>` (world force, saturated per world axis).
  - crate-private `fn translational_force(gains, mass, gravity, reference: &TranslationReference<T>, state: &TranslationState<T>) -> Result<Vector3<T>, ControlError>` (checks finiteness, unsaturated).

- [ ] **Step 1: Write the failing tests** in `geometric::tests`:
  - `translation_error_follows_the_designed_second_order_response`: $m = 2$, $\omega_n = 2$, $\zeta = 0.7$ → $k_x = 8$, $k_v = 5.6$; gravity $(0,0,-9.81)$; point mass $m\ddot{x} = F + mg$ integrated with semi-implicit Euler at 1e-4 s from $e_0 = (1, -0.5, 2)$, $\dot{e}_0 = 0$; after 1 s compare each axis to the analytic underdamped solution $e(t) = e_0 e^{-\zeta\omega_n t}(\cos\omega_d t + \frac{\zeta}{\sqrt{1-\zeta^2}}\sin\omega_d t)$ within 1e-3 · $\lVert e_0 \rVert$.
  - `translation_saturates_per_world_axis_and_validates`: limits ±5 → force `(5, 0, 5)` for a 100 m x error (as the pose test); NaN velocity → `NonFinite`; time step 0 → `InvalidParameter`; `new` with zero mass → `InvalidParameter`, NaN gravity → `NonFinite`; accessors return what was passed; `reset()` callable.
  - `pose_force_is_the_rotated_translational_force`: for a yawed state, `PoseController` body force equals `R^T` times `TranslationController`'s world force (same gains, wide limits), within 1e-12.
- [ ] **Step 2: Run** `cargo test -p regulate --lib geometric` → fails to compile (types missing).
- [ ] **Step 3: Implement** the types, `translational_force`, and `TranslationController`; change `PoseController::update` to build a `TranslationReference`/`TranslationState` from its inputs and call `translational_force`, then rotate and saturate as now. Reword `PositionGains` docs ("The translational gains $k_x$ and $k_v$" — used by both controllers). Update `PoseController` doc's last paragraph: thrust-vectored bodies compose `TranslationController` and `PointingFrame` (link the guide section).
- [ ] **Step 4: Run** `cargo test -p regulate --lib geometric` → all pass, including the untouched pose tests.
- [ ] **Step 5: Commit** `Add TranslationController and reuse its force law in PoseController (#68)`.

### Task 2: `VectorDerivatives` and `PointingFrame`

**Files:**
- Modify: `regulate/src/geometric.rs`

**Interfaces:**
- Produces:
  - `pub struct VectorDerivatives<T: Real + RealField> { pub value, pub rate, pub acceleration: Vector3<T> }` with `pub fn constant(value: Vector3<T>) -> Self`; serde.
  - `pub struct PointingFrame<T: Real + RealField>` (holds the mounting `Matrix3<T>` $M = [c, a \times c, a]$); `pub fn new(pointing_axis: Vector3<T>, heading_axis: Vector3<T>) -> Result<Self, ControlError>`; accessors `pointing_axis() -> Vector3<T>` and `heading_axis() -> Vector3<T>` (normalized, read from $M$'s columns 3 and 1).
  - `pub fn reference(&self, pointing: &VectorDerivatives<T>, heading: &VectorDerivatives<T>) -> Result<AttitudeReference<T>, ControlError>`.
  - private `fn normalized(vector: &VectorDerivatives<T>) -> Result<VectorDerivatives<T>, ControlError>` implementing the spec's $\dot{u}$, $\ddot{u}$ rule (`InvalidParameter` on zero norm).

- [ ] **Step 1: Write the failing tests:**
  - `pointing_frame_aligns_the_axes`: pointing $+z$, heading $+x$, $v = (1, 2, 5)$, $h = (1, 0, 0)$: $R_d e_3 = \hat{v}$ (1e-14), $R_d e_1 \cdot h > 0$, $(R_d e_1) \cdot \hat{v} = 0$, $(R_d e_2) \cdot h = 0$; constant inputs give zero rate and acceleration.
  - `pointing_frame_rates_match_finite_differences`: pointing axis $(0, 1, 1)/\sqrt{2}$-ish generic and heading perpendicular to it (non-canonical mounting); $v(t) = (\cos t, \sin 2t, 3 + 0.5 t)$ and $h(t) = (\cos 0.3t, \sin 0.3t, 0.1)$ with analytic derivatives; at $t = 0.7$, with step 1e-4, $\Omega_d$ vs $\operatorname{vee}$ of the skew part of $R_d^\top (R_d(t+s) - R_d(t-s))/2s$ within 1e-6, and $\dot{\Omega}_d$ vs the central difference of $\Omega_d$ within 1e-5.
  - `pointing_frame_follows_a_downward_vector`: $v = (0.3, 0, -9)$ with pointing $+z$: $R_d e_3 = \hat{v}$, unit quaternion.
  - `pointing_frame_with_frd_axes_is_identity_at_ned_hover`: pointing $-z$, heading $+x$, $v = (0, 0, -1)$ (thrust up in NED is $-z$ world), $h = (1, 0, 0)$ → $R_d$ = identity within 1e-15.
  - `pointing_frame_new_validates_axes`: zero axis → `InvalidParameter`; NaN → `NonFinite`; axes 0.5 rad from perpendicular → `InvalidParameter`; non-unit axes (2, 3) perpendicular → `Ok`, accessors return unit vectors.
  - `pointing_frame_rejects_degenerate_vectors`: $v = 0$ → `InvalidParameter`; $h \parallel v$ → `InvalidParameter`; $h$ 1e-12 rad off $v$ → `InvalidParameter`; NaN in `heading.acceleration` → `NonFinite`.
  - In `works_with_f32`: an `f32` `PointingFrame` and `TranslationController` produce finite outputs and $R_d e_3 \approx \hat{v}$ within 1e-5.
- [ ] **Step 2: Run** `cargo test -p regulate --lib geometric` → compile failure.
- [ ] **Step 3: Implement** per the spec's math section. Tolerances (builder's calls, commented): perpendicularity $|a \cdot c| \le 10^{-6}$ after normalization; heading degeneracy $\lVert b_3 \times h \rVert \le 10^{-9} \lVert h \rVert$ (use `T::from_f64`-style conversion available on `Real`, else a const built from `T::ONE`). Build $R_d = R_c M^\top$, convert with `UnitQuaternion::from_matrix` or `from_rotation_matrix(&Rotation3::from_matrix_unchecked(...))` (the latter: $R_c$ is orthonormal by construction). Check outputs finite.
- [ ] **Step 4: Run** `cargo test -p regulate --lib geometric` → pass.
- [ ] **Step 5: Commit** `Add PointingFrame: attitude references that point a body axis (#68)`.

### Task 3: Property tests and serde

**Files:**
- Modify: `regulate/tests/geometric_properties.rs`, `regulate/tests/serde.rs`

- [ ] **Step 1: Add proptests:**
  - `translation_forces_are_finite_and_inside_the_limits` (mirrors the wrench test's ranges).
  - `pointing_references_are_finite_unit_and_aligned`: random mounting (`rotation()` applied to $e_3$, $e_1$), $v$ value in `vector(1e4)` filtered to norm > 1e-3, rates `vector(1e2)`, accelerations `vector(1e3)`, heading random filtered to $\lVert \hat{v} \times \hat{h} \rVert > 10^{-3}$; every `Ok` has finite rate and acceleration, $|\lVert q \rVert - 1| < 10^{-12}$, $\lVert R_d a - \hat{v} \rVert < 10^{-9}$.
- [ ] **Step 2:** extend the serde round-trip test with `TranslationReference`, `TranslationState`, `VectorDerivatives`.
- [ ] **Step 3: Run** `cargo test -p regulate --test geometric_properties` and `cargo test -p regulate --features serde --test serde` → pass.
- [ ] **Step 4: Commit** `Test the pointing and translation blocks over random inputs (#68)`.

### Task 4: The quadrotor example

**Files:**
- Create: `regulate/examples/quadrotor_circle.rs`
- Modify: `docs/examples.md`

- [ ] **Step 1: Write the example** per the spec (z-up, $g = (0,0,-9.81)$, $m = 1.5$ kg, $J = \operatorname{diag}(0.02, 0.02, 0.04)$, 1 kHz, circle radius 2 m, $\omega = 1$ rad/s at 3 m altitude, heading $+x$, start at the origin tilted 0.6 rad about $x$). Translation gains for $\omega_n = 2$, $\zeta = 1$; attitude gains for $\omega_n \approx 20$, $\zeta = 0.8$ on the principal inertias (scalar gains, use the larger inertia). Force limits ±40 N per axis (reference force on the circle is at most $m\sqrt{(r\omega^2)^2 + g^2} \approx 15$ N); thrust clamp $[0, 40]$ N; torque limits ±2 N·m. Integrate translation semi-implicit Euler, rotation as the geometric tests do. Mark the loop with `// --8<-- [start:loop]` / `[end:loop]`. After 10 s settling, over the last 10 s require max position error < 1e-3 m and max attitude error (angle to $R_d$) < 1e-3 rad; print both, return `Err` if exceeded.
- [ ] **Step 2: Run** `cargo run --release -p regulate --example quadrotor_circle` → prints metrics, exits 0. If bounds are not met, tune gains, not bounds (and say so in the PR).
- [ ] **Step 3:** docs/examples.md: a "Quadrotor: thrust vectoring from generic blocks" section with the plant equations, the run command and the `--8<--` loop snippet; update the intro's example count.
- [ ] **Step 4: Run** `mkdocs build --strict` → OK.
- [ ] **Step 5: Commit** `Add a quadrotor example composed from the geometric blocks (#68)`.

### Task 5: Records and docs

**Files:**
- Modify: `docs/design.md`, `docs/guide/tier3.md`, `CHANGELOG.md`, `README.md`, `docs/index.md`, `regulate/src/geometric.rs` (module doc), `regulate/src/lib.rs` if it lists module contents

- [ ] **Step 1:** design.md: decision 20 (`Pointing references and translational control` (#68, James 2026-12-14)): the split, generic blocks in `src`, the vehicle loop outside, derivatives from the caller and the flatness choice with the reviewer's stability wording; edit decision 15's "Rejected for now" bullet to point at 20; remove the Open item; add the Constraint "`regulate/src` holds generic controller families and building blocks; vehicle-specific loops live in examples, tests and the user guide (James 2026-12-14)."
- [ ] **Step 2:** tier3.md: replace the "not implemented yet" paragraph with `TranslationController`, `PointingFrame` (its math in short) and a "Composing thrust-vectored control" subsection (the wiring, the stability statement, the limits precondition, link to the example).
- [ ] **Step 3:** CHANGELOG `[Unreleased]` → `### Added` entries; README/index tier 3 wording mentions pointing references and translational control; geometric module doc lists the blocks.
- [ ] **Step 4: Run** `cargo xtask doc-lint`, `cargo test --workspace --doc`-equivalent (`cargo test -p regulate --doc`), `mkdocs build --strict` → pass.
- [ ] **Step 5: Commit** `Document pointing and translational control (#68)`.

### Task 6: Full verification and PR

- [ ] **Step 1: Run** fmt, the clippy matrix (default, no_std, no_std+alloc, no_std+libm, serde), `cargo test --workspace`, `--features serde`, rustdoc `-D warnings`, doc-lint, examples, bare-metal build, mkdocs strict → all exit 0. Coverage, qemu, api-audit run in CI.
- [ ] **Step 2:** push `claude/multirotor-pose`, open a draft PR (repo template headings) that closes #68, bind it.
