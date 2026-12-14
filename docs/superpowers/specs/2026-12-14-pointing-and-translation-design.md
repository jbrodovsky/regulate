# Pointing references and translational control (issue #68)

## Intent

Make thrust-vectored pose tracking (a multirotor, a gimballed rocket: anything that can push only
along one body axis) possible with regulate, without putting a vehicle-specific controller in the
library. The maintainer's rule (2026-12-14): `regulate/src` holds generic controller families and
building blocks only; a loop for a specific vehicle is composed from them in an example, a test
and the user guide.

Lee, Leok and McClamroch's underactuated SE(3) law (CDC 2010) splits into two generic blocks and
some vehicle wiring:

1. **A translational force law** (generic): the world-frame force that drives a mass along a
   position reference. It is already inside `PoseController`; it becomes its own controller.
2. **A pointing reference** (generic): an attitude reference that points a chosen body axis along
   a world-frame vector, with a chosen second body axis as close as possible to a heading, plus the
   reference's body rate and angular acceleration from the vectors' time derivatives. It serves
   thrust vectoring, antenna or camera boresight pointing, and any "point this axis there" task.
3. **The vehicle wiring** (specific, lives outside `src`): force from (1) sets the pointing
   direction for (2), `AttitudeController` tracks (2), and the thrust is the force projected on the
   thrust axis.

## Goals

- `geometric::TranslationController`: a `Controller` returning a saturated world-frame force.
- `geometric::PointingFrame`: builds an `AttitudeReference` from a pointing vector and a heading,
  each with first and second time derivatives.
- `PoseController` reuses the translational law internally. Its public API and behavior are
  unchanged (its tests pass untouched).
- `regulate/examples/quadrotor_circle.rs`: a quadrotor tracking a circle, composed from the blocks,
  run by the CI `examples` job, exiting non-zero if tracking leaves its bounds. A section in
  docs/examples.md and in the tier 3 guide.
- Close #68 and the v0.6 milestone; release 0.6.0 by the usual workflow.

## Non-goals

- No multirotor, rocket or "thrust vector" controller type in `src`.
- No thrust allocation to individual rotors (the `allocation` module already covers mixing).
- No change to the frozen `Controller` trait or to existing public types.
- No exact (Lee-style, model-differentiated) reference derivatives; see the decision below.

## Anti-goals

- A block that silently returns a wrong or non-orthonormal attitude near a singularity. Degenerate
  inputs are errors.
- Hard-coding a frame convention (z-up, NED, FLU, FRD). Gravity is already an arbitrary world
  vector; which body axis points is a parameter.
- Any panic, allocation or call-site `#[allow]` (AGENTS.md).

## Approaches considered

1. **One generic pointing block; the outer force law written inline in the example.** Smallest
   library change; the example uses `linear::StateFeedback` for the position PD.
2. **The pointing block plus a named translational force controller, which `PoseController` then
   reuses internally.** Chosen by the maintainer: the outer loop gets a name and a tested home,
   and the force law exists once instead of in `PoseController` and every example.
3. **A bundled thrust-vector controller.** Rejected by the maintainer: vehicle-specific.
4. **Everything in the example.** Rejected: the pointing derivatives are generic, error-prone math
   that deserves tested library code.

## Decided

### Reference derivatives come from the caller (option 1, maintainer's pick)

`PointingFrame` takes the pointing vector $v$ and the heading $h$ each with first and second time
derivatives, and differentiates exactly what it is given. It does not know where they came from.

In the quadrotor example, the pointing vector is the full commanded force $f_d$ (feedforward plus
feedback), and its derivatives come from the reference trajectory only (differential flatness):
$\dot{v} = m\, x_d^{(3)}$, $\ddot{v} = m\, x_d^{(4)}$. This is exact feedforward on the
reference. Off it, the dropped feedback part of $\dot{f}_d, \ddot{f}_d$ makes $\Omega_d,
\dot{\Omega}_d$ wrong by a term proportional to the tracking errors, which puts the closed loop
outside the hypotheses of Lee's theorem (exponential stability for an attitude error below 90°,
almost-global exponential attractiveness below 180°; not almost-global stability). It converges in
practice when the attitude loop is much faster than the translational loop. Zero jerk and snap
reduce it to the quasi-static case. The guide states this in those words.

"Exact on the reference" needs `TranslationController`'s limits not to clip the reference force
$m(\ddot{x}_d - g)$: clipped, the value no longer matches the derivatives passed in. The guide says
so, and the example picks limits above the reference force everywhere on its path.

### `TranslationController`

For a mass $m$ with $m \ddot{x} = F + m g$ (world frame, $g$ the gravitational acceleration):

```math
e_x = x - x_d, \quad e_v = v - \dot{x}_d, \qquad
F = \operatorname{sat}\left( m (\ddot{x}_d - g) - k_x e_x - k_v e_v \right)
```

- `TranslationController::new(gains: PositionGains<T>, mass: T, gravity: Vector3<T>,
  limits: [OutputLimits<T>; 3]) -> Result<Self, ControlError>`; limits per world axis. Same
  validation as `PoseController::new` (positive finite gains and mass, finite gravity).
- `Controller` with `Setpoint = TranslationReference<T>` (`position`, `velocity`, `acceleration`,
  and `TranslationReference::constant(position)`), `Measurement = TranslationState<T>`
  (`position`, `velocity`), `Output = Vector3<T>` (world-frame force, N). Static law: `reset` does
  nothing.
- Accessors `gains()`, `mass()`, `gravity()`, `limits()`.
- `PoseController` computes its world force with the same (crate-private, unsaturated) function,
  then rotates and saturates per body axis exactly as today. `PositionGains` docs drop the
  "of a `PoseController`" wording.
- serde derives on `TranslationReference` and `TranslationState`.

### `PointingFrame`

Constructed once from the two body axes it controls:

- `PointingFrame::new(pointing_axis: Vector3<T>, heading_axis: Vector3<T>) -> Result<Self,
  ControlError>`: body-frame vectors, normalized on construction. `InvalidParameter` if either is
  zero or they are not perpendicular (to a relative tolerance like `check_symmetric`'s); `NonFinite`
  on NaN or infinity. Store the constant mounting rotation $M = [c,\ a \times c,\ a]$ (columns),
  with $a$ the pointing axis and $c$ the heading axis, so $M e_3 = a$, $M e_1 = c$.
- `PointingFrame::reference(&self, pointing: &VectorDerivatives<T>, heading:
  &VectorDerivatives<T>) -> Result<AttitudeReference<T>, ControlError>`.
- `VectorDerivatives<T> { value, rate, acceleration }`: a world-frame vector and its first two time
  derivatives (public fields, plain data, serde), with `VectorDerivatives::constant(value)`.

The math. Normalizing a vector $w$ with $n = \lVert w \rVert$, $u = w / n$:

```math
\dot{u} = \frac{\dot{w} - u (u \cdot \dot{w})}{n}, \qquad
\ddot{u} = \frac{\ddot{w} - u (u \cdot \ddot{w}) - 2 (u \cdot \dot{w}) \dot{u}}{n}
  - u \lVert \dot{u} \rVert^2
```

Then, with the canonical frame (pointing along $e_3$, heading toward $e_1$):

```math
b_3 = \frac{v}{\lVert v \rVert}, \quad b_2 = \frac{b_3 \times h}{\lVert b_3 \times h \rVert}, \quad
b_1 = b_2 \times b_3, \qquad R_c = \begin{bmatrix} b_1 & b_2 & b_3 \end{bmatrix}
```

$\dot{b}_3, \ddot{b}_3$ from the normalization rule on $v$; $w = b_3 \times h$ has
$\dot{w} = \dot{b}_3 \times h + b_3 \times \dot{h}$ and
$\ddot{w} = \ddot{b}_3 \times h + 2 \dot{b}_3 \times \dot{h} + b_3 \times \ddot{h}$, normalized the
same way for $b_2$; $\dot{b}_1 = \dot{b}_2 \times b_3 + b_2 \times \dot{b}_3$ and
$\ddot{b}_1 = \ddot{b}_2 \times b_3 + 2 \dot{b}_2 \times \dot{b}_3 + b_2 \times \ddot{b}_3$. The
canonical body rate and acceleration are

```math
\hat{\Omega}_c = R_c^\top \dot{R}_c, \qquad
\hat{\dot{\Omega}}_c = R_c^\top \ddot{R}_c - \hat{\Omega}_c^2,
```

taken as the vee of the skew-symmetric part of $R_c^\top \dot{R}_c$ and of $R_c^\top \ddot{R}_c$
($\hat{\Omega}_c^2$ is symmetric). With the mounting, $R_d = R_c M^\top$, $\Omega_d = M \Omega_c$,
$\dot{\Omega}_d = M \dot{\Omega}_c$, so $R_d a = b_3$ and $R_d c = b_1$. The result is
`AttitudeReference { attitude: R_d as a UnitQuaternion, angular_velocity: Ω_d,
angular_acceleration: Ω̇_d }`, in the conventions of decision 15 (body-frame rates).

Errors: `NonFinite` for a NaN or infinite input or output; `InvalidParameter` when
$\lVert v \rVert$ is zero (pointing vector vanishes) or $\lVert b_3 \times h \rVert$ is zero or
below a small relative tolerance of $\lVert h \rVert$ (heading parallel to the pointing
direction). An overflowing tiny $\lVert v \rVert$ is caught by the `NonFinite` output check.
*(Builder's call: reject only an exact zero for $v$; the tolerance on the heading guards the
$1/\lVert b_3 \times h \rVert$ blow-up.)*

serde derives on `VectorDerivatives`; not on `PointingFrame`, which is built once from constants
(adding it later is not breaking). *(Builder's call.)*

### The quadrotor example (`regulate/examples/quadrotor_circle.rs`)

- Plant: $m \ddot{x} = f R e_3 + m g$, $J \dot{\Omega} + \Omega \times J \Omega = M$, $\dot{R} = R
  \hat{\Omega}$, integrated at 1 kHz; z-up world, $g = (0, 0, -9.81)$, thrust along body $+z$.
- Reference: a horizontal circle at constant altitude with analytic position through snap; heading
  fixed (constant world $x$), so heading derivatives are zero.
- Loop per step: `TranslationController` gives $f_d$; `PointingFrame` (pointing $+z$, heading $+x$)
  builds the attitude reference from `VectorDerivatives { value: f_d, rate: m x_d^(3),
  acceleration: m x_d^(4) }` and the heading; `AttitudeController` gives the torque; thrust
  $f = \operatorname{clamp}(f_d \cdot R e_3, 0, f_{\max})$.
- Start offset in position and tilted by less than 90° (inside Lee's region); after a settling window, check position and attitude
  tracking errors against stated bounds and exit non-zero if exceeded. Print the metrics.
- The example is a doc implementation: docs/examples.md gets a section that includes the loop by
  snippet, as the DC motor examples do; the tier 3 guide gets a "Composing thrust-vectored control"
  section.

### Records

- design.md: decision 20 records the split (the two blocks, the composition outside `src`, the
  flatness choice for the example), and the "Thrust-vectored pose control" Open item is removed.
  The maintainer's rule goes into design.md's Constraints: `src` holds generic families and
  building blocks; vehicle-specific loops live in examples, tests and the guide.
- CHANGELOG `[Unreleased]` Added; README roadmap row for geometric control mentions pointing
  references and translational control.

## Verification

- `PointingFrame`: $R_d a = \hat{v}$ and $R_d c$ in the plane of $\hat{v}$ and $h$ with positive
  heading component; $\Omega_d$ and $\dot{\Omega}_d$ match central finite differences of $R_d$
  along a smooth analytic path (to a tolerance set by the step); a $-z$ pointing axis (FRD) case;
  each error case. Property test: for random finite non-degenerate inputs, outputs are finite,
  the quaternion is unit and $R_d a = \hat{v}$.
- `TranslationController`: each axis of a simulated point mass follows
  $m \ddot{e} + k_v \dot{e} + k_x e = 0$ (compare against the analytic solution); saturation per
  world axis; error cases; the existing `PoseController` tests unchanged and passing.
- Quadrotor example: converges from the offset, tilted start and tracks the circle within its
  bounds, in CI.
- `just ci` (coverage at 90% included in CI), doc-lint template on every new public item.

## Left to the builder

- Exact tolerances (relative degeneracy threshold, finite-difference step and bounds, example
  tracking bounds and gains), chosen and justified in comments.
- Whether `TranslationController` also gets a property test file or joins
  `tests/geometric_properties.rs` (prefer joining).
- Internal helper names and where in geometric.rs the new items sit.
