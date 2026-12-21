# Tier 3: advanced control

Tier 3 covers rigid bodies whose attitude a linear model cannot describe globally, plants that a
single linear model does not describe well, and vehicles with more actuators than controlled
axes. Everything here except `SlidingMode` needs the `std` or `libm` feature, for nalgebra's
`RealField`.

## Geometric control

The `geometric` module tracks attitude on SO(3) and pose on SE(3) directly, rather than in Euler
angles or another local chart, so the error is defined everywhere and has no singularity. The laws
follow Lee, Leok and McClamroch (CDC 2010) for a rigid body with inertia $J$,
$J \dot{\Omega} + \Omega \times J \Omega = M$.

### Theory

A rigid body's attitude lives on the rotation group SO(3), a curved three-dimensional space, not
a vector space. Every three-parameter description of it, such as Euler angles, is singular
somewhere (gimbal lock). Unit quaternions are global but cover SO(3) twice, since $q$ and $-q$
are the same attitude, so a controller acting on a quaternion error can unwind a full turn
instead of taking the short way, or chatter between the two.

Geometric control defines the error on SO(3) itself, through the attitude error function

$$
\Psi(R, R_d) = \tfrac{1}{2} \operatorname{tr}\left( I - R_d^\top R \right)
$$

which is zero only at $R = R_d$ and grows with the angle of the rotation between them. Its
gradient is the attitude error $e_R$ used by the law below. A Lyapunov function built from
$\Psi$ and the rotational kinetic energy shows exponential stability for attitude errors below
90° and exponential attractiveness below 180°. Global
stability is impossible: no continuous time-invariant feedback can globally stabilize an
attitude on SO(3) (Bhat and Bernstein, 2000), because of its topology. The best possible is
almost-global convergence, from every attitude except a set of measure zero, and that is what
this law achieves.

The translational dynamics, $m \ddot{x} = m g + F$ in the world frame, are linear, so the
translational law is a PD loop with gravity compensation and acceleration feedforward, which
makes the position error obey a linear second-order equation exactly.

### Attitude control

Conventions match `estimate`'s Lie groups, so an `estimate` attitude estimate is a valid
measurement with no conversion:

- An attitude is a nalgebra `UnitQuaternion` $R$ that maps body-frame vectors to the world frame.
- Angular velocity $\Omega$, torque $M$ and body forces are in the body frame.
- Positions, velocities and accelerations are in the world frame, in SI units.

`geometric::AttitudeController` computes the body torque from an `AttitudeReference`
$(R_d, \Omega_d, \dot{\Omega}_d)$ and a measured `AttitudeState` $(R, \Omega)$:

$$
\begin{aligned}
e_R &= \tfrac{1}{2} \left( R_d^\top R - R^\top R_d \right)^\vee, \qquad
e_\Omega = \Omega - R^\top R_d \Omega_d \\
M &= \operatorname{sat}\left( -k_R e_R - k_\Omega e_\Omega + \Omega \times J \Omega
  - J \left( \hat{\Omega} R^\top R_d \Omega_d - R^\top R_d \dot{\Omega}_d \right) \right)
\end{aligned}
$$

- **The error.** $e_R$ is smooth everywhere and equals $\operatorname{Log}(R_d^\top R)$ to first
  order. Unsaturated, the loop converges from every error below a half turn and from almost
  every attitude: only an error of exactly $\pi$ does not converge.
- **Gains.** `AttitudeGains { attitude, rate }` are $k_R$ and $k_\Omega$; any positive pair is
  stable. For a principal inertia $J_i$, $k_R \approx J_i \omega_n^2$ and
  $k_\Omega \approx 2 \zeta J_i \omega_n$ set the small-angle natural frequency and damping
  about that axis.
- **Feedforward.** The gyroscopic term $\Omega \times J \Omega$ and the reference rate and
  acceleration terms are feedforward; `AttitudeReference::constant(R_d)` holds an attitude.
- **Limits.** The torque is saturated per body axis.

### Pose and translation

`geometric::PoseController` adds a translational loop for a fully actuated body of mass $m$
(thrusters, underwater vehicles, manipulator end effectors) and returns a body-frame `Wrench`:

$$
f = \operatorname{sat}\left( R^\top \left( m (\ddot{x}_d - g) - k_x e_x - k_v e_v \right) \right),
\qquad e_x = x - x_d, \quad e_v = v - \dot{x}_d
$$

The force cancels gravity $g$ and feeds the reference acceleration forward, so each axis of the
position error obeys $m \ddot{e}_x + k_v \dot{e}_x + k_x e_x = 0$ whatever the attitude:
`PositionGains` $k_x = m \omega_n^2$, $k_v = 2 \zeta m \omega_n$ place it exactly. The torque comes
from the attitude controller it wraps.

`geometric::TranslationController` is that translational law on its own. From a
`TranslationReference` $(x_d, \dot{x}_d, \ddot{x}_d)$ and a measured `TranslationState` $(x, v)$
it returns the world-frame force, saturated per world axis:

$$
F = \operatorname{sat}\left( m (\ddot{x}_d - g) - k_x e_x - k_v e_v \right)
$$

`PoseController` computes its force with the same law before rotating it into the body frame.
The three controllers are static laws, so they keep no state and `reset` does nothing.

### Pointing references

A vehicle that pushes along one body axis, such as a multirotor, cannot choose its force
direction independently of its attitude: pointing the thrust is the attitude reference. Such a
vehicle is differentially flat (Mellinger and Kumar, 2011): its attitude, rates and angular
accelerations follow algebraically from the desired force and its derivatives, plus a heading.

`geometric::PointingFrame` builds an `AttitudeReference` that points one body axis $a$ along a
world-frame vector $v$, and turns a second body axis $c$, perpendicular to $a$, as close as it can
to a heading $h$. It is built once from the two axes, `PointingFrame::new(a, c)`, and each call to
`reference` takes $v$ and $h$ as `VectorDerivatives`: a value with its first two time
derivatives. With the pointing axis along $e_3$ and the heading axis along $e_1$:

$$
b_3 = \frac{v}{\lVert v \rVert}, \quad
b_2 = \frac{b_3 \times h}{\lVert b_3 \times h \rVert}, \quad
b_1 = b_2 \times b_3, \qquad
R_c = \begin{bmatrix} b_1 & b_2 & b_3 \end{bmatrix}
$$

and the mounting $M = [c,\ a \times c,\ a]$ carries that onto the chosen axes: $R_d = R_c M^\top$,
so $R_d a = b_3$ and $R_d c = b_1$. The body rate $\Omega_d$ and acceleration $\dot{\Omega}_d$
are differentiated exactly from $\dot{v}$, $\ddot{v}$, $\dot{h}$ and $\ddot{h}$ through the
normalizations and cross products. The choice of axes is where a frame convention comes in:
$a = +z$ for a multirotor in a $z$-up body frame, $a = -z$ in a forward-right-down one. A zero
$v$, or a heading parallel to $v$, defines no frame and returns `InvalidParameter`. Besides thrust
vectoring, it points an antenna or a camera boresight at a target.

### Composing thrust-vectored control

A body that pushes along one axis, such as a multirotor or a gimballed rocket, has no controller
type of its own. Each period, three blocks are wired together:

1. `TranslationController` gives the force $f_d$ that would drive a point mass along the
   reference.
2. `PointingFrame` points the thrust axis along $f_d$ and builds $(R_d, \Omega_d, \dot{\Omega}_d)$
   from $f_d$, its derivatives and a heading.
3. `AttitudeController` tracks that reference, and the thrust is the force along the body's
   thrust axis, $f = \operatorname{clamp}(f_d \cdot R a, 0, f_{\max})$.

The [quadrotor example](../examples.md#quadrotor-thrust-vectoring-from-generic-blocks) does this
on a circle:

```rust
--8<-- "regulate-examples/examples/quadrotor_circle.rs:loop"
```

`PointingFrame` differentiates exactly what it is given, so where the derivatives of $f_d$ come
from is the caller's choice. The example takes them from the reference alone (differential
flatness): $\dot{f}_d = m x_d^{(3)}$ and $\ddot{f}_d = m x_d^{(4)}$. That is exact feedforward on
the reference. Off it, the dropped feedback part of $\dot{f}_d$ and $\ddot{f}_d$ makes $\Omega_d$
and $\dot{\Omega}_d$ wrong by a term proportional to the tracking errors, which puts the closed
loop outside the hypotheses of Lee's theorem (exponential stability for an attitude error below
90°, almost-global exponential attractiveness below 180°; not almost-global stability). It
converges in practice when the attitude loop is much faster than the translational loop: ten
times faster in the example. Zero jerk and snap reduce it to the quasi-static case.

"Exact on the reference" has one precondition: the translational limits must not clip the
reference force $m(\ddot{x}_d - g)$, or the force no longer matches the derivatives passed in.
Choose limits above it everywhere on the path.

Keep the commanded force away from zero. The thrust direction is $f_d / \lVert f_d \rVert$, so
$\Omega_d$ and $\dot{\Omega}_d$ grow as $1 / \lVert f_d \rVert$: a force near zero (a command to
fall, or to descend faster than gravity) asks for huge rates, and an exactly zero force returns
`InvalidParameter`. Lee's law assumes the same. A positive lower limit on the translational
loop's up axis keeps $f_d$ away from zero and above the horizon: with $z$ up,
`OutputLimits::new(f_min, f_max)` as the third limit, with $f_{\min}$ below the reference
force's upward component everywhere on the path, so that it never clips the reference. The
example uses 3 N against the 14.7 N its level circle needs. The heading has a singularity of the
same kind: the rates grow as $1 / \sin\theta$, with $\theta$ the angle between the heading and
the force, and a heading within $\sqrt{\epsilon}$ of parallel returns `InvalidParameter`. A
horizontal heading stays well away from the thrust direction while the tilt stays well below
90°. In a flight loop, hold the last good reference for a period that returns an error, rather
than stopping the loop.

## Sliding mode control

### Theory

Consider a second-order plant $\ddot{y} = f(y, \dot{y}) + b u + d$ whose dynamics $f$ and
disturbance $d$ are known only to within a bound. Sliding mode control picks a surface
$s = \dot{e} + \lambda e = 0$ on which the error obeys first-order dynamics,
$e \propto e^{-\lambda t}$, that do not depend on $f$ or $d$ at all. It then makes the surface attractive by
enforcing the sliding condition

$$
\tfrac{1}{2} \frac{d}{dt} s^2 \le -\eta \lvert s \rvert, \qquad \eta > 0
$$

which reaches $s = 0$ in a finite time, at most $\lvert s(0) \rvert / \eta$, and stays there.
The law $u = u_{\text{eq}} + k \operatorname{sign}(s)$ does this, where $u_{\text{eq}}$ holds
$\dot{s} = 0$ for the nominal model and $k$ is large enough to dominate the model error. Any
uncertainty that enters through the input channel is rejected exactly once sliding (Slotine and
Li, 1991).

The discontinuous sign function switches infinitely fast in theory, and at a finite sample rate
it chatters, which wears actuators and excites unmodeled dynamics. A boundary layer replaces it
with a steep linear band, trading exact invariance for an ultimate bound
$\lvert s \rvert \le \phi$, so $\lvert e \rvert \le \phi / \lambda$ in steady state.

### In regulate

`nonlinear::SlidingMode` drives the sliding variable $s = \dot{e} + \lambda e$ (with
$e = r - y$) to zero, after which the error decays as $e^{-\lambda t}$ regardless of bounded
model error:

$$
u = \operatorname{sat}_{\text{out}}\left(u_{\text{eq}} + k \operatorname{sat}(s / \phi)\right)
$$

- $\lambda$ (`surface_slope`) sets the closed-loop speed on the surface.
- $k$ (`switching_gain`) must exceed the bound on what the model misses.
- $\phi$ (`boundary_layer`) replaces the discontinuous sign function with a linear band, which
  removes chattering at the cost of a small error band $|s| \le \phi$.
- $u_{\text{eq}}$ is an optional model-based term (`update_with_equivalent`); without it the
  switching term does all the work.

Setpoint and measurement are `nonlinear::PhaseState { value, rate }`: the rate is measured or
estimated by the caller, not differentiated inside.

## INDI

### Theory

Nonlinear dynamic inversion (NDI, or feedback linearization) cancels the dynamics of a plant
$\dot{x} = f(x) + G(x) u$ with $u = G^{-1} (\nu - f(x))$, which leaves $\dot{x} = \nu$ for a
linear outer loop to command. It needs an accurate model of $f$, which is often the hardest part
to get (aerodynamics, for example).

Incremental NDI expands the dynamics to first order about the current sample
$(x_0, u_0)$:

$$
\dot{x} \approx \dot{x}_0 + G(x_0) (u - u_0)
$$

The change in $f$ over one short sample is neglected next to the change produced by the
actuators, which holds when the actuators and the sample rate are fast compared with the
dynamics. Setting $\dot{x} = \nu$ gives the law below. The measured acceleration $\dot{x}_0$
replaces the model of $f$, so the controller is robust to model error in $f$, but it depends on a
good acceleration measurement, and on $\dot{x}_0$ and $u_0$ being synchronized (Sieberling, Chu
and Mulder, 2010; Smeur, Chu and de Croon, 2016).

### In regulate

`nonlinear::Indi` commands an increment on the measured actuator
position $u_0$ from the measured acceleration $\dot{x}_0$:

$$
u = \operatorname{sat}\left(u_0 + G^{-1} (\nu - \dot{x}_0)\right)
$$

The unmodeled dynamics are already in $\dot{x}_0$, so only the control effectiveness $G$ needs
a model. The desired acceleration $\nu$ usually comes from an outer linear loop. Filter
$\dot{x}_0$ and $u_0$ with the same filter, or the increment is biased.

## Control allocation

### Theory

A vehicle with more actuators than controlled axes, $M > N$, has many commands that produce the
same virtual command: $B u = \nu$ with $B \in \mathbb{R}^{N \times M}$ of full row rank has an
$(M - N)$-dimensional family of solutions. Without limits, the minimum-norm one is the
Moore-Penrose pseudo-inverse, $u = B^{+} \nu = B^\top (B B^\top)^{-1} \nu$. Actuator limits
bound $u$ to a box, whose image under $B$ is the attainable set, a polytope. A $\nu$ inside it
can be met within the limits, though the pseudo-inverse may still pick a $u$ outside them; a
$\nu$ outside it cannot be met at all, and the allocator has to decide which axes to give up.
Posed as a constrained least-squares problem, both cases are solved exactly by an active-set
method (Härkegård, 2002).

### In regulate

The `allocation` module maps a virtual command $\nu$ (forces and
moments) to $M$ actuators through the effectiveness $B$, with $B u = \nu$ and per-actuator
limits:

| Function | Handles limits | Cost | When $\nu$ is unattainable |
|---|---|---|---|
| `pseudo_inverse` | no | lowest | n/a |
| `redistributed_pseudo_inverse` | clamps and re-solves | low | clamped best effort |
| `weighted_least_squares` | exactly (active set) | highest | trades axes by $W_\nu$ |

Weighted least squares solves

$$
\min_{u_{\min} \le u \le u_{\max}} \lVert W_u (u - u_p) \rVert^2 + \gamma \lVert W_\nu (B u - \nu) \rVert^2
$$

with a large $\gamma$ so meeting $\nu$ dominates, and $u_p$ a preferred (trim) command. See
[benchmarks](../benchmarks.md) for what each costs per step.
