# Pointing references

Builds the attitude, rate and acceleration that point one body axis along a moving direction.

## Theory

A vehicle that pushes along one body axis, such as a multirotor, cannot choose its force
direction independently of its attitude: pointing the thrust is the attitude reference. Such a
vehicle is differentially flat (Mellinger and Kumar, 2011): its attitude, rates and angular
accelerations follow algebraically from the desired force and its derivatives, plus a heading.

The same construction points an antenna or a camera at a target. One body axis goes along the line
of sight, and the rotation left over about that axis is fixed by a second direction, such as "keep
the camera upright".

## In regulate

[`geometric::PointingFrame`](https://docs.rs/regulate/latest/regulate/geometric/struct.PointingFrame.html) builds an `AttitudeReference` that points one body axis $a$ along a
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
$v$, or a heading parallel to $v$, defines no frame and returns `InvalidParameter`.

## Composing thrust-vectored control

A body that pushes along one axis, such as a multirotor or a gimballed rocket, has no controller
type of its own. Each period, three blocks are wired together:

1. `TranslationController` gives the force $f_d$ that would drive a point mass along the
   reference.
2. `PointingFrame` points the thrust axis along $f_d$ and builds $(R_d, \Omega_d, \dot{\Omega}_d)$
   from $f_d$, its derivatives and a heading.
3. `AttitudeController` tracks that reference, and the thrust is the force along the body's
   thrust axis, $f = \operatorname{clamp}(f_d \cdot R a, 0, f_{\max})$.

The [quadrotor example](../examples/quadrotor.md) does this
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

## Example

A camera follows a target that drives past at 10 m/s, 10 m away
(`regulate-examples/examples/pointing.rs`). The frame says which way the camera looks and which way
is up:

```rust
--8<-- "regulate-examples/examples/pointing.rs:frame"
```

Each period the line of sight, with or without its derivatives, becomes an attitude reference:

```rust
--8<-- "regulate-examples/examples/pointing.rs:loop"
```

![Pointing error with and without the derivatives of the line of sight](../examples/figures/pointing.svg)

The controller and its gains are the same in both runs. Given the direction alone, the camera
trails by up to 11°, most when the target is closest and the line of sight turns fastest. Given the
target's velocity as well, the reference has the right rate and acceleration, and the error stays
below 0.01°.

A real target's velocity is estimated, not known. The feedforward is then as good as that estimate.

```sh
cargo run -p regulate-examples --example pointing
```

**Worked example:** [quadrotor](../examples/quadrotor.md), which points its thrust.
