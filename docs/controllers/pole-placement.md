# Pole placement

Chooses the closed loop's poles directly, for a plant with one input.

## Theory

Under state feedback $u = -K x$ the closed loop is $x_{k+1} = (A - b K) x_k$. If $(A, b)$ is
controllable, its eigenvalues can be placed anywhere (in conjugate pairs) by choosing $K$.
Ackermann's formula gives the gain for a desired characteristic polynomial $\phi(z)$:

$$
K = \begin{bmatrix} 0 & \cdots & 0 & 1 \end{bmatrix} \mathcal{C}^{-1} \phi(A), \qquad
\mathcal{C} = \begin{bmatrix} b & A b & \cdots & A^{N-1} b \end{bmatrix}
$$

Discrete poles lie inside the unit circle for stability. A continuous specification maps over
by $z = e^{s \Delta t}$: a pole pair with damping $\zeta$ and natural frequency $\omega_n$ sits at
$s = -\zeta \omega_n \pm j \omega_n \sqrt{1 - \zeta^2}$. All poles at $z = 0$ give deadbeat
control, which settles in $N$ steps at the cost of large commands. Unlike LQR, the method says
nothing about how much control effort the poles cost, and inverting $\mathcal{C}$ is
ill-conditioned when the plant is nearly uncontrollable.

## In regulate

[`linear::ackermann_gain(A, b, poles)`](https://docs.rs/regulate/latest/regulate/linear/fn.ackermann_gain.html) places the poles of a single-input plant exactly, by
Ackermann's formula. Complex poles must come in conjugate pairs. It is ill-conditioned for large
$N$ or nearly uncontrollable plants; prefer [LQR](lqr.md) there.

Run the gain with [`linear::StateFeedback`](https://docs.rs/regulate/latest/regulate/linear/struct.StateFeedback.html),
which computes $u = \operatorname{sat}(-K (x - x_r))$. Its setpoint is a state $x_r$, and it
holds that state exactly only if $x_r$ is an equilibrium, one the plant stays at with zero input
([issue #74](https://github.com/jbrodovsky/regulate/issues/74)). For other setpoints use
[LQI](lqi.md).

## Example

A 1 kg cart moves 1 m (`regulate-examples/examples/pole_placement.rs`). The specification is a
natural frequency and a damping ratio of 0.7, mapped to a discrete pole pair:

```rust
--8<-- "regulate-examples/examples/pole_placement.rs:poles"
```

The gain places them, and the loop runs on the measured state:

```rust
--8<-- "regulate-examples/examples/pole_placement.rs:design"
```

![Cart position and force with closed-loop poles at 1, 2 and 4 rad/s](../examples/figures/pole_placement.svg)

| $\omega_n$ | Settling time | Overshoot | Peak force |
|---:|---:|---:|---:|
| 1 rad/s | 6.05 s | 4.7 % | 0.99 N |
| 2 rad/s | 2.99 s | 4.6 % | 3.94 N |
| 4 rad/s | 1.50 s | 4.6 % | 15.56 N |

The response is the one specified: a damping ratio of 0.7 means 4.6% overshoot at any speed. The
method does not mention the price. Each doubling of the frequency halves the settling time and
takes four times the force, which grows as $\omega_n^2$. LQR puts that price into the design.

```sh
cargo run -p regulate-examples --example pole_placement
```

**Worked example:** [cart-pole](../examples/cart-pole.md), pole placement against LQR on an unstable
plant.
