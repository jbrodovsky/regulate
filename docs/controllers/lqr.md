# LQR

Finds the state feedback that best trades tracking error against effort, for any number of inputs.

## Theory

The linear quadratic regulator chooses the state feedback that minimizes an infinite-horizon
cost for the discrete plant $x_{k+1} = A x_k + B u_k$:

$$
J = \sum_{k=0}^{\infty} x_k^\top Q x_k + u_k^\top R u_k,
\qquad Q \succeq 0, \quad R \succ 0
$$

$Q$ penalizes state deviation and $R$ control effort; only their ratio matters, and it sets the
trade-off between a fast response and a gentle command. By dynamic programming the optimal
cost-to-go is quadratic, $V(x) = x^\top P x$. Minimizing $x^\top Q x + u^\top R u + V(A x + B u)$
over $u$ gives a linear law, $u = -K x$, with

$$
K = (R + B^\top P B)^{-1} B^\top P A, \qquad
P = Q + A^\top P A - A^\top P B (R + B^\top P B)^{-1} B^\top P A
$$

The second equation is the discrete algebraic Riccati equation (DARE). When $(A, B)$ is
stabilizable and $(Q^{1/2}, A)$ is detectable it has a unique stabilizing solution, and the
closed loop $A - B K$ has every eigenvalue inside the unit circle. Continuous-time LQR also
guarantees generous robustness margins (gain margin $[1/2, \infty)$, 60° phase margin per input);
discrete-time LQR keeps weaker guarantees, which approach those as the sample rate rises.

## In regulate

[`linear::lqr_gain(A, B, Q, R)`](https://docs.rs/regulate/latest/regulate/linear/fn.lqr_gain.html) returns that gain $K$. Underneath, `linear::solve_dare` solves the discrete
algebraic Riccati equation by the structured doubling algorithm. It fails with
`ControlError::NotConverged` when no stabilizing solution exists, typically because an unstable
mode cannot be reached by $B$.

Tuning starts from Bryson's rule: $Q_{ii} = 1 / x_{i,\max}^2$ and $R_{jj} = 1 / u_{j,\max}^2$.

[`linear::StateFeedback`](https://docs.rs/regulate/latest/regulate/linear/struct.StateFeedback.html) runs any gain as a controller,
$u = \operatorname{sat}(-K (x - x_r))$, with one `OutputLimits` per input.

That law holds $x_r$ only if the plant rests there with no input. Other setpoints need a
[reference feedforward](#reference-feedforward), or [LQI](lqi.md).

## Example

A 1 kg cart moves 1 m (`regulate-examples/examples/lqr.rs`). The model is discretized once:

```rust
--8<-- "regulate-examples/examples/lqr.rs:model"
```

The weights follow Bryson's rule. The three designs differ only in the force called acceptable:

```rust
--8<-- "regulate-examples/examples/lqr.rs:design"
```

![Cart position and force for three LQR designs with different prices on force](../examples/figures/lqr.svg)

| Acceptable force | Peak force | Settling time | Overshoot |
|---:|---:|---:|---:|
| 10 N | 9.67 N | 2.06 s | 0.0 % |
| 1 N | 0.99 N | 5.75 s | 2.8 % |
| 0.2 N | 0.20 N | 12.74 s | 3.6 % |

No poles were specified, yet every design is well damped, and the peak force lands close to the
value that was called acceptable. That is a property of this 1 m move from rest, not a promise:
the weights are a price, and only `OutputLimits` are a limit.

```sh
cargo run -p regulate-examples --example lqr
```

## Reference feedforward

A cart on a level track stays where it is left. A mass on a spring does not: holding it at 1 m takes a
constant force, and $-K (x - x_r)$ is zero there, so the loop settles short. The state and input that
hold an output setpoint $y_r$ follow from the model:

$$
\begin{bmatrix} A - I & B \\ C & D \end{bmatrix}
\begin{bmatrix} x_r \\ u_r \end{bmatrix} =
\begin{bmatrix} 0 \\ y_r \end{bmatrix},
\qquad u = \operatorname{sat}\left(u_r - K (x - x_r)\right)
$$

`DiscreteStateSpace::reference_gains` solves this once, for a plant with as many outputs as inputs, and
fails if the plant cannot hold its output at a setpoint. `StateFeedback::update_with_feedforward` adds
$u_r$ before saturation, so the command stays inside its limits
(`regulate-examples/examples/reference_feedforward.rs`):

```rust
--8<-- "regulate-examples/examples/reference_feedforward.rs:design"
```

![A mass on a spring moved 1 m with and without feedforward, and with a stiffer spring than modelled](../examples/figures/reference_feedforward.svg)

| Loop | Spring | Steady-state error |
|---|---|---:|
| Feedback only | as modelled | 0.378 m |
| With feedforward | as modelled | 0.000 m |
| With feedforward | 20% stiffer | 0.070 m |
| LQI | 20% stiffer | 0.000 m |

**Feedforward or LQI?** Feedforward acts at once and cannot destabilize the loop, but it is only as good
as the model, and it does not see disturbances. LQI finds the holding input by itself, by integrating
the error, which takes time: here it rises in 1.1 s instead of 0.5 s. Use feedforward when the model is
good and the setpoint moves, and LQI when the error has to vanish whatever its cause.

```sh
cargo run -p regulate-examples --example reference_feedforward
```

**Worked example:** [cart-pole](../examples/cart-pole.md).
