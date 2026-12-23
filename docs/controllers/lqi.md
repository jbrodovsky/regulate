# LQI

LQR with integral action: no steady-state error against a constant disturbance.

## Theory

Pure state feedback has no integrator, so a constant disturbance or a model error leaves a
steady-state offset. LQI adds one, following the internal model principle: an integral state
$z$ accumulates the output error, and LQR is designed on the augmented plant

$$
\begin{bmatrix} x \\ z \end{bmatrix}_{k+1} =
\begin{bmatrix} A & 0 \\ -C & I \end{bmatrix}
\begin{bmatrix} x \\ z \end{bmatrix}_k
+ \begin{bmatrix} B \\ 0 \end{bmatrix} u_k
+ \begin{bmatrix} 0 \\ I \end{bmatrix} y_r
$$

giving $u = -K_x x - K_z z$. If the closed loop is stable, $z$ settles, which forces
$y_r - C x \to 0$: zero steady-state error against any constant reference or disturbance. The
augmented plant is stabilizable when $(A, B)$ is and the plant has no transmission zero at
$z = 1$, which also needs at least as many inputs as tracked outputs, $M \ge P$.

## In regulate

[`linear::Lqi`](https://docs.rs/regulate/latest/regulate/linear/struct.Lqi.html) adds the integrator of the output error, $z_{k+1} = z_k + (y_r - C x_k)$, designs
LQR on the augmented state $[x; z]$, and runs $u = \operatorname{sat}(-K_x x - K_z z)$.

Anti-windup is conditional integration, as in `Pid`. With $v$ the command before saturation and $e =
y_r - C x$, integrating the error would move the command by $\Delta v = -K_z e$. A channel $j$ is
held when it is at a limit and that would push it further past it, $(v_j - u_j) \Delta v_j > 0$. If
the rows of $K_z$ for the other channels span every output, the error is integrated whole. That test
looks only at $K_z$: if the plant's free inputs cannot move the output along the error, the
integrator still winds up against the held channel. Otherwise its components along the held rows are
removed, so that no held channel moves. So it keeps working through the inputs that are still free
when only some saturate, it unwinds as soon as the error turns, and the loop always comes back from
a setpoint the plant could not reach.

`Lqi::new(plant, Q_x, Q_z, R, limits)` takes the state weight $Q_x$ ($N \times N$) and the
integrator weight $Q_z$ ($P \times P$) separately, so the cost is
$\sum_k x_k^\top Q_x x_k + z_k^\top Q_z z_k + u_k^\top R u_k$. A larger $Q_z$ removes a tracking
error faster at the price of more overshoot. The augmented Riccati equation is solved in blocks,
so no $(N + P)$-sized type appears in the API. The augmented plant must be stabilizable, which
also needs no plant zero at $z = 1$; otherwise `Lqi::new` returns `ControlError::NotConverged`.

## Example

A 1 kg cart moves 1 m while a constant 0.5 N pushes back, as on a slope
(`regulate-examples/examples/lqi.rs`). The model used for the design has no slope in it.

```rust
--8<-- "regulate-examples/examples/lqi.rs:design"
```

![Cart position and force on an unmodelled slope under LQR and LQI](../examples/figures/lqi.svg)

LQR stops 0.16 m short. Its position gain acts as a 3.1 N/m spring, and the spring has to stretch
by $0.5 / 3.1$ m to hold the slope. LQI reaches the setpoint with no overshoot, and both end up
applying the 0.5 N the slope needs.

LQI starts more slowly. Its setpoint enters only through the integrator, so there is no jump in the
command when the setpoint steps. A larger $Q_z$ speeds it up.

```sh
cargo run -p regulate-examples --example lqi
```

**Worked example:** [cart-pole](../examples/cart-pole.md), where the track tilts.
