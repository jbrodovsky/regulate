# Tier 2: model-based design

Tier 2 designs controllers from a linear model. It uses nalgebra with static sizes
(`SMatrix<T, R, C>`, re-exported as `regulate::nalgebra`): $N$ states, $M$ inputs and $P$
outputs are const generics, so shapes are checked at compile time and nothing allocates. It
needs the `std` or `libm` feature.

## Models

`linear::ContinuousStateSpace` holds $\dot{x} = A x + B u$, $y = C x + D u$.
`discretize(time_step)` returns a `linear::DiscreteStateSpace` by zero-order hold, the exact
discretization for a digital controller driving a continuous plant:

$$
A_d = e^{A \Delta t}, \qquad B_d = \int_0^{\Delta t} e^{A \tau} d\tau \, B
$$

The discrete model's `next_state` and `output` simulate it, which is how the tests close the
loop.

## LQR

`linear::lqr_gain(A, B, Q, R)` returns the gain $K$ for $u = -K x$ that minimizes
$\sum_k x_k^\top Q x_k + u_k^\top R u_k$. Underneath, `linear::solve_dare` solves the discrete
algebraic Riccati equation by the structured doubling algorithm. It fails with
`ControlError::NotConverged` when no stabilizing solution exists, typically because an unstable
mode cannot be reached by $B$.

Tuning starts from Bryson's rule: $Q_{ii} = 1 / x_{i,\max}^2$ and $R_{jj} = 1 / u_{j,\max}^2$.

`linear::StateFeedback` runs any gain as a controller,
$u = \operatorname{sat}(-K (x - x_r))$, with one `OutputLimits` per input.

## LQI

Pure state feedback leaves a steady-state error under constant disturbances. `linear::Lqi`
adds an integrator of the output error, $z_{k+1} = z_k + (y_r - C x_k)$, designs LQR on the
augmented state $[x; z]$, and runs $u = \operatorname{sat}(-K_x x - K_z z)$.

Anti-windup is conditional integration, as in `Pid`. With $v$ the command before saturation and
$e = y_r - C x$, integrating the error would move the command by $\Delta v = -K_z e$. The
integrator holds only when no input can follow that: every channel $j$ the step would move is at
a limit and would be pushed further past it, $(v_j - u_j) \Delta v_j > 0$. It integrates
otherwise. So it keeps working through the inputs that are still free when only some saturate, it
unwinds as soon as the error turns, and the loop always comes back from a setpoint the plant
could not reach.

`Lqi::new(plant, Q_x, Q_z, R, limits)` takes the state weight $Q_x$ ($N \times N$) and the
integrator weight $Q_z$ ($P \times P$) separately, so the cost is
$\sum_k x_k^\top Q_x x_k + z_k^\top Q_z z_k + u_k^\top R u_k$. A larger $Q_z$ removes a tracking
error faster at the price of more overshoot. The augmented Riccati equation is solved in blocks,
so no $(N + P)$-sized type appears in the API. The augmented plant must be stabilizable, which
also needs no plant zero at $z = 1$; otherwise `Lqi::new` returns `ControlError::NotConverged`.

## Pole placement

`linear::ackermann_gain(A, b, poles)` places the poles of a single-input plant exactly, by
Ackermann's formula. Complex poles must come in conjugate pairs. It is ill-conditioned for large
$N$ or nearly uncontrollable plants; prefer LQR there.

## Estimation

Controllers take the state as their measurement. When the state is not measured, run an
estimator and pass its estimate: the separation principle makes LQR on a Kalman filter's mean an
LQG controller. regulate deliberately has no estimator type and no dependency on
[`estimate`](https://github.com/jbrodovsky/estimate): pass its state estimate (or any other
estimator's) as the measurement (design.md decision 19).
