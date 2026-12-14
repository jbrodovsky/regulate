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
augmented state $[x; z]$, and runs $u = \operatorname{sat}(-K_x x - K_z z)$. The integrator holds
while any input saturates. Its weight matrix is $(N + P) \times (N + P)$; stable Rust cannot
write $N + P$ in a type, so `Lqi::new` takes that size as its own const parameter and checks it.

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
