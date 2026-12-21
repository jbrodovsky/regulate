# Tier 2: model-based design

Tier 2 designs controllers from a linear model. It uses nalgebra with static sizes
(`SMatrix<T, R, C>`, re-exported as `regulate::nalgebra`): $N$ states, $M$ inputs and $P$
outputs are const generics, so shapes are checked at compile time and nothing allocates. It
needs the `std` or `libm` feature.

## Models

A state-space model describes a plant by $N$ first-order equations instead of one high-order
transfer function, so multi-input, multi-output plants and internal states are handled the same
way as single-loop ones. A digital controller holds its command constant between samples (a
zero-order hold), so over one period the plant sees a constant input, and integrating the linear
ODE over that period gives the discrete model exactly at the sample instants: it is not an
approximation.

`linear::ContinuousStateSpace` holds $\dot{x} = A x + B u$, $y = C x + D u$.
`discretize(time_step)` returns a `linear::DiscreteStateSpace` by zero-order hold, the exact
discretization for a digital controller driving a continuous plant:

$$
A_d = e^{A \Delta t}, \qquad B_d = \int_0^{\Delta t} e^{A \tau} d\tau \, B
$$

The discrete model's `next_state` and `output` simulate it, which is how the tests close the
loop.

## LQR

### Theory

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

### In regulate

`linear::lqr_gain(A, B, Q, R)` returns that gain $K$. Underneath, `linear::solve_dare` solves the discrete
algebraic Riccati equation by the structured doubling algorithm. It fails with
`ControlError::NotConverged` when no stabilizing solution exists, typically because an unstable
mode cannot be reached by $B$.

Tuning starts from Bryson's rule: $Q_{ii} = 1 / x_{i,\max}^2$ and $R_{jj} = 1 / u_{j,\max}^2$.

`linear::StateFeedback` runs any gain as a controller,
$u = \operatorname{sat}(-K (x - x_r))$, with one `OutputLimits` per input.

## LQI

### Theory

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

### In regulate

`linear::Lqi` adds the integrator of the output error, $z_{k+1} = z_k + (y_r - C x_k)$, designs
LQR on the augmented state $[x; z]$, and runs $u = \operatorname{sat}(-K_x x - K_z z)$.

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

### Theory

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

### In regulate

`linear::ackermann_gain(A, b, poles)` places the poles of a single-input plant exactly, by
Ackermann's formula. Complex poles must come in conjugate pairs. It is ill-conditioned for large
$N$ or nearly uncontrollable plants; prefer LQR there.

## Estimation

For a linear plant with Gaussian noise, the separation principle says the optimal output
feedback is the LQR gain applied to the Kalman filter's estimate, and the closed-loop
eigenvalues are those of the regulator together with those of the estimator, so each is designed
on its own. That combination is LQG. Unlike LQR, LQG has no guaranteed robustness margins (Doyle,
1978), so check the margins of the composed loop.

Controllers take the state as their measurement. When the state is not measured, run an
estimator and pass its estimate: the separation principle makes LQR on a Kalman filter's mean an
LQG controller. regulate deliberately has no estimator type and no dependency on
[`estimate`](https://github.com/jbrodovsky/estimate): pass its state estimate (or any other
estimator's) as the measurement (design.md decision 19).
