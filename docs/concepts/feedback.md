# Feedback control

This page fixes the words and symbols the rest of the guide uses. If you have taken a first course
in control, skim it for the notation.

## The loop

A **plant** is the thing being controlled. It has a state $x$, takes an input $u$, and shows an
output $y$:

$$
\dot{x} = f(x, u), \qquad y = h(x)
$$

A **controller** picks $u$ so that $y$ follows a **setpoint** $r$. **Feedback** means that it looks
at $y$ to do so. The difference $e = r - y$ is the tracking error.

Feedback is what makes a controller robust. An open-loop command, computed from a model alone, is
wrong by as much as the model is, and does nothing about a disturbance. A feedback loop reacts to
the error whatever caused it. The price is stability: a loop that reacts too strongly, or too late,
can oscillate or diverge even when the plant on its own is stable.

What we ask of a loop:

- **Stability:** errors die out.
- **Tracking:** $y$ follows $r$, quickly and without too much overshoot.
- **Disturbance rejection:** a load or a gust does not move $y$ far, or for long.
- **Robustness:** all of this still holds when the plant is not quite the model.
- **Restraint:** the command stays within what the actuator can do, and does not amplify sensor
  noise.

These pull against each other. Most tuning is choosing where to stand between them.

## Sampling

A digital controller runs in discrete time. Once per period $\Delta t$ it samples $y_k$, computes
$u_k$ and holds it until the next sample (a **zero-order hold**). The plant keeps moving in
between, so on average the command is half a period old. That delay costs phase margin. A common
rule is to sample at least 10 to 30 times faster than the closed loop's bandwidth.

Every controller here is a discrete-time law and takes $\Delta t_k$ on every update, so nothing
assumes a fixed rate. Gains designed on a discrete model ([LQR](../controllers/lqr.md),
[pole placement](../controllers/pole-placement.md)) do belong to one period, so run those at the
period you designed for.

## Saturation

Every actuator has limits, and a controller that ignores them believes it has done something it has
not. The most common result is **windup**: an integrator keeps accumulating error while the
actuator is already at its limit, then has to unwind before the output leaves it, and the response
overshoots.

In `regulate`, saturation is part of the control law:

$$
u_k = \operatorname{sat}_{[u_{\min},\, u_{\max}]}\big( \kappa(r_k, y_k, \Delta t_k) \big)
$$

A controller that commands an actuator takes its limits when it is built, so its anti-windup can
act on them. Clamping outside the controller hides the limit from it. The
[PID page](../controllers/pid.md#example) plots the difference.

## Notation

| Symbol | Meaning |
|---|---|
| $x$, $u$, $y$ | state, input (command), output (measurement) |
| $r$, $e = r - y$ | setpoint, tracking error |
| $\Delta t$, $k$ | control period, step index |
| $u_{\min}, u_{\max}$ | actuator limits |
| $d$ | disturbance |
| $A, B, C, D$ | matrices of a linear model |
| $K$, $k_p, k_i, k_d$ | feedback gains |
| $\omega_n$, $\zeta$ | natural frequency and damping ratio of a second-order mode |
| $\tau$ | time constant of a first-order mode |
| $\operatorname{sat}$ | clamp to the limits |
