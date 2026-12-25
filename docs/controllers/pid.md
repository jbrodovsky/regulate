# PID

The controller to try first. It needs no model of the plant, only three gains.

## Theory

A PID controller builds its command from the tracking error $e(t) = r(t) - y(t)$ in three ways:
in proportion to the error now, to its accumulated past, and to its rate of change, which
predicts where it is heading:

$$
u(t) = k_p e(t) + k_i \int_0^t e(\tau) \, d\tau + k_d \dot{e}(t), \qquad
C(s) = k_p + \frac{k_i}{s} + k_d s
$$

- **Proportional.** On its own it leaves a steady-state error against a constant load, because
  some error is needed to produce the steady command that holds the load.
- **Integral.** Its pole at $s = 0$ is a model of a constant signal, so a stable loop drives the
  error to zero against any constant setpoint or disturbance (the internal model principle). It
  costs phase, and with it overshoot.
- **Derivative.** It adds damping by opposing fast changes. A pure differentiator has unbounded
  gain at high frequency and amplifies sensor noise, so it is low-pass filtered in practice:
  $k_d s / (T_f s + 1)$.

Two practical problems shape every real implementation. A setpoint step makes $\dot{e}$ an
impulse, the "derivative kick"; differentiating $-y$ instead of $e$ gives the same damping
without it. And while the actuator saturates the loop is effectively open, but the integrator
keeps accumulating error. This is windup: once the error changes sign, the integrator has to
unwind before the output leaves the limit, and the response overshoots. Anti-windup stops or
bleeds the integrator while the output is saturated.

## In regulate

[`pid::Pid`](https://docs.rs/regulate/latest/regulate/pid/struct.Pid.html) discretizes that law, acting on the tracking error $e_k = r_k - y_k$:

$$
\begin{aligned}
I_k &= I_{k-1} + k_i e_k \Delta t_k \\
D_k &= \frac{T_f D_{k-1} + (y_k - y_{k-1})}{T_f + \Delta t_k} \\
v_k &= k_p e_k + I_k - k_d D_k \\
u_k &= \operatorname{clamp}\left(
    \operatorname{clamp}(v_k,\ u_{k-1} - R \Delta t_k,\ u_{k-1} + R \Delta t_k),
    \ u_{\min},\ u_{\max}\right)
\end{aligned}
$$

- **Gains.** `Gains::parallel(k_p, k_i, k_d)`, or `Gains::ideal(K, T_i, T_d)` with
  $k_p = K$, $k_i = K / T_i$ and $k_d = K T_d$. Both store the parallel gains.
- **Derivative on measurement.** The derivative acts on $y$, not on $e$, so a setpoint step
  does not kick the output. $D_k$ is the backward-Euler discretization of the low-pass filter
  $T_f \dot{D} + D = \dot{y}$, set with `PidBuilder::derivative_filter`. $T_f = 0$ gives the raw
  finite difference.
- **Output limits.** `Pid::new` requires `OutputLimits`, because an unlimited command is not
  something an actuator can execute. Put the actuator's real limit here rather than clamping
  afterwards: a limit outside the controller winds the integrator up (the [example](#example) shows
  the difference).
- **Anti-windup.** When $u_k \ne v_k$ the output is saturated. `AntiWindup::Clamping`, the
  default, lets the integrator advance only as far as takes the command to the limit whenever
  integrating would push further into it, $k_i e_k (v_k - u_k) > 0$, and holds $I_k = I_{k-1}$
  once the command is there. `AntiWindup::BackCalculation { tracking_time }` instead bleeds the
  integrator toward the saturated output with time constant $T_t$:

    $$
    I_k \leftarrow I_k + \frac{\Delta t_k}{T_t + \Delta t_k} (u_k - v_k)
    $$

    With $k_i = 0$ (P or PD) there is nothing to unwind, and $I_k$ is held.

- **Rate limit.** `PidBuilder::rate_limit(R)` bounds $\lvert u_k - u_{k-1} \rvert \le R \Delta t_k$.
  The first update after construction or a reset has no previous command, so only the output
  limits apply to it, and its derivative term is zero.
- **Bumpless changes.** The integrator accumulates $k_i e \Delta t$ rather than $e \Delta t$, so
  `Pid::set_gains` can change $k_i$ on the fly without bumping the output. `Pid::track`
  back-solves the integrator while something else drives the actuator (an operator, a fallback
  controller), so that the law would have produced the applied command:

    $$
    I_k = \operatorname{clamp}(u_{\text{applied}},\ u_{\min},\ u_{\max}) - (k_p e_k - k_d D_k)
    $$

    Switching back to automatic then continues from the applied command.

Simple loops use `Pid::new(gains, limits)`. The filter, rate limit and anti-windup scheme go
through `Pid::builder(gains, limits)`, which validates them together.

## Example

A 1 kg mass on a spring, with a damper, is moved 1 m
(`regulate-examples/examples/pid.rs`). Holding it there takes 4 N against the spring.

```rust
--8<-- "regulate-examples/examples/pid.rs:controllers"
```

Each controller runs in the same loop:

```rust
--8<-- "regulate-examples/examples/pid.rs:step"
```

![Position and force of a mass on a spring under P, PI and PID control](../examples/figures/pid.svg)

- **P** settles at 0.67 m. The spring needs a steady force, and a proportional law only gives one
  if some error is left to produce it: $k / (k + k_p) = 4 / 12$ of the setpoint.
- **PI** removes the error. The integrator's phase lag costs damping, so it rings for longer.
- **PID** can use far more gain, because the derivative adds the damping back. It settles in 2.6 s
  instead of 5.9 s.

| Controller | Rise time | Overshoot | Settling time | Steady-state error |
|---|---:|---:|---:|---:|
| P | 377 ms | 38.9 % | 3.94 s | 0.333 m |
| PI | 453 ms | 24.9 % | 5.91 s | 0.001 m |
| PID | 492 ms | 15.8 % | 2.65 s | 0.000 m |

Overshoot is relative to the final value, which for P is 0.67 m.

### Where the limit goes

Now the actuator gives at most 6 N. The same PID runs with that limit inside the controller, and
with the limit applied outside, where the controller does not know about it:

```rust
--8<-- "regulate-examples/examples/pid.rs:windup"
```

![Position and force with the actuator limit inside and outside the controller](../examples/figures/pid_windup.svg)

Outside, the integrator winds up while the force is held at 6 N, and the mass overshoots by 27%.
Inside, anti-windup stops the integrator, and the overshoot is 6.5%.

```sh
cargo run -p regulate-examples --example pid
```

**Worked examples:** [DC motor](../examples/dc-motor.md), with bumpless transfer and firmware;
[furnace](../examples/furnace.md), with feedforward, a schedule and one-sided limits.
