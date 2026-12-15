# Tier 1: PID and loop structures

Tier 1 is everything a single-loop or cascaded SISO controller needs: a PID loop, feedforward,
gain scheduling, cascades and classical compensators. None of it uses matrices, an allocator or
a feature flag, so it runs on `no_std` with plain `f32` or `f64` (anything that implements
`Real`). The compensators are the one exception: their prewarp needs $\tan$, so they need the
`std` or `libm` feature.

Every block follows the same contract:

- It is discrete-time and takes the time step $\Delta t$, in seconds, on every call. A loop with
  jitter passes the measured period, and nothing assumes a fixed rate.
- It returns `Result<_, ControlError>`. A NaN, an infinity or a non-positive time step is an
  error, never a command.
- On error its state is unchanged, so the caller can skip a bad sample and carry on.
- Commands to actuators are saturated inside the law, so anti-windup knows about the limit.

Controllers implement the `Controller` trait: `update(setpoint, measurement, time_step)` returns
the command, and `reset` returns the controller to its initial state. Blocks compose by plain
function calls; there is no runtime graph and no dynamic dispatch. The
[examples](../examples.md) close these loops around a simulated DC motor.

## PID

### Theory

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

### In regulate

`pid::Pid` discretizes that law, acting on the tracking error $e_k = r_k - y_k$:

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
  afterwards: a limit outside the controller winds the integrator up (the speed example
  measures the difference).
- **Anti-windup.** When $u_k \ne v_k$ the output is saturated. `AntiWindup::Clamping`, the
  default, holds $I_k = I_{k-1}$ whenever integrating would push further into the limit,
  $k_i e_k (v_k - u_k) > 0$. `AntiWindup::BackCalculation { tracking_time }` instead bleeds the
  integrator toward the saturated output with time constant $T_t$:

    $$
    I_k \leftarrow I_k + \frac{\Delta t_k}{T_t + \Delta t_k} (u_k - v_k)
    $$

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

## Feedforward

### Theory

A feedback loop reacts to error after it appears. A model of the plant can supply most of the
command in advance, leaving feedback to correct what the model misses. This is two-degree-of-
freedom control: feedback is tuned for disturbances and model error, feedforward for tracking
the reference. If the plant $P(s)$ were known exactly and invertible, $u_{\text{ff}} = P^{-1}(s)
\, r$ would make $y = r$ with no error at all. Feedforward sits outside the loop, so it cannot
destabilize it.

An exact inverse is rarely usable: it is improper for any plant with more poles than zeros, and
unstable for a non-minimum-phase plant. A low-order approximate inverse captures most of the
benefit. For a first-order lag $P(s) = K / (\tau s + 1)$:

$$
u_{\text{ff}} = P^{-1}(s) \, r = \frac{1}{K} r + \frac{\tau}{K} \dot{r}
$$

### In regulate

`loops::Feedforward` computes

$$
u_{\text{ff}} = k_r r + k_v \dot{r}
$$

where $k_r$ inverts the plant's DC gain ($k_r = 1 / K$) and $k_v$ cancels a first-order lag
($k_v = \tau / K$) or viscous friction while the setpoint moves.

`Pid::update_with_feedforward` adds it **before** saturation:

$$
v_k = k_p e_k + I_k - k_d D_k + u_{\text{ff}, k}
$$

so the output limits, the rate limit and anti-windup all act on the total command. Adding
feedforward to the PID's output afterwards would let the sum exceed the limits while the
integrator, seeing an unsaturated output, kept winding up. `Pid::track_with_feedforward` keeps a
switch from manual bumpless while feedforward is active.

## Gain scheduling

### Theory

A nonlinear plant $\dot{x} = f(x, u, \sigma)$ whose dynamics change with an operating point
$\sigma$, such as airspeed, altitude or load, has an equilibrium and a linearization for each
frozen value of $\sigma$. Gain scheduling designs a linear controller at a few of those points
and interpolates between them as $\sigma$ moves. Each design inherits the guarantees of linear
control at its own point, but the scheduled loop is time-varying, and stability at every frozen
point does not imply stability while $\sigma$ changes. The classical justification (Shamma and
Athans, 1990) needs $\sigma$ to vary slowly compared with the closed-loop dynamics.

### In regulate

`loops::Schedule<T, V, N>` holds $N$
strictly increasing breakpoints $\sigma_i$ and $N$ values $v_i$, and interpolates linearly:

$$
v(\sigma) = (1 - \lambda) v_i + \lambda v_{i+1}, \qquad
\lambda = \frac{\sigma - \sigma_i}{\sigma_{i+1} - \sigma_i}, \qquad
\sigma_i \le \sigma \le \sigma_{i+1}
$$

Outside the table the value is held at the nearest end, so the schedule never extrapolates. The
values are anything that implements `loops::Interpolate`: a scalar, or a whole `pid::Gains`. The
table is a fixed-size array, so it needs no allocation.

A schedule is applied by a plain call each step, `pid.set_gains(schedule.evaluate(airspeed)?)`.
Because the integrator stores $k_i \int e \, dt$ rather than $\int e \, dt$, a changing $k_i$
does not bump the output. Schedule on a variable that moves slowly compared with the loop: a
schedule driven by the controlled variable itself can destabilize a loop that is stable at every
frozen operating point.

## Cascades

### Theory

A cascade puts one loop inside another: the outer controller's command is the inner
controller's setpoint. A position loop drives a speed loop, which drives a voltage; an attitude
loop drives a rate loop, which drives a torque.

$$
r^{\text{in}}_k = \kappa_{\text{out}}\left(r_k, y^{\text{out}}_k\right), \qquad
u_k = \kappa_{\text{in}}\left(r^{\text{in}}_k, y^{\text{in}}_k\right)
$$

The inner loop rejects disturbances before they reach the outer variable and linearizes the
actuator for the outer loop. Give it the higher bandwidth, typically three to ten times the
outer loop's, so that the outer loop sees it as a short lag.

The inner loop is where the actuator saturates, and the outer loop does not see that limit. If
the outer loop has integral action, it keeps integrating toward an inner setpoint the inner loop
cannot follow, and overshoots once the inner loop comes out of saturation. Each loop's own
anti-windup does not help, because the outer loop's own output is not saturated. The remedy is
for the inner loop to report its saturation, and for the outer loop to stop integrating in that
direction.

### In regulate

Two traits carry the saturation from the inner loop to the outer one:

- `limits::Saturation` is `Unsaturated`, `Lower` or `Upper`: which limit, if any, held the last
  command. A controller that implements `limits::Saturating` reports it. A rate limit counts
  too, since it holds the command short of what the law asked for.
- A controller that implements `loops::Inhibit` takes it: `inhibit(direction)` holds its
  integrator for the next update in that direction only,

    $$
    I_k = I_{k-1} \quad \text{if} \quad
    \begin{cases}
    k_i e_k \Delta t_k > 0 & \text{and the inner loop is held at its upper limit, or} \\
    k_i e_k \Delta t_k < 0 & \text{and the inner loop is held at its lower limit,}
    \end{cases}
    $$

    and integrates as usual otherwise, before its own anti-windup acts.

`Pid` implements both. `loops::Cascade<Outer, Inner>` makes the calls each step and implements
`Controller` itself, with the pair $(y^{\text{out}}, y^{\text{in}})$ as its measurement and the
inner command as its output. Before each outer update it passes the inner loop's saturation from
the previous update. An update that returns an error leaves both loops unchanged. A cascade is
itself `Saturating` and `Inhibit`, so cascades nest: a position loop can drive a cascaded speed
and current loop.

The feedback assumes the inner loop is direct-acting: raising its setpoint raises its command,
as it does for a `Pid` with non-negative gains. Both loops run at the same rate. To run the
outer loop slower, make the same calls by hand at its rate: `outer.inhibit(inner.saturation())`
before each outer update.

The [position servo example](../examples.md#cascade-a-position-servo) shows the difference. It
commands a move while a brake still holds the shaft. With the cascade's saturation feedback, the
shaft moves as if the brake had been off. Without it, the shaft overshoots by 92%.

## Compensators

### Theory

Classical design shapes the open-loop frequency response $L(j\omega) = C(j\omega) P(j\omega)$:
high gain at low frequency for tracking and disturbance rejection, low gain at high frequency
for noise and unmodeled dynamics, and enough phase margin where $\lvert L \rvert$ crosses 1 for
a well-damped response.

- **Lead.** $C(s) = (s / \omega_z + 1) / (s / \omega_p + 1)$ with $\omega_z < \omega_p$ adds
  phase between its zero and pole, at most
  $\phi_{\max} = \arcsin\big((\alpha - 1) / (\alpha + 1)\big)$ with $\alpha = \omega_p / \omega_z$,
  at $\omega = \sqrt{\omega_z \omega_p}$. Placed at crossover, it raises the phase margin. The
  price is a high-frequency gain $\alpha$ times the DC gain, which amplifies noise.
- **Lag.** With $\omega_z > \omega_p$ the gain above the pair drops by $\omega_p / \omega_z$.
  Placed about a decade below crossover, it raises the low-frequency gain relative to crossover,
  reducing steady-state error, while costing little phase at crossover.
- **Notch.** A pair of lightly damped zeros cancels one frequency, such as a structural
  resonance or a known vibration, while leaving gain and phase far from it nearly untouched.

A digital controller needs a map from $s$ to $z$. The Tustin (bilinear) transform maps the
stable left half-plane onto the unit disk, so a stable filter stays stable, but it compresses
the frequency axis: a continuous frequency $\omega_a$ lands at the digital frequency $\omega_d$
with $\omega_a = (2 / \Delta t) \tan(\omega_d \Delta t / 2)$. Prewarping scales the transform so
that one chosen frequency maps exactly.

### In regulate

`compensator::LeadLag` and `compensator::Notch` shape a signal in frequency, for example ahead of
or inside a PID loop. Both are discretized from their continuous transfer functions with the
Tustin transform, prewarped so the discrete filter matches the continuous one exactly at a
chosen frequency $\omega_0$:

$$
s \leftarrow c \, \frac{1 - z^{-1}}{1 + z^{-1}}, \qquad
c = \frac{\omega_0}{\tan(\omega_0 \Delta t / 2)}
$$

- **Lead-lag:** $C(s) = k \dfrac{s / \omega_z + 1}{s / \omega_p + 1}$. A lead (phase advance) has
  $\omega_z < \omega_p$, a lag has $\omega_z > \omega_p$, and the DC gain is $k$. It is
  prewarped at $\omega_0 = \sqrt{\omega_z \omega_p}$, where a lead's phase peaks.
- **Notch:** $N(s) = \dfrac{s^2 + 2 d \zeta \omega_n s + \omega_n^2}{s^2 + 2 \zeta \omega_n s + \omega_n^2}$.
  The width damping $\zeta$ sets how wide the notch is, and the depth $d \in [0, 1)$ is the gain
  left at $\omega_n$, so $d = 0$ removes it completely. It is prewarped at $\omega_n$, so the
  notch stays centred.

Like every block, they take $\Delta t$ on each update. They recompute their coefficients only
when it changes, so a steady loop rate costs no transcendental functions after the first update.
A time step at or beyond the Nyquist limit, $\omega_0 \Delta t \ge \pi$, is an error. They carry
no output limits, because they shape signals rather than command actuators: saturate downstream,
in the loop they feed.

## Checking a design

`plants` provides a `Plant` trait for your own continuous-time models,
$\dot{x} = f(x, u)$ and $y = h(x)$, a fixed-step fourth-order Runge-Kutta integrator `rk4_step`,
and a few canonical plants: a first-order lag, a mass-spring-damper, a double integrator and a DC
motor. `metrics::step_metrics` measures a sampled step response against its final value
$y_\infty$, with the normalized response $z(t) = (y(t) - y_0) / (y_\infty - y_0)$:

- rise time, the time $z$ takes to go from 10% to 90%;
- overshoot, $\max_t z(t) - 1$;
- settling time, after which $\lvert z(t) - 1 \rvert$ stays within 2%;
- steady-state error, $r - y_\infty$.

Together they let a unit test or an example close the loop and assert on the response, which is
how the examples check themselves in CI.
