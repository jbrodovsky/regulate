# Tier 1: PID and loop structures

Tier 1 is everything a single-loop or cascaded SISO controller needs, with no matrices and no
features: it runs on `no_std` with plain `f32` or `f64`. The compensators are the one exception,
since prewarping needs `tan` (`std` or `libm`).

Every block follows the same contract:

- It is discrete-time and takes the time step $\Delta t$ (seconds) on every call.
- It returns `Result<_, ControlError>`: a NaN, an infinity or a non-positive time step is an
  error, never a command.
- On error its state is unchanged, so the caller can skip a bad sample and carry on.
- Commands to actuators are saturated inside the law, so anti-windup knows about it.

## PID

`pid::Pid` computes, with $e = r - y$,

$$
u_k = \operatorname{sat}\left(k_p e_k + k_i \sum_{j \le k} e_j \Delta t_j - k_d \dot{y}_{f,k}\right)
$$

- **Gains.** `pid::Gains::parallel(k_p, k_i, k_d)` or `Gains::ideal(K, T_i, T_d)` (with
  $k_i = K / T_i$, $k_d = K T_d$). Both forms store the same parallel gains.
- **Derivative on measurement.** The derivative acts on $-y$, not on $e$, so a setpoint step
  causes no derivative kick. It is low-pass filtered with time constant $T_f$
  (`PidBuilder::derivative_filter`).
- **Output limits.** `OutputLimits::new(lower, upper)` is required by `Pid::new`; a PID without
  limits is not a thing an actuator can execute.
- **Anti-windup.** `pid::AntiWindup::Clamping` (default) stops integrating while the output is
  saturated and the error pushes further into saturation. `BackCalculation { tracking_time }`
  bleeds the integrator toward the saturated output with time constant $T_t$.
- **Rate limit.** `PidBuilder::rate_limit(r)` bounds $|u_k - u_{k-1}| \le r \Delta t$.
- **Bumpless transfer.** `Pid::track` seeds the integrator so the next output matches what the
  actuator is actually doing (manual mode, another controller, a gain change).

Simple cases use `Pid::new(gains, limits)`; anything else goes through
`Pid::builder(gains, limits)`.

## Feedforward

`loops::Feedforward` computes $u_{ff} = k_r r + k_v \dot{r}$. Feed it into the PID with
`Pid::update_with_feedforward`, which adds it **before** saturation, so the limits and the
anti-windup see the total command. Adding feedforward after the PID would let the sum exceed
the limits and wind the integrator up.

## Gain scheduling

`loops::Schedule<T, V, N>` holds $N$ breakpoints (strictly increasing) and $N$ values, and
interpolates linearly between them, holding the end values outside the range. `V` is anything
that implements `loops::Interpolate`: a scalar, or `pid::Gains`. Apply the result each step with
`Pid::set_gains`; the integrator stores $k_i \int e$, so changing $k_i$ does not bump the output.

## Cascades

A cascade is two controllers called in order: the outer loop's command is the inner loop's
setpoint. Run the inner loop at least as fast as the outer one and give it the tighter
bandwidth. How the inner loop's saturation is reported to the outer loop's anti-windup is still
an open design question (see design.md, "Open").

## Compensators

`compensator::LeadLag` and `compensator::Notch` are discretized with the Tustin transform,
prewarped at their characteristic frequency. They take $\Delta t$ on every call and recompute
coefficients only when it changes. They carry no output limits: they shape signals, not
actuators.

- Lead-lag: $C(s) = K \dfrac{s / \omega_z + 1}{s / \omega_p + 1}$; lead when $\omega_z < \omega_p$.
- Notch: $N(s) = \dfrac{s^2 + 2 d \zeta \omega_n s + \omega_n^2}{s^2 + 2 \zeta \omega_n s + \omega_n^2}$,
  where the width damping $\zeta$ sets how wide the notch is and the depth $d \in [0, 1)$ how
  deep (0 is a full null at $\omega_n$).

## Checking a design

`plants` provides a `Plant` trait for your own models, a fixed-step `rk4_step`, and a few
canonical plants (first-order lag, mass-spring-damper, double integrator, DC motor). `metrics`
computes rise time, overshoot, settling time and steady-state error from a sampled step
response. Together they let a unit test close the loop and assert on the response.
