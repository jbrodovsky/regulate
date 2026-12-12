# regulate

Feedback control in Rust, written the way the math is written.

Controllers only ever see the plant through its model and its measurements. Building blocks
(PID, feedforward, gain schedules, compensators, state feedback) compose by plain function calls,
and every command is bounded and finite. One `no_std`, panic-free API runs from a desktop
simulation to a flight controller.

!!! warning "Status: pre-release"
    Not yet published. Tiers 1 and 2 and most of tier 3 are implemented; see the user guide
    chapters for what each tier provides.

## The loop

Every controller in the crate computes one bounded command per step:

$$
u_k = \operatorname{sat}_{[u_{\min},\, u_{\max}]}\big( \kappa(r_k, y_k, \Delta t_k) \big)
$$

where $r_k$ is the setpoint, $y_k$ the measurement or state estimate (from
[`estimate`](https://github.com/jbrodovsky/estimate)), and $\kappa$ the control law: PID, LQR,
geometric attitude control, and so on.

## Roadmap

| Tier | Scope |
|---|---|
| 1 | PID (anti-windup, derivative filter, limits), cascaded loops, feedforward, gain scheduling |
| 2 | Discrete LQR / LQI, LQG with `estimate`, pole placement, lead-lag and notch filters |
| 3 | Geometric SO(3) / SE(3) control, SMC / INDI, control allocation; MPC behind a solver trait after v1 |
