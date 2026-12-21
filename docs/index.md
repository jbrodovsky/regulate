# regulate { .crate-title }

<div class="crate-hero" markdown>

![regulate: Feedback control in Rust. Written the way the math is written.](assets/brand/banner-light.svg#only-light)
![regulate: Feedback control in Rust. Written the way the math is written.](assets/brand/banner-dark.svg#only-dark)

[Read the user guide](guide/tier1.md){ .md-button .md-button--primary }
[API reference](https://docs.rs/regulate){ .md-button }
[crates.io](https://crates.io/crates/regulate){ .md-button }

</div>

Feedback control in Rust, written the way the math is written.

Controllers only ever see the plant through its model and its measurements. Building blocks
(PID, feedforward, gain schedules, compensators, state feedback) compose by plain function calls,
and every command is bounded and finite. One `no_std`, panic-free API runs from a desktop
simulation to a flight controller.

!!! warning "Status: 0.6, tiers 1 to 3"
    Tier 1: the `Controller` trait, a PID controller (anti-windup, derivative filter, output and
    rate limits, bumpless transfer), cascaded loops with saturation feedback, feedforward, gain
    scheduling, and lead-lag and notch compensators. Tier 2: discrete state-space models, the
    discrete Riccati equation, LQR and LQI state feedback, and pole placement. Tier 3: geometric
    attitude, pose and translational control on SO(3) and SE(3), with pointing references for
    thrust vectoring, sliding mode control, INDI and control allocation. Canonical plants and step-response metrics check a loop. The `Controller` trait is
    frozen for 1.0; the rest of the API is not stable before 1.0. The user guide walks through each block, tier by tier, and the
    [examples](examples.md) close the loop on the desktop and on a Cortex-M4F.

## Reading the guide

Each controller in the user guide opens with a short **Theory** section: the problem it solves,
the continuous-time law or optimization behind it, and what it guarantees. An **In regulate**
section follows with the discrete law the crate implements, its parameters and its limits.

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
| 2 | Discrete LQR / LQI, LQG by composition with any estimator, pole placement, lead-lag and notch filters |
| 3 | Geometric SO(3) / SE(3) control, SMC / INDI, control allocation; MPC behind a solver trait after v1 |
