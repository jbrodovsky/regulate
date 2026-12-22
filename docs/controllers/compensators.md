# Lead-lag and notch

Classical filters that reshape a loop in frequency: add phase, add low-frequency gain, or remove one
frequency.

## Theory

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

## In regulate

[`compensator::LeadLag`](https://docs.rs/regulate/latest/regulate/compensator/struct.LeadLag.html) and
[`compensator::Notch`](https://docs.rs/regulate/latest/regulate/compensator/struct.Notch.html) shape a signal in frequency, for example ahead of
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

## Example

Both are in `regulate-examples/examples/compensators.rs`.

### A lead for damping

Proportional feedback on a double integrator, $1 / s^2$, has no phase margin: the loop oscillates
forever. A lead placed at the crossover adds 60° there:

```rust
--8<-- "regulate-examples/examples/compensators.rs:lead"
```

![A double integrator under proportional control oscillates; with a lead it settles](../examples/figures/compensators_lead.svg)

The lead does what a derivative term does, but its gain at high frequency is bounded.

### A notch for a resonance

A speed loop drives a machine whose structure rings at 20 rad/s. The sensor sees the ringing, and
the actuator's lag turns the feedback into a push in the wrong direction. The notch takes that
frequency out of the measurement:

```rust
--8<-- "regulate-examples/examples/compensators.rs:notch"
```

![Measured speed and command of a flexible machine with and without a notch](../examples/figures/compensators_notch.svg)

Without the notch the oscillation grows until the actuator saturates. With it, the same gains
settle. The mode itself is still there and still lightly damped. The controller just no longer
feeds it.

```sh
cargo run -p regulate-examples --example compensators
```

**Worked example:** [aircraft pitch](../examples/aircraft.md), with a notch on a bending mode.
