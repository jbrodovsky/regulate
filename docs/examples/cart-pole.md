# Cart-pole

A pole balances on a cart that a motor pushes along a track. The plant is unstable, has one input
for two things to control, and is nonlinear away from upright.

## The system

The state is $x = [p, \dot{p}, \theta, \dot{\theta}]$: the cart's position and the pole's angle from
the track's normal. With a cart of mass $M = 1$ kg, a bob of $m = 0.2$ kg on a light pole of length
$l = 0.5$ m, and a track that climbs at an angle $\alpha$:

$$
\begin{aligned}
\ddot{p} &= \frac{F + m \sin\theta \, (l \dot{\theta}^2 - g' \cos\theta)}{M + m \sin^2\theta}
  - g \sin\alpha \\
\ddot{\theta} &= \frac{-F \cos\theta - m l \dot{\theta}^2 \sin\theta \cos\theta
  + (M + m) g' \sin\theta}{l (M + m \sin^2\theta)}
\end{aligned}
\qquad g' = g \cos\alpha
$$

The motor gives at most 20 N, and the controller runs at 100 Hz.

## Design

Everything below is designed on the plant linearized about the upright pole on a level track:

```rust
--8<-- "regulate-examples/src/cart_pole.rs:linear"
```

**[Pole placement](../controllers/pole-placement.md)** puts a slow pair of poles at $-2 \pm j$ for the
cart and a fast pair at $-5 \pm 2j$ for the pole:

```rust
--8<-- "regulate-examples/examples/cart_pole.rs:placement"
```

**[LQR](../controllers/lqr.md)** gets its weights from Bryson's rule:

```rust
--8<-- "regulate-examples/examples/cart_pole.rs:lqr"
```

**[LQI](../controllers/lqi.md)** adds an integral of the position error to the same weights:

```rust
--8<-- "regulate-examples/examples/cart_pole.rs:lqi"
```

## Moving, and a tilt

The cart moves half a metre. At 6 s the track tilts by 2°, which none of the controllers knows.

```rust
--8<-- "regulate-examples/examples/cart_pole.rs:run"
```

![Cart position, pole angle and force while the cart moves and the track tilts](figures/cart_pole.svg)

| Design | Largest pole angle on the move | Peak force | Error on the slope | Recovers from |
|---|---:|---:|---:|---:|
| Pole placement | 4.5° | 3.5 N | 0.194 m | 46° |
| LQR | 7.0° | 20.0 N | 0.133 m | 37° |
| LQI | 4.1° | 1.4 N | 0.000 m | 23° |

All three first move the cart the wrong way: the pole has to lean toward the target before the cart
can follow it.

On the slope the cart needs a steady 0.4 N, and the pole leans 2° so that it stands truly vertical.
The two static gains produce that force only with a position error. LQI's integrator finds it and
returns the cart to its setpoint.

## Where it breaks

The last column is the largest whole angle from which each design brings the pole back from rest,
on the nonlinear plant with the 20 N limit. The order is not the one the linear responses suggest:

- LQR is the fastest design, with the largest gains. From large angles it is at its force limit for longest, and
  a saturated loop has no feedback. With a 200 N motor it recovers from 52°.
- LQI recovers from the smallest angles. Its integrator collects position error while the cart runs
  after the pole, and then has to give it back. Ten times the integral weight brings the angle down to
  15°.

Neither effect shows in the linear design. If recovery matters more than speed, raise $R$: ten times
the price on force makes LQR recover from 43°. Then test it on the nonlinear plant, as this example
does.

```sh
cargo run -p regulate-examples --example cart_pole
```

## Balancing on noisy sensors

The gains above need four states. Real sensors give two: here the cart's position with 2 mm of noise and
the pole's angle with 0.2° of noise. A Kalman filter from the companion crate
[`estimate`](https://jbrodovsky.github.io/estimate/) supplies the rest ([LQG](../controllers/lqg.md)),
running on the regulator's own discrete model:

```rust
--8<-- "regulate-examples/examples/cart_pole_lqg.rs:filter"
```

```rust
--8<-- "regulate-examples/examples/cart_pole_lqg.rs:loop"
```

![Measured, estimated and true pole angle, cart position and force under LQG](figures/cart_pole_lqg.svg)

The pole starts 5° from upright, which the filter does not know. After 5 s the pole stays within 0.41° and the cart
within 7.5 mm. The force now carries some of the sensor noise. A smaller process noise would smooth it, and make the
filter slower to believe a real disturbance.

```sh
cargo run -p regulate-examples --example cart_pole_lqg
```
