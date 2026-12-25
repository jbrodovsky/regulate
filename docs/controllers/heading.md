# Heading and speed

Holds the heading and the speed of a vehicle that turns its nose to where it goes: a boat or a rover.

## Theory

A heading is an angle, so the difference of two headings is only right after it is wrapped. From 170° to
-170° is 20° to the right, and a loop that subtracts the numbers turns 340° to the left instead:

$$
e = \operatorname{wrap}(r - y) \in (-\pi, \pi]
$$

A proportional loop from this error to a turn rate, with an inner loop that holds the turn rate, is a
[cascade](cascade.md). The outer loop's limit is the fastest turn it may ask for. With the gain $k$ the
heading closes in with the time constant $1 / k$, as long as the inner loop is a few times faster. The
inner loop's integral removes a steady torque, such as that of a crosswind.

The speed is a loop of its own. Most of its command is the drag, which is roughly

$$
D(v) = d_1 v + d_2 \lvert v \rvert v
$$

so $D$ of the wanted speed is a good [feedforward](feedforward.md), and the integral only has to find
what the model misses.

The two loops ask for a torque $\tau$ and a thrust $F$. The actuators have to give both, which is
[control allocation](allocation.md). For two propellers a distance $a$ to each side of the middle:

$$
\begin{bmatrix} \tau \\ F \end{bmatrix} =
\begin{bmatrix} a & -a \\ 1 & 1 \end{bmatrix}
\begin{bmatrix} u_{\text{left}} \\ u_{\text{right}} \end{bmatrix}
$$

At full thrust no torque is left. Something has to give way then, and it should be a choice.

## In regulate

[`loops::HeadingLoop`](https://docs.rs/regulate/latest/regulate/loops/struct.HeadingLoop.html) is the
outer loop:

$$
\omega = \operatorname{clamp}\left(k e + \omega_{\text{ff}},\ \omega_{\min},\ \omega_{\max}\right)
$$

- **Any angle.** The setpoint and the measurement are in radians and need not be wrapped.
- **Any frame.** The turn rate is positive in the direction in which the heading grows, in NED as in ENU.
- **A setpoint that turns.** Give its turn rate to `update_with_feedforward`, or the heading trails it
  by $\dot{r} / k$.
- **In a cascade.** `Cascade::new(heading_loop, turn_rate_pid)` calls both loops in one `update`.

The rest is made of parts that are described elsewhere: `Pid::update_with_feedforward` for the speed, and
`allocation::weighted_least_squares` for the actuators.

## Example

A small boat of 80 kg starts at a heading of 170° (`regulate-examples/examples/heading_and_speed.rs`). It
is simulated with two propellers side by side, and with one propeller and a rudder that takes a second to
follow. The loops are the same for both:

```rust
--8<-- "regulate-examples/examples/heading_and_speed.rs:loops"
```

What comes first when the actuators can't give both is a pair of weights:

```rust
--8<-- "regulate-examples/examples/heading_and_speed.rs:allocate"
```

Only the effectiveness and the limits belong to a boat. With two propellers:

```rust
--8<-- "regulate-examples/examples/heading_and_speed.rs:twin"
```

With a rudder, whose effect depends on the water that flows past it:

```rust
--8<-- "regulate-examples/examples/heading_and_speed.rs:rudder"
```

![Heading and speed of the boats through a turn across 180 degrees, a wide turn and a speed that is out of reach](../examples/figures/heading_and_speed.svg)

- **At 20 s** the heading setpoint goes from 170° to -170°, drawn as 190°. All three turn 20° to the right.
- **At 40 s** a turn of 110° and a higher speed are asked for at once, which is more than two propellers
  can give. With turning first, the boat is within 5° after 10.95 s, and is slow to pick up speed. With speed first
  it takes 22.15 s to turn, and picks up speed as fast as the boat with a rudder.
- **The rudder** doesn't compete with the propeller, so that boat needs no priority: it has turned after
  7.65 s.
- **At 75 s** 5 m/s are asked for, and full thrust gives 3.2 m/s. When 1.5 m/s are asked for 20 s later, the
  boat slows down at once. It drops to 1.38 m/s for a moment, because the feedforward knows only 80% of the drag
  and the integral has to let go of the rest.

A rudder does nothing in still water with the propeller stopped, so such a boat can't turn on the spot.
The allocation then returns no rudder and no error, because weighted least squares takes any
effectiveness.

```sh
cargo run -p regulate-examples --example heading_and_speed
```
