# Examples

Three worked examples close PID loops around the same plant: a small DC motor, fed from a 12 V
supply, at 1 kHz. In the first, a PI controller drives its speed to a setpoint; the desktop
example runs in `f64` and checks the loop against its design, and the firmware runs the same loop
in `f32` on a Cortex-M4F with no allocator. The third cascades a position loop over that speed
loop. The fourth flies a quadrotor around a circle, wired from the generic geometric blocks. CI
runs all of them and fails if a result leaves its bounds.

## The plant and the design

The motor is [`plants::DcMotor`](https://docs.rs/regulate/latest/regulate/plants/struct.DcMotor.html),
with state $x = [\omega, i]$:

$$
J \dot{\omega} = K_t i - b \omega, \qquad L \dot{i} = V - R i - K_t \omega
$$

and a hobby motor's parameters: $J = 2 \times 10^{-5}$ kg·m², $b = 10^{-5}$ N·m·s,
$K_t = 0.02$ N·m/A, $R = 2$ Ω and $L = 1$ mH. Its electrical time constant $L / R = 0.5$ ms is
shorter than the 1 ms control period, so between controller updates the motor is integrated with
`rk4_step` in ten sub-steps, the voltage held across them.

Neglecting $L$, the motor is a first-order lag from voltage to speed with DC gain $K$ and
mechanical time constant $\tau_m = J R / (R b + K_t^2) \approx 95$ ms. Placing the PI zero on
that pole leaves a first-order closed loop with time constant $\tau_{cl}$:

$$
k_p = \frac{\tau_m}{K \tau_{cl}}, \qquad k_i = \frac{k_p}{\tau_m}
$$

With $\tau_{cl} = 20$ ms this gives $k_p = 0.1$ V/(rad/s) and $k_i = 1.05$ V/rad, and a step
response that should rise from 10% to 90% in $\tau_{cl} \ln 9 = 43.9$ ms and enter the 2% band
at $\tau_{cl} \ln 50 = 78.2$ ms.

## Desktop: metrics, anti-windup and bumpless transfer

```sh
cargo run -p regulate-examples --example dc_motor_speed
```

Each control period the controller reads the speed, the drive clamps its command to the supply,
and the motor integrates over the period:

```rust
--8<-- "regulate-examples/examples/dc_motor_speed.rs:simulate"
```

The example runs four scenarios:

1. **A 50 rad/s step**, whose first command $k_p r = 5$ V is inside the supply, so the loop
   stays linear and should match the design.
2. **A 300 rad/s step with the supply limit inside the controller.** The first command would be
   30 V, so the supply saturates for about 35 ms. Saturation is part of the control law, so the
   default clamping anti-windup stops integrating while it lasts.
3. **The same step with the limit as a wrapper**: the controller believes it can command 1 kV
   and the drive clamps afterwards, so the integrator winds up.
4. **A switch from manual to automatic**, with and without `Pid::track`.

The only difference between scenarios 2 and 3 is where the limit lives:

```rust
--8<-- "regulate-examples/examples/dc_motor_speed.rs:controllers"
```

| Scenario                          | Rise time | Overshoot | Settling time | Steady-state error |
|-----------------------------------|----------:|----------:|--------------:|-------------------:|
| Design (first-order lag)          |   43.9 ms |      0 %  |       78.2 ms |                    |
| 50 rad/s, unsaturated             |   41.4 ms |      0 %  |       76.0 ms |      0.000 rad/s   |
| 300 rad/s, limit in controller    |   88.5 ms |      0 %  |      238.0 ms |      0.002 rad/s   |
| 300 rad/s, limit as wrapper       |   55.5 ms |    8.4 %  |      269.0 ms |     -0.003 rad/s   |

The unsaturated step lands within 6% of the design; the gap is the armature inductance the design
neglects. With the limit in the controller the large step does not overshoot. As a wrapper, the
integrator holds about 4 V too much by the time the speed reaches the setpoint, and the speed
overshoots by 8% and takes longer to settle. Both reach the setpoint: the windup costs transient
response, not accuracy.

The slow tail after saturation in scenario 2 comes from the design, not from anti-windup: the PI
zero cancels the mechanical pole for setpoint changes, but an integrator that starts short of its
final value decays at that pole's 95 ms time constant.

For the transfer, an operator holds the motor at 3 V for half a second, then hands it to the
controller with a 150 rad/s setpoint. `Pid::track` back-solves the integrator every manual step
so that the law would have produced the applied voltage:

```rust
--8<-- "regulate-examples/examples/dc_motor_speed.rs:transfer"
```

The first automatic command is 3.007 V with tracking. Without it, a fresh integrator gives
$k_p e \approx 0.8$ V, and the command drops by 2.2 V the moment the loop closes.

## Firmware: the same loop on a Cortex-M4F

`regulate-firmware` is scenario 2 as firmware: `no_std`, `no_main`, no allocator, `f32`
throughout. The microcontroller simulates the motor itself; on hardware the speed would come
from an encoder and the command would set a PWM duty cycle, and those two lines are all that
change. The step-response metrics are computed on the target from a fixed buffer.

```rust
--8<-- "regulate-examples/firmware/src/main.rs:loop"
```

On `thumbv7em-none-eabihf` the binary uses cortex-m-rt and reports over semihosting. It also
times `Controller::update` with SysTick, which under QEMU's `-icount` counts instructions:

```rust
--8<-- "regulate-examples/firmware/src/main.rs:target"
```

Build it, and see its footprint, with:

```sh
cargo build --profile firmware -p regulate-firmware --target thumbv7em-none-eabihf
size -A target/thumbv7em-none-eabihf/firmware/regulate-firmware
```

The `firmware` profile optimizes for size with fat LTO. The binary takes about 29 KB of flash,
most of it `core::fmt` float formatting for the report, and 4 bytes of static RAM. The controller
itself, `Pid<f32>`, is 64 bytes.

Run it on an emulated Arm MPS2 AN386 (a Cortex-M4 with an FPU), then compare its output with the
same loop on the host:

```sh
qemu-system-arm -machine mps2-an386 -nographic \
  -semihosting-config enable=on,target=native -icount shift=0 \
  -kernel target/thumbv7em-none-eabihf/firmware/regulate-firmware > target/firmware-qemu.txt
cargo run --release -p regulate-firmware -- --compare target/firmware-qemu.txt
```

`just qemu` does all of this. The CI job `qemu` runs it on every pull request and prints the
instructions per update.

## Cascade: a position servo

```sh
cargo run -p regulate-examples --example dc_motor_position
```

A position loop drives the speed loop above, which drives the motor voltage. The plant is the
same motor with its shaft angle $\theta$ added as a third state, and a brake. The example defines
it in a few lines on top of `DcMotor`, which shows how to bring your own plant to `rk4_step`:

```rust
--8<-- "regulate-examples/examples/dc_motor_position.rs:servo"
```

The position loop is a PI, so it follows a constant-speed move without lag, with
$k_p = 15$ /s and $k_i = 30$ /s². Its command, the speed setpoint, is limited to the motor's
rated 1000 rad/s, more than the motor reaches on 12 V. A
[`loops::Cascade`](https://docs.rs/regulate/latest/regulate/loops/struct.Cascade.html) connects
the two loops and implements `Controller`, with the pair (angle, speed) as its measurement:

```rust
--8<-- "regulate-examples/examples/dc_motor_position.rs:cascade"
```

The example commands a 10 rad step half a second before the brake releases, as if the drive were
enabled too early. The position loop asks for $k_p e = 150$ rad/s, so the speed loop's first
command is already 15 V: it saturates at 12 V from the first update, and its own anti-windup holds
its integrator. Against the brake the position error stays at 10 rad. The cascade passes the
speed loop's saturation to the position loop, which holds its integrator in that direction, so
nothing winds up. The same loops called by hand, without that one call, show what happens
otherwise:

```rust
--8<-- "regulate-examples/examples/dc_motor_position.rs:by_hand"
```

| Scenario, from the brake release | Rise time | Overshoot | Settling time | Steady-state error |
|----------------------------------|----------:|----------:|--------------:|-------------------:|
| Brake released, reference        |   93.4 ms |   10.0 %  |     1013.0 ms |     -0.0002 rad    |
| Released late, cascade           |   93.6 ms |   10.0 %  |     1019.0 ms |     -0.0002 rad    |
| Released late, by hand           |   46.4 ms |   91.6 %  |     1910.0 ms |     -0.0015 rad    |

With the cascade, the late release moves as an unobstructed step does, to within 6 ms of settling
time. By hand, the position integrator gains $k_i e \Delta t$ every period for half a second,
adding 150 rad/s to the speed setpoint. On release the shaft nearly doubles its 10 rad move before
coming back.

The reference's 10% overshoot comes from the position PI's zero, not from saturation. Only the
outer integrator needs the cascade's help: the speed loop's own anti-windup sees its own limit,
because the limit lives inside it.

## Quadrotor: thrust vectoring from generic blocks

```sh
cargo run -p regulate-examples --example quadrotor_circle
```

regulate has no multirotor controller. A body that can push only along one axis is wired from
three generic blocks of the `geometric` module, after Lee, Leok and McClamroch's control on
SE(3). The plant is a rigid body of mass $m = 1.5$ kg and inertia
$J = \operatorname{diag}(0.02, 0.02, 0.04)$ kg·m², in a $z$-up world, with the thrust $f$ along
body $+z$:

$$
m \ddot{x} = f R e_3 + m g, \qquad
J \dot{\Omega} + \Omega \times J \Omega = M, \qquad
\dot{R} = R \hat{\Omega}
$$

Each period, at 1 kHz:

1. A [`TranslationController`](https://docs.rs/regulate/latest/regulate/geometric/struct.TranslationController.html)
   gives the world-frame force that drives a point mass along the reference,
   $f_d = \operatorname{sat}\left( m (\ddot{x}_d - g) - k_x e_x - k_v e_v \right)$.
2. A [`PointingFrame`](https://docs.rs/regulate/latest/regulate/geometric/struct.PointingFrame.html)
   builds the attitude reference $R_d$ that points body $+z$ along $f_d$, with body $+x$ toward
   world $+x$, and its body rate $\Omega_d$ and acceleration $\dot{\Omega}_d$ from the
   derivatives of $f_d$.
3. An [`AttitudeController`](https://docs.rs/regulate/latest/regulate/geometric/struct.AttitudeController.html)
   tracks $R_d$, and the thrust is the force along the body's thrust axis,
   $f = \operatorname{clamp}(f_d \cdot R e_3, 0, f_{\max})$.

```rust
--8<-- "regulate-examples/examples/quadrotor_circle.rs:loop"
```

The derivatives of $f_d$ come from the reference alone (differential flatness):
$\dot{f}_d = m x_d^{(3)}$ and $\ddot{f}_d = m x_d^{(4)}$. That is exact on the reference. Off it,
they miss the derivative of the feedback term, and the loop still converges because the attitude
loop is ten times faster than the translational one; the tier 3 guide's
[Composing thrust-vectored control](guide/tier3.md#composing-thrust-vectored-control) says what
that does and does not guarantee. The force limits, ±40 N per axis, sit above the reference force
$m(\ddot{x}_d - g)$, at most 15 N on the circle, so they never clip it there and the feedforward
stays exact. The up axis is also held to at least 3 N, which keeps $f_d$ away from zero, where
the pointing reference's rates blow up; the circle needs 14.7 N, so that limit never clips the
reference either.

The translational gains place each axis at $\omega_n = 2$ rad/s, $\zeta = 1$:
$k_x = m \omega_n^2 = 6$ N/m and $k_v = 2 \zeta m \omega_n = 6$ N·s/m. The attitude gains place
the heaviest axis at $\omega_n = 20$ rad/s, $\zeta = 0.8$: $k_R = J \omega_n^2 = 16$ N·m and
$k_\Omega = 2 \zeta J \omega_n = 1.28$ N·m·s. The lighter axes come out faster and better damped.

The quadrotor starts at rest at the origin, tilted 0.6 rad about $x$, 3.6 m from the start of a
circle of radius 2 m at 3 m altitude, flown at 1 rad/s:

| Time | Position error | Attitude error | Thrust |
|-----:|---------------:|---------------:|-------:|
|  0 s |        3.606 m |      0.982 rad | 20.2 N |
|  1 s |        1.623 m |      0.028 rad | 13.2 N |
|  2 s |        0.376 m |      0.007 rad | 14.0 N |
|  4 s |       15.2 mm  |      0.2 mrad  | 15.0 N |
|  6 s |        0.4 mm  |    15 µrad     | 15.0 N |
| 10 s |        0.2 mm  |     2 µrad     | 15.0 N |

Over the last 10 s the worst errors are 0.20 mm and 1.7 µrad, against bounds of 1 mm and
1 mrad. What remains of the position error is the zero-order hold: the force is held for a
millisecond while the reference acceleration turns at 1 rad/s. The plant's translation is
integrated exactly for the held acceleration; semi-implicit Euler would leave its velocity half a
step behind, which the velocity feedback turns into a further 0.6 mm of offset that belongs to
the simulation, not to the controller.
