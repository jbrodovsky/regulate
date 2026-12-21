# DC motor

A small DC motor on a 12 V supply, controlled at 1 kHz. A [PI](../controllers/pid.md) controller drives its speed, a
[cascade](../controllers/cascade.md) drives its position, and the same speed loop runs as firmware in `f32`
with no allocator.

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

```rust
--8<-- "regulate-examples/src/dc_motor.rs:pi_gains"
```

With $\tau_{cl} = 20$ ms this gives $k_p = 0.1$ V/(rad/s) and $k_i = 1.05$ V/rad, and a step
response that should rise from 10% to 90% in $\tau_{cl} \ln 9 = 43.9$ ms and enter the 2% band
at $\tau_{cl} \ln 50 = 78.2$ ms.

## Speed control

```sh
cargo run -p regulate-examples --example dc_motor_speed
```

Each control period the controller reads the speed, the drive clamps its command to the supply,
and the motor integrates over the period:

```rust
--8<-- "regulate-examples/examples/dc_motor_speed.rs:simulate"
```

The [speed example](https://github.com/jbrodovsky/regulate/blob/main/regulate-examples/examples/dc_motor_speed.rs) runs four scenarios:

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

![Speed and voltage of a 300 rad/s step with the limit inside and outside the controller](figures/dc_motor_speed.svg)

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

## A position servo

```sh
cargo run -p regulate-examples --example dc_motor_position
```

A position loop drives the speed loop above ([cascade](../controllers/cascade.md)), which drives the motor voltage. The plant is the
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

![Shaft angle and voltage when the brake is released late, with and without the cascade](figures/dc_motor_position.svg)

With the cascade, the late release moves as an unobstructed step does, to within 6 ms of settling
time. By hand, the position integrator gains $k_i e \Delta t$ every period for half a second,
adding 150 rad/s to the speed setpoint. On release the shaft nearly doubles its 10 rad move before
coming back.

The reference's 10% overshoot comes from the position PI's zero, not from saturation. Only the
outer integrator needs the cascade's help: the speed loop's own anti-windup sees its own limit,
because the limit lives inside it.

## Firmware on an emulated Cortex-M4F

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
itself, `Pid<f32>`, is 68 bytes.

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

## A drive for a real board

`regulate-motor-drive` runs the loop on a motor instead of a simulation: a Nucleo-F446RE, an H-bridge
with one PWM input per direction (such as a DRV8871), and a 12 V motor with a 512-line quadrature
encoder.

!!! warning "Not run on hardware yet"
    CI builds this firmware for the chip and tests the drive's logic on the host against a simulated
    motor. Nobody has run it on a board. Expect to check the wiring and the timing yourself, and
    start with a current-limited supply. The gains belong to the example's motor: put your own
    motor's parameters in `HOBBY_MOTOR_F32`.

| Signal | Nucleo pin | Goes to |
|---|---|---|
| Forward PWM, 20 kHz | D12 (PA6) | bridge input 1 |
| Reverse PWM, 20 kHz | D11 (PA7) | bridge input 2 |
| Encoder A and B | D7 (PA8), D8 (PA9) | encoder outputs, at 3.3 V |
| Ground | GND | bridge, encoder and supply ground |
| Start and stop | blue button | on the board |
| Telemetry, 115200 baud | USB | on the board |

The drive itself knows nothing about the board. Each period it takes an encoder count and returns
duty cycles:

```rust
--8<-- "regulate-examples/motor-drive/src/lib.rs:step"
```

The board part is the wiring around it, on [Embassy](https://embassy.dev):

```rust
--8<-- "regulate-examples/motor-drive/src/main.rs:firmware"
```

What it does about faults:

- **The motor is off until the button is pressed,** and after every restart. During a reset the chip's
  pins float, so the bridge's inputs need pull-down resistors, on the bridge or added.
- **A stall, an unplugged encoder or one wired backwards** all look alike: full voltage, and no movement in that
  direction. After 200 ms of that the motor goes off, until the button acknowledges it.
- **A controller error** turns the motor off as well.
- **If the loop stops,** a watchdog restarts the chip after 20 ms.

Telemetry goes out one byte per period. A whole line takes 3 ms at 115200 baud, and waiting for it would
stop the loop for three periods.

```sh
cargo test -p regulate-motor-drive   # the logic, on a simulated motor
cargo run -p regulate-motor-drive    # what the telemetry looks like, with a blocked shaft at 1 s
cargo build --profile firmware -p regulate-motor-drive --target thumbv7em-none-eabihf
probe-rs run --chip STM32F446RETx target/thumbv7em-none-eabihf/firmware/regulate-motor-drive
```

The firmware takes about 11 KB of flash and 0.4 KB of static RAM. Build the two firmwares with separate
commands, as above: together, Cargo would give the emulated one the STM32's interrupt table.
