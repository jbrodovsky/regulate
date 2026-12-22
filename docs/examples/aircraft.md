# Aircraft pitch

An aircraft's response changes with airspeed, its structure bends, its aerodynamics are never known
well, and its surfaces can fail. Two examples take these in pairs.

## The system

The short-period dynamics relate the angle of attack $\alpha$ and pitch rate $q$ to the elevator
$\delta$. Their coefficients grow with airspeed, $v = V / 60$ m/s:

$$
\dot{\alpha} = q - v Z_\alpha \alpha, \qquad
\dot{q} = -v^2 M_\alpha \alpha - v M_q q + v^2 M_\delta \delta
$$

with $Z_\alpha = 1.2$ /s, $M_\alpha = 6$ /s², $M_q = 1.5$ /s and $M_\delta = 12$ /s². The elevator
follows its command with a 40 ms lag. These are plausible round numbers, not a particular aircraft.

## Across the speed range

The aircraft accelerates from 40 to 100 m/s while its pitch rate follows a square wave, at 200 Hz. The
elevator becomes 6.25 times as effective on the way. It also excites a bending mode at 35 rad/s
with 1% damping, and the rate gyro sits where the bending has the opposite sign to the pitch rate:

$$
y = q - \dot{\eta}, \qquad
\ddot{\eta} + 2 \zeta_b \omega_b \dot{\eta} + \omega_b^2 \eta = \omega_b^2 k_b v^2 \delta
$$

A [PI](../controllers/pid.md) design for one airspeed puts the crossover at 6 rad/s:

```rust
--8<-- "regulate-examples/examples/aircraft_schedule.rs:design"
```

A [schedule](../controllers/gain-scheduling.md) holds four of them, and a
[notch](../controllers/compensators.md) takes the bending out of the gyro signal:

```rust
--8<-- "regulate-examples/examples/aircraft_schedule.rs:schedule"
```

```rust
--8<-- "regulate-examples/examples/aircraft_schedule.rs:loop"
```

### Without the schedule

![Pitch rate and elevator with gains fixed at 40 m/s and with scheduled gains](figures/aircraft_schedule.svg)

Gains designed at 40 m/s are right at first. By 10 s, at 70 m/s, the loop rings after each step, and
from 12 s it is unstable and saturates the elevator.

### Without the notch

![Pitch rate and elevator with and without the notch on the bending mode](figures/aircraft_notch.svg)

Without the notch the loop feeds the bending mode from the start, at any airspeed. The schedule keeps
the loop gain constant and cannot help, because the bending grows with the elevator's
effectiveness too.

| Controller | RMS pitch-rate error near 100 m/s |
|---|---:|
| Schedule and notch | 0.045 rad/s |
| Notch, gains for 40 m/s | 0.295 rad/s |
| Schedule, no notch | 0.182 rad/s |

The first number is mostly the steps themselves, which no controller follows instantly.

```sh
cargo run -p regulate-examples --example aircraft_schedule
```

## A wrong model and a jammed elevator

The second example flies pitch and roll together at 60 m/s with four surfaces: two elevators and two
ailerons. The controller's model has 30% too little stability and damping, and 30% too much
surface effectiveness. At 6 s the left elevator jams at 8°.

The surfaces' effectiveness has more columns than rows, so a demanded roll and pitch acceleration
has to be [allocated](../controllers/allocation.md):

```rust
--8<-- "regulate-examples/examples/aircraft_indi.rs:effectiveness"
```

```rust
--8<-- "regulate-examples/examples/aircraft_indi.rs:allocate"
```

A jammed surface still pushes. The allocator takes its moment off the demand and shares the rest among the
surfaces that work. It has to be told which one has failed. Detecting that is a separate problem.

Two laws produce the demand, from the same desired acceleration. Plain inversion subtracts the
modelled dynamics:

```rust
--8<-- "regulate-examples/examples/aircraft_indi.rs:inversion"
```

[INDI](../controllers/indi.md) measures the acceleration instead, and passes it through the same filter as
the surface positions, so that both are equally late:

```rust
--8<-- "regulate-examples/examples/aircraft_indi.rs:indi"
```

![Pitch and roll rate under plain inversion and INDI, with a jam at 6 s](figures/aircraft_indi.svg)

| | Plain inversion | INDI |
|---|---:|---:|
| Pitch-rate error once the command is held | 3.12°/s | 0.67°/s |
| The same, elevator jammed | 3.13°/s | 0.67°/s |
| Largest roll rate at the failure | 0.65°/s | 0.77°/s |

The command is 6.9°/s. Inversion reaches about half of it and then sags, because the stability it does
not know about pushes back as the angle of attack builds. INDI settles on the command with the same
wrong model of the surfaces.

![Elevator and aileron deflections under INDI, before and after the jam](figures/aircraft_surfaces.svg)

At the jam both laws keep the roll below 0.8°/s, and track afterwards exactly as well as before. That is the
allocator's work, not INDI's: the right elevator moves the opposite way, and the ailerons cancel
the roll that this causes.

## Where it breaks

- **Equal errors hide.** The errors here are chosen to add up. If every coefficient were 30%
  too small, the errors in plain inversion would nearly cancel, and it would track as well as INDI.
- **Effectiveness still matters to INDI.** With the wrong sign, or far too small a value, the
  increments overshoot and the loop diverges.
- **The simulated acceleration has no noise.** A real one does, and the filter that removes it adds
  the lag that limits INDI's bandwidth.
- **The jam is at 8°.** Further out, the working surfaces run out of travel, and the allocator's
  weights decide which axis suffers.

```sh
cargo run -p regulate-examples --example aircraft_indi
```
