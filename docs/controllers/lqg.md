# LQG

State feedback when the state is not measured: an LQR on the estimate of a Kalman filter.

## Theory

LQR needs the whole state, and sensors rarely measure all of it. An estimator reconstructs the rest
from the model and the measurements $y_k = C x_k + v_k$. For a linear plant with Gaussian noise the
Kalman filter is the optimal one:

$$
\hat{x}_{k} = \hat{x}_k^- + L \left( y_k - C \hat{x}_k^- \right), \qquad
u_k = -K (\hat{x}_k - x_r), \qquad
\hat{x}_{k+1}^- = A \hat{x}_k + B u_k
$$

The separation principle says that this combination, the LQR gain applied to the Kalman filter's
estimate, is the optimal output feedback, and that the closed-loop eigenvalues are those of the
regulator together with those of the estimator. So each is designed on its own. The combination is
called LQG.

Unlike LQR, LQG has no guaranteed robustness margins (Doyle, 1978), so check the margins of the
composed loop.

## In regulate

There is no LQG type and no estimator. Controllers take the state as their measurement, so an
estimate goes in the same place. The companion crate
[`estimate`](https://jbrodovsky.github.io/estimate/) has the filters, uses the same `nalgebra`
types, and needs no conversion. regulate does not depend on it, and any other estimator works the
same way ([design decision 19](../design.md)).

Two things are easy to get wrong:

- **Predict with the saturated command.** The filter's model has to see the force the actuator
  gives. `update` returns the command after saturation, so pass that on.
- **Use the same model and period** in both. `DiscreteStateSpace` has the $A$, $B$ and $C$ that the
  filter needs.

## Example

A 1 kg cart moves 1 m, and only its position is measured, with 2 cm of noise
(`regulate-examples/examples/lqg.rs`). The filter is built from the regulator's own model:

```rust
--8<-- "regulate-examples/examples/lqg.rs:filter"
```

Each period: update the filter, control on its mean, predict with the command.

```rust
--8<-- "regulate-examples/examples/lqg.rs:loop"
```

![Noisy position measurements, the cart position under LQG, and the force with and without the filter](../examples/figures/lqg.svg)

| Velocity from | RMS force while holding still | Worst position error |
|---|---:|---:|
| Kalman filter | 0.017 N | 4 mm |
| Finite difference of the measurement | 4.324 N | 173 mm |

Both rows use the same LQR gain and the same noise. Differencing a 2 cm noise over a 10 ms period
gives a velocity error of about 3 m/s, so the force jumps between its 5 N limits. The filter gets
the velocity from the model and the commands, and holds the cart to within 4 mm, a fifth of the
sensor's own noise.

```sh
cargo run -p regulate-examples --example lqg
```

**Worked example:** [cart-pole](../examples/cart-pole.md), balancing on an estimate.
