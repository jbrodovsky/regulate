# Control allocation

Shares a demanded force or moment among more actuators than there are axes.

## Theory

A vehicle with more actuators than controlled axes, $M > N$, has many commands that produce the
same virtual command: $B u = \nu$ with $B \in \mathbb{R}^{N \times M}$ of full row rank has an
$(M - N)$-dimensional family of solutions. Without limits, the minimum-norm one is the
Moore-Penrose pseudo-inverse, $u = B^{+} \nu = B^\top (B B^\top)^{-1} \nu$. Actuator limits
bound $u$ to a box, whose image under $B$ is the attainable set, a polytope. A $\nu$ inside it
can be met within the limits, though the pseudo-inverse may still pick a $u$ outside them; a
$\nu$ outside it cannot be met at all, and the allocator has to decide which axes to give up.
Posed as a constrained least-squares problem, both cases are solved exactly by an active-set
method (Härkegård, 2002).

## In regulate

The `allocation` module maps a virtual command $\nu$ (forces and
moments) to $M$ actuators through the effectiveness $B$, with $B u = \nu$ and per-actuator
limits:

| Function | Handles limits | Cost | When $\nu$ is unattainable |
|---|---|---|---|
| [`pseudo_inverse`](https://docs.rs/regulate/latest/regulate/allocation/fn.pseudo_inverse.html) | no | lowest | n/a |
| [`redistributed_pseudo_inverse`](https://docs.rs/regulate/latest/regulate/allocation/fn.redistributed_pseudo_inverse.html) | clamps and re-solves | low | clamped best effort |
| [`weighted_least_squares`](https://docs.rs/regulate/latest/regulate/allocation/fn.weighted_least_squares.html) | exactly (active set) | highest | trades axes by $W_\nu$ |

Weighted least squares solves

$$
\min_{u_{\min} \le u \le u_{\max}} \lVert W_u (u - u_p) \rVert^2 + \gamma \lVert W_\nu (B u - \nu) \rVert^2
$$

with a large $\gamma$ so meeting $\nu$ dominates, and $u_p$ a preferred (trim) command. See
[benchmarks](../benchmarks.md) for what each costs per step.

Both pseudo-inverse methods return `InvalidParameter` when $B$ doesn't have full row rank, which can
happen when an actuator fails. Weighted least squares still gives a best effort then.

Keep $\gamma W_\nu^2 / W_u^2$ at or below $10^{12}$ in `f64` and $10^5$ in `f32`. Far above that the
actuator weights are lost to rounding, and the solver returns `NotConverged`.

## Example

A flying wing has four elevons for two axes, roll and pitch
(`regulate-examples/examples/allocation.rs`). It holds a pitch command of 3 rad/s² while the roll
command grows from 0 to 9 rad/s²:

```rust
--8<-- "regulate-examples/examples/allocation.rs:allocate"
```

![Achieved roll and pitch against demanded roll for three allocators](../examples/figures/allocation.svg)

- Up to 4.7 rad/s² no elevon is at its limit, and all three agree.
- **Pseudo-inverse, clamped.** Beyond that the outer elevon saturates, and its share is lost. Both
  axes fall short, although the inner elevons still have room.
- **Redistributed.** Gives the lost share to the elevons that are still free, and meets every demand up
  to 6.5 rad/s², the edge of the attainable set. Past the edge it is erratic: which elevons it
  has clamped changes with the demand, and the pitch jumps with it.
- **Weighted least squares.** Meets the same demands, and past the edge it does what the weights
  say: pitch is held at 3 rad/s², and roll stops at 6.5 rad/s².

```sh
cargo run -p regulate-examples --example allocation
```

**Worked example:** [aircraft pitch](../examples/aircraft.md), with a failed surface.
