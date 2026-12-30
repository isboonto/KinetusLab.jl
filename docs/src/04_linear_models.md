# Linear models

## Linearising a plant

Most controller designs start from a linear model about an **operating point**:

```eq
ẋ = A x + B u,        y = C x + D u
```

where x, u and y are **deviations** from the operating point. `linearize(p)` computes A, B, C and D from MuJoCo's
finite differences of the nonlinear model (the same method as the app's Linearisation page). The operating point is
the model's `qpos0` at rest with zero input, unless you give another one.

In a closed mechanism (a four-bar linkage, a slider-crank) the joints are tied together, so there are fewer states than
joints. `linearize` then keeps the independent joints only, the driven ones first (`lin.state_names` lists them), and
uses the exact constrained equations.

The mass-spring-damper is linear, so its linear model must be exact. By hand, with x₁ = x and x₂ = ẋ:

```eq
A = [0  1;  −k/m  −c/m] = [0  1;  −40  −2],        B = [0;  1/m] = [0;  1]
```

```julia-out
using KinetusLab, LinearAlgebra
p = Plant(load_model("models/msd.xml"))
lin = linearize(p)
lin.A
```

```julia-out
lin.B
```

```julia
@assert maximum(abs, lin.A - [0 1; -40 -2]) < 1e-6 #hide
@assert maximum(abs, lin.B - [0; 1;;]) < 1e-6 #hide
```

The poles are −ζωₙ ± jωₙ√(1−ζ²) with ωₙ = √(k/m) = 6.32 rad/s and ζ = 0.158:

```julia-out
eigvals(lin.A)
```

## What a `LinearModel` holds

| Field | What it is |
|---|---|
| `A, B, C, D` | the continuous-time model (deviations from the operating point) |
| `Ad, Bd` | its zero-order-hold discretisation over one physics time step `dt` |
| `x_op, u_op, y_op` | the operating point |
| `qacc_norm` | ‖q̈‖ at the operating point: ≈ 0 only at an equilibrium |
| `state_names, input_names, output_names` | the signal names |

**The state order** is MuJoCo's, `x = [δq; q̇; act]`: the joint positions (one per degree of freedom), the joint
velocities, then the actuator activations. So the hand-derived A and B of a textbook can be compared entry by entry
(check the order of the joints in `lin.state_names`). C and D follow the plant's outputs.

## Operating points

Give the operating point with the same keywords as `simulate`: `qpos`, `qvel`, `act`, `keyframe`, and the input `u`.
The cart-pole's `qpos0` is upright (θ = 0). Its linear model has one unstable pole:

```julia-out
pc = Plant(load_model("models/cartpole.xml"); outputs = :state)
lin_up = linearize(pc)
lin_up.state_names
```

```julia-out
eigvals(lin_up.A)
```

```julia
@assert abs(maximum(real, eigvals(lin_up.A)) - 3.974) < 0.01 #hide
```

Hanging down (θ = π) the same model is stable, with a pair of poles on the imaginary axis (the model has no damping):

```julia-out
lin_down = linearize(pc; qpos = [0.0, π])
eigvals(lin_down.A)
```

!!! warning "Is it an equilibrium?"
    A linear model is only meaningful about an equilibrium (or when you know why it is not). Check `lin.qacc_norm`:
    it is ≈ 0 at an equilibrium. A pendulum linearised at 30° with zero input is not at rest, and `qacc_norm` says so:

```julia-out
lin_30 = linearize(pc; qpos = [0.0, π / 6])
lin_30.qacc_norm
```

## The whole KinetusLab diagram

`linearize(p)` takes a plant alone. For a model drawn in KinetusLab, `lab_linearize(name)` linearises the whole
diagram (mechanism and signal blocks, loops closed) about its operating point, with the app's own code: see
[The KinetusLab app](08_app.md). It returns a `LinearModel` too, so everything below applies to it.

## Transfer functions and ControlSystemsBase

With ControlSystemsBase loaded, a `LinearModel` becomes a ControlSystems model:

- `ss(lin)`: a `StateSpace` (`ss(lin; discrete = true)` gives the discrete one with `Ad, Bd`);
- `tf(lin)`: a transfer function, cleaned and with the cancellations made, as the app's pages show it; `G[1, 1]` is
  one channel; `tf(lin; discrete = true)` gives G(z), each channel sampled with a zero-order hold (`ss` is exact at a very
  small step, where the coefficients of G(z) lose digits);
- `poles(lin)`, `state_names(lin)`, `input_names(lin)`, `output_names(lin)`.

```julia-out
using ControlSystemsBase
G = tf(lin)                  # x/F of the mass-spring-damper: 1/(s² + 2s + 40)
```

```julia-out
dampreport(G)                # MATLAB's damp: pole, ζ, ωn and τ
```

!!! tip "Use tf(lin), not tf(ss(lin))"
    Finite differences leave tiny terms such as −2·10⁻¹⁴ s³ in `tf(ss(lin))`. Such a term is a zero near 10¹⁴ rad/s,
    which can make `margin` report nonsense (a phase margin of 414°). `tf(lin)` removes them.

From here every ControlSystemsBase function works: `step`, `bode`, `margin`, `lqr`, `place`, `c2d`, `feedback`, … .
Chapter 9 lists them next to their MATLAB names.

## How accurate is it?

- For the cart-pole the linear model matches the analytical one to about 1e-9.
- A and B are the continuous-time Jacobians of the nonlinear model; there is no discretisation error, also for
  actuators with their own dynamics (a DC motor with an electrical time constant).
- The model is valid for small deviations only. Compare a nonlinear run with the linear prediction before you trust
  a design for large motions.

Chapter 12 describes the method in detail.
