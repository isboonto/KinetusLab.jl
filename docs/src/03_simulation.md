# Simulation

## Running a model

`simulate(p, controller; T)` runs MuJoCo's **nonlinear** simulation of the plant `p` for `T` seconds. Every `Ts`
seconds it calls the controller with the time and the measured outputs, `u = controller(t, y)`, and holds `u` until
the next call (a zero-order hold, as in a digital controller).

The controller can be:

| `controller` | What the plant gets |
|---|---|
| nothing (left out) | zero input: the free response |
| a vector, e.g. `[1.0]` | a constant input |
| `step_input(1.0; t0 = 0.5)` | a step of 1 at t = 0.5 s |
| a function `(t, y) -> u` | anything you write: an open-loop signal (ignore `y`) or feedback |
| `PID(…)`, `StateFeedback(…)`, … | the built-in controllers of chapter 5 |
| `multisine(…)`, `prbs(…)`, `chirp(…)` | the excitation signals of chapter 6 |

A step of 1 N on the mass-spring-damper (m = 1 kg, k = 40 N/m, c = 2 N·s/m):

```julia-out
using KinetusLab
p = Plant(load_model("models/msd.xml"))
r = simulate(p, step_input(1.0); T = 6)
```

Check it against the theory. The final value is F/k = 1/40 = 0.025 m. The damping ratio is ζ = c/(2√(km)) = 0.158, so
the overshoot is e^(−ζπ/√(1−ζ²)) = 60.5 %:

```julia-out
xmax = maximum(r["x"])
overshoot = (xmax - 0.025) / 0.025 * 100
```

```julia
@assert abs(overshoot - 60.5) < 0.2 #hide
@assert abs(r["x"][end] - 0.025) < 0.002 #hide
```

To plot a run, load a Makie package (chapter 7) and call `plot(r)`: one panel per unit, with t [s] on the
horizontal axis.

```julia
using CairoMakie            # GLMakie opens a window instead
fig = plot(r)
#figure msd_step Step response of the mass-spring-damper to a 1 N step: x settles at F/k = 0.025 m after a 60 % overshoot.
```

## The timing of the loop

The physics runs at the model's time step `m.timestep` (h). The controller runs every `Ts` seconds:

- `Ts` defaults to the controller's own sample time (a `PID`'s `Ts`), else to the physics time step.
- `Ts` should be a whole multiple of the time step; otherwise you get a warning, and the controller runs every
  `round(Ts/h)` steps.
- A controller built for another `Ts` than the one it would run at is an error, because its integrator and
  derivative would be wrong.

```eq
physics: every h = m.timestep        controller: every Ts = k·h,  u held in between
```

## The result

`simulate` returns a `SimResult`. Its fields:

| Field | Size | What it holds |
|---|---|---|
| `t` | N | the sample times [s] |
| `y` | N × outputs | the true outputs |
| `u` | N × inputs | the inputs as applied, clamped to each actuator's `ctrlrange` as MuJoCo clamps them |
| `ua` | N × inputs | the actuator force MuJoCo applied (after a force limit) |
| `ym` | N × outputs | what the controller measured (with noise; empty without) |
| `qpos`, `qvel` | N × nq, N × nv | the whole state |
| `output_names`, `input_names` | | the signal names |
| `info` | | how the run was made: model, its changes, h, Ts, integrator, seed, initial state, note |

Read one signal by name, or interpolate at any time:

```julia-out
r["x"][1:3]          # an output (or input) by name: a vector over r.t
```

```julia-out
r(1.0)               # all outputs at t = 1 s (linear interpolation)
```

```julia-out
r(0:0.5:2, "x")      # one signal at several times
```

## Initial state

A run starts from the model's `qpos0` at rest. Change it with keywords:

- `qpos = […]`, `qvel = […]`, `act = […]`: the initial positions, velocities and activations;
- `keyframe = "name"` (or a number): a keyframe stored in the MJCF.

```julia-out
pc = Plant(load_model("models/cartpole.xml"))
r2 = simulate(pc; T = 0.5, qpos = [0.0, 0.1], qvel = [0.0, 0.0])
r2.info["qpos0"]
```

## Disturbances, noise and delay

A real loop is not perfect. `simulate` can add the usual imperfections:

| Keyword | Effect |
|---|---|
| `disturbance = t -> [...]` | an input disturbance, added to `u` at every physics step |
| `output_disturbance = t -> ...` | a signal added to what the controller measures |
| `noise = σ` | white Gaussian measurement noise of standard deviation σ (one number, or one per output) |
| `seed = n` | makes the noise repeatable (the seed is recorded in `info`) |
| `delay = n` | applies each controller output n controller calls later (n·Ts) |

`r.y` stays the true output and `r.ym` is the measured one. With `noise = 0` and `delay = 0` the run is identical to
one without them.

```julia-out
ctrl = (t, y) -> [-20 * y[1]]                    # a P controller on x
rn = simulate(p, ctrl; T = 2, noise = 0.001, seed = 7, disturbance = t -> [t > 1 ? 0.5 : 0.0])
size(rn.y), size(rn.ym)
```

!!! note "Without delay"
    Without `delay`, `u` acts in the same step in which it is computed from `y`. This is what KinetusLab
    does: a ▶ Run of a KinetusLab diagram equals `simulate` with `Ts` = the time step.

## When a run diverges

When the state becomes NaN or infinite, or the accelerations become huge, MuJoCo resets the simulation. `simulate` then
stops at the last good sample and warns once ("MuJoCo reset the simulation at t = … s"). Pass `on_diverge = :error`
to get an exception instead, for example in a Monte-Carlo loop where a failed run must not go unnoticed.

## When a cart reaches the end of its track

The cart-pole runs on a track that ends at x = ±5.86 m. A run stops there with a warning, as in the app, because the
equations do not describe hitting the end. `track_end = :ignore` lets the cart run on. Your own model can mark a track
too, with `<custom><numeric name="travel_x" data="-5.86 5.86"/></custom>` for a joint named `x`.

## Following a run as it happens

- `record = (t, y, u) -> …` is called at every physics step with the outputs and the applied inputs.
- `callback = (t, d) -> …` is called at every physics step with the MuJoCo `Data`; return `:stop` to end the run.
- `animate!(lab, p, controller; T)` shows the run live in the KinetusLab app (chapter 8).

## Saving a run

`write_csv(r, "run.csv")` writes `t`, the outputs and the inputs (and the applied forces and measured outputs when they
differ), with numbers that read back exactly. The file starts with `#` lines that say how the run was made:

```julia-out
path = write_csv(rn, joinpath(tempdir(), "run.csv"))
print(join(first(readlines(path), 7), "\n"))
```

To read it back: Julia `readdlm(path, ','; header = true, comments = true)` (`using DelimitedFiles`), MATLAB
`readtable("run.csv", "CommentStyle", "#")`, or pandas `pd.read_csv("run.csv", comment="#")`. The app's *💾 Export
CSV* writes the same format.
