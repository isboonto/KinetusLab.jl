# Low-level MuJoCo access

`simulate` covers most needs. When you want to step the simulation yourself (your own loop, a special experiment,
an animation), use a model's `Data` directly. These functions follow MuJoCo's C API closely.

The generic names of this chapter, `Model`, `Data`, `step!`, `reset!`, `field` and `sensor`, are **not exported**,
because other packages (ModelingToolkit, DifferentialEquations, JuMP) export the same names. Write them qualified:
`KinetusLab.step!(d, u)`, or shorter after `import KinetusLab as KL`: `KL.step!(d, u)`, as below. The other functions
here (`qpos`, `set_qpos!`, `forward!`, …) are exported.

## Model and data

- A `KL.Model` (MuJoCo's `mjModel`) holds the constant description: bodies, joints, masses, the time step.
- A `KL.Data` (MuJoCo's `mjData`) holds one simulation state: time, positions, velocities, controls, sensors.

```julia-out
using KinetusLab
import KinetusLab as KL
m = load_model("models/cartpole.xml")
d = KL.Data(m)
KL.reset!(d)                       # the model's qpos0 at rest (or KL.reset!(d; keyframe = "name"))
set_qpos!(d, [0.0, 0.1])           # x = 0 m, θ = 0.1 rad
forward!(d)                        # compute sensors and positions, without advancing time
KL.sensor(d, "theta")
```

## Stepping

`KL.step!(d, u)` advances one physics time step with the controls u (MuJoCo's `mj_step`). A hand-written loop with a PD
controller on the angle (pushing the cart in +x tips the pole towards −θ, so u = +80θ + 10θ̇ pushes it back):

```julia-out
KL.reset!(d); set_qpos!(d, [0.0, 0.05]); forward!(d)
for k in 1:500                                  # 500 × 2 ms = 1 s
    u = clamp(80 * KL.sensor(d, "theta") + 10 * qvel(d)[2], -20, 20)
    KL.step!(d, [u])
end
sim_time(d), qpos(d)
```

```julia
@assert abs(qpos(d)[2]) < 0.05 #hide
```

Inside such a loop:

| Read | Write |
|---|---|
| `sim_time(d)`, `qpos(d)`, `qvel(d)`, `act(d)`, `ctrl(d)` | `set_qpos!(d, v)`, `set_qvel!(d, v)`, `set_act!(d, v)`, `set_ctrl!(d, u)` |
| `qacc(d)`, `sensordata(d)`, `KL.sensor(d, name)` (valid after `KL.step!` or `forward!`) | `set_state!(d; qpos, qvel, act, time)` |

With a `Plant`, `read_outputs(p, d)` returns its outputs and `write_inputs!(p, d, u)` writes its inputs.

## Any MuJoCo field

`KL.field(m, name)` reads any field of `mjModel` (and `KL.field(d, name)` of `mjData`) by its C name, as a copy of the right
shape:

```julia-out
KL.field(m, :body_mass)            # one value per body (the world first)
```

```julia-out
KL.field(m, :actuator_gear)        # nu × 6
```

`fieldnames_mj(:model)` (or `:data`, `:option`) lists every field with MuJoCo's one-line description. `field_ptr`
gives the raw pointer, for the rare case where you must write a field that `set_param!` does not offer; afterwards the
model may need MuJoCo's derived constants recomputed, which `set_param!` does for you.

## Physics options

```julia-out
set_option!(m, :integrator, :implicitfast)
integrator(m)
```

`set_timestep!(m, h)` changes the time step. Each change goes into the model's log (`m.changes`), like a parameter
change.
