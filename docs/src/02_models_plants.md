# Models and plants

## Models: MJCF files

The physical part of a system is a **MuJoCo model**, written in MuJoCo's XML format, MJCF. You can get one in three
ways:

- **draw it** as a block diagram in KinetusLab (blocks such as Body, Joint, Motor) or edit it in the Model Editor, then
  use *➕ Add to system list*; Julia loads it with `lab_model("name")` (chapter 8);
- **write it** by hand, like the three models in the package's `models` folder;
- **download it**, for example a robot from MuJoCo Menagerie: meshes and textures are found relative to the file.

`load_model` compiles a file into a `Model`:

```julia-out
m = load_model("models/msd.xml")      # the mass-spring-damper: 1 kg, k = 40 N/m, c = 2 N·s/m
```

A few sizes are properties of the model: the number of position coordinates `nq`, of velocities `nv`, of actuators
`nu` and of actuator activations `na`, and the physics time step `timestep` in seconds.

```julia-out
(m.nq, m.nv, m.nu, m.na, m.timestep)
```

The functions `joint_names`, `joint_types`, `actuator_names`, `sensor_names`, `body_names` and `state_labels` list
what is in the model. `ctrl_range(m)` gives each actuator's input limits (`[-Inf Inf]` when there are none):

```julia-out
mc = load_model("models/cartpole.xml")
ctrl_range(mc)
```

`load_model_string(xml)` compiles MJCF text, which is handy for a small model written inside a script:

```julia-out
pend = load_model_string("""
<mujoco model="pendulum">
  <option timestep="0.001"/>
  <worldbody>
    <body name="rod">
      <joint name="q" type="hinge" axis="0 1 0" damping="0.01"/>
      <geom type="capsule" fromto="0 0 0 0 0 -0.5" size="0.02" mass="0.2"/>
    </body>
  </worldbody>
  <actuator><motor name="tau" joint="q"/></actuator>
</mujoco>""")
joint_names(pend), actuator_names(pend)
```

## Plants: a model as a block

A controller sees a model as a block with **inputs** and **outputs**. `Plant` makes that block:

- the **inputs** are actuators (by default all of them, in model order);
- the **outputs** are what the controller measures (by default the model's sensors, in the order the MJCF lists them;
  when the model has no sensors, the joint positions).

```julia-out
p = Plant(mc)                                       # inputs: force; outputs: the sensors x, theta
```

Choose the outputs with `outputs`. Each one is a sensor name, `"qpos:<joint>"` or `"qvel:<joint>"` (a joint's position
or velocity), or `:state` for the whole state `[qpos; qvel; act]`:

```julia-out
p2 = Plant(mc; outputs = ["theta", "qvel:theta"])
output_labels(p2), output_units(p2)
```

```julia-out
ps = Plant(mc; outputs = :state)
output_labels(ps)
```

!!! warning "The order of the outputs"
    A controller receives the outputs as a vector `y` in the order of `output_labels(p)`: `y[1]` is the first label.
    Check it before you write `output = 1` in a PID or `y[1]` in your own controller. In the cart-pole,
    `Plant(mc)` gives `["x", "theta"]`, but `Plant(mc; outputs = ["theta", "x"])` gives `["theta", "x"]`.

More details:

- A sensor with several values (`framepos`, `gyro`, …) gives the outputs `name[1]`, `name[2]`, ….
- `:state` needs `nq == nv`, so a model with a free or ball joint cannot use it. `linearize` still works for such
  models (chapter 4).
- Actuator-force sensors come after all other sensors, so output 1 is always a measured motion.
- `inputs = ["force"]` (or numbers) picks some actuators. The others get zero.
- `Plant("models/cartpole.xml"; …)` loads the file and makes the block in one step.

## Changing parameters

`set_param!` changes a physical parameter of a loaded model **in place**. MuJoCo's derived constants are recomputed,
so the next `simulate` or `linearize` uses the new value:

```julia-out
mp = load_model("models/cartpole.xml")
set_param!(mp, :body_mass, "pole", 0.2)            # kg; the pole's inertia is scaled with its mass
set_param!(mp, :opt_gravity, [0, 0, -1.62])        # the Moon
mp.changes
```

The keys are:

| Key | Changes | Name |
|---|---|---|
| `:body_mass` | the mass of a body [kg] (its inertia is scaled with it) | body |
| `:dof_damping`, `:dof_frictionloss`, `:dof_armature` | viscous damping, Coulomb friction, armature | joint |
| `:jnt_stiffness`, `:jnt_range` | spring stiffness, joint limits (the limit is turned on) | joint |
| `:actuator_gear`, `:actuator_gainprm`, `:actuator_biasprm` | gear ratio, actuator gain and bias | actuator |
| `:actuator_ctrlrange`, `:actuator_forcerange` | input limits, force limits (`r` for ±r, or `[lo, hi]`) | actuator |
| `:opt_gravity`, `:opt_timestep` | gravity [m/s²], physics time step [s] | none |

Geometry (sizes and positions) cannot be changed this way, because MuJoCo computes the inertias from it when it
compiles the model. Change the MJCF (or a model parameter of a KinetusLab diagram, chapter 8) instead.

`with_params` changes a **copy** and leaves the original as it is. It also works on a `Plant`, which keeps its inputs
and outputs. This makes parameter studies short:

```julia-out
pc = Plant(load_model("models/cartpole.xml"); outputs = :state)
for mpole in (0.05, 0.1, 0.2)
    lin = linearize(with_params(pc; body_mass = "pole" => mpole))
    println("pole mass $mpole kg: unstable pole at ", round(maximum(real, eigvals(lin.A)); digits = 3), " rad/s")
end
```

Every change is logged in `m.changes`. A run of the changed model lists the changes in its `info` and in the header of
its CSV file (chapter 3), so you can always tell which plant produced a result. `save_model(m, "changed.xml")` writes
the changed model as MJCF.

## Units of the outputs and inputs

`output_units(p)` and `input_units(p)` give the physical unit of each signal, as the app shows it: m and rad for slide
and hinge joints, m/s and rad/s for their velocities, N or N·m for actuators. Plots use them on the axes.

```julia-out
output_units(ps), input_units(ps)
```
