# Troubleshooting

| Message or symptom | Why | What to do |
|---|---|---|
| `mujoco.dll` not found | the package cannot find MuJoCo | set `MUJOCO_LIB` to the full path of `mujoco.dll`, or use Julia Editor, which sets it (chapter 1) |
| MuJoCo version … refused | a MuJoCo other than 4.1.0 | use the `mujoco.dll` that comes with KinetusLab |
| `Ts … is not a multiple of the time step` (warning) | the controller cannot run exactly every `Ts` | choose `Ts` = k × `m.timestep`; it then runs every `round(Ts/h)` steps |
| a controller built for another `Ts` … (error) | a `PID` made with one `Ts` was asked to run at another | build the controller with the `Ts` you simulate at, or leave `Ts` out of `simulate` |
| `MuJoCo reset the simulation at t = … s` | the run diverged (NaN, infinite or huge accelerations) | the loop is unstable or a gain has the wrong sign; check the signs, lower the gains or the time step. `on_diverge = :error` makes it an exception |
| the controller acts on the wrong signal | `y[1]` or `output = 1` is not the signal you think | print `output_labels(p)`: the index is the position in that list |
| `StateFeedback`: the plant's outputs are not the model's states | K was designed for `[qpos; qvel; act]` | build the plant with `Plant(m; outputs = :state)` |
| `DimensionMismatch` | a vector has the wrong length (u, K, qpos, …) | `u` needs one value per input; `qpos` needs `m.nq` values |
| `:state` refused | the model has a free or ball joint (`nq ≠ nv`) | pick outputs by name; `linearize` still works |
| the linear model looks wrong | not an equilibrium | check `lin.qacc_norm`; give the right `qpos` and `u` to `linearize` |
| `margin` reports a phase margin above 360° | tiny finite-difference terms in `tf(ss(lin))` | use `tf(lin)` |
| `frf` warns *stuck (friction?)* | Coulomb friction holds the joint at some frequencies | use a larger amplitude, or set `dof_frictionloss` to 0 for a linear study |
| no figure window | GLMakie needs OpenGL | Julia Editor saves the figure as PDF/PNG instead; use CairoMakie and `save` in scripts |
| the first run is slow | Julia compiles functions the first time they run | run it again: the second call is fast. `animate!`'s real-time factor is only meaningful from the second call |
| `could not reach KinetusLab on port …` | `connect_lab` found no app | start the KinetusLab app first; both must use the same port (`MUJOCO_LAB_LINK_PORT`) |
| `using MuJoCoLab` prints a reminder | the package was renamed | write `using KinetusLab`; old scripts keep working for now |

**Getting more information.**

- `r.info` lists how a run was made: model and its changes, h, Ts, integrator, seed, initial state.
- `println(p)` shows a plant's inputs and outputs; `println(lin)` a linear model's sizes and operating point.
- `?name` shows the help of a function.
