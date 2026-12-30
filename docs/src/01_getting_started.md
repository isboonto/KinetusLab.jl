# Getting started

## Where to write Julia

There are three ways to use the package. All three run the same code.

| Where | When to use it |
|---|---|
| **Julia Editor** (comes with KinetusLab) | The usual way in the course. It has an editor, a command window, a file browser and a workspace list, like MATLAB. Open it from KinetusLab's *Windows* menu or from the Start menu. |
| **Pluto notebooks** (Julia Editor's *Pluto* mode) | Lab sheets and reports that mix text, code and figures. |
| **Any Julia REPL** (Julia 1.10 or newer) | When you already use Julia, VS Code or Jupyter. |

When you install KinetusLab, the installer also installs its own Julia with KinetusLab.jl, ControlSystemsBase,
GLMakie and CairoMakie, so Julia Editor works with no setup and no internet connection.

**In Julia Editor:**

- **▶ Run** (F5) runs the whole file. **Ctrl+Enter** runs the section the cursor is in (a section starts at a line
  `## …`), and **F9** runs the selected lines.
- *File ▸ Examples* opens the seven numbered example scripts of the package, from `01_basics.jl` to
  `07_identification.jl`. Each one builds on the one before.
- The command window keeps your variables, so you can look at a result after a script has run.

## Set up your own Julia (optional)

You need this only when you do not use the Julia that comes with KinetusLab.

1. Install Julia 1.10 or newer (1.11 or newer for the package's `examples` environment and its tests).
2. Tell the package where MuJoCo 4.1.0's `mujoco.dll` is. It looks in this order:
   1. the `MUJOCO_LIB` environment variable (the full path of the dll);
   2. `MUJOCO_DIR` (the MuJoCo folder, which contains `bin\mujoco.dll`);
   3. the package's own `lib` folder;
   4. the copy next to the source of the KinetusLab app: `..\mujoco_lab_rs\third_party\mujoco-4.1.0\bin`;
   5. an installed KinetusLab: `%LOCALAPPDATA%\Programs\KinetusLab` (installed just for you, the default) or
      `%ProgramFiles%\KinetusLab`.
3. Add the package to your environment:

```julia-norun
using Pkg
Pkg.develop(path = "C:/path/to/KinetusLab.jl")
```

Any MuJoCo version other than 4.1.0 is refused, because the package reads MuJoCo's data structures at fixed positions.
You can also load a library yourself with `load_library!("C:/path/to/mujoco.dll")`.

## Your first script

Load the package and check that it found MuJoCo:

```julia-out
using KinetusLab
mujoco_version()
```

The package comes with three small models in its `models` folder: a mass-spring-damper (`msd.xml`), a cart-pole
(`cartpole.xml`) and a Furuta pendulum (`furuta.xml`). Load the cart-pole and look at it:

```julia-out
m = load_model("models/cartpole.xml")
```

```julia-out
println("joints:    ", joint_names(m))
println("actuators: ", actuator_names(m))
println("sensors:   ", sensor_names(m))
println("state:     ", state_labels(m))
```

Turn it into a block with an input (the force on the cart) and outputs (the sensors), and let the pole fall from
0.1 rad:

```julia-out
p = Plant(m)
r = simulate(p; T = 1.0, qpos = [0.0, 0.1])
r["theta"][end]
```

After one second θ is about 2.3 rad: the pole has fallen past horizontal (nothing stops it, because the model has no
contacts). Upright is unstable; chapter 5 balances the pole with a controller.

```julia
@assert 2.0 < r["theta"][end] < 2.5 #hide
```

!!! tip "Paths"
    The examples in this manual run in the package folder, so `"models/cartpole.xml"` is enough. In your own
    script, give the full path, or use `joinpath(@__DIR__, "cartpole.xml")` for a file next to the script.

## Help and examples

- `?name` shows the help of any function, for example `?simulate`. The function reference at the end of this
  manual has the same text.
- `names(KinetusLab)` lists every exported name.
- The example scripts in the package's `examples` folder (*File ▸ Examples* in Julia Editor):

| Script | What it shows |
|---|---|
| `01_basics.jl` | Load a model, look at it as a block, simulate, linearise |
| `02_pid_balance.jl` | A PID that balances the cart-pole |
| `03_lqr_controlsystems.jl` | An LQR designed with ControlSystemsBase |
| `04_your_model.jl` | Your own MJCF model |
| `05_furuta.jl` | The Furuta pendulum: LQR and a swing-up |
| `06_plots.jl` | The figures (Makie) |
| `07_identification.jl` | Identification and parameter studies |
