# Working with the KinetusLab app

The KinetusLab app and the Julia package work together in three ways:

1. Julia **uses models** made in the app (the block diagram, the Model Editor).
2. The app **shows what Julia computes**: Julia simulates, the app's 3-D view and plots show it (`connect_lab`).
3. Every analysis in the app's Analysis window **shows the Julia commands** that give the same result.

## Models from the app

In KinetusLab's diagram or the Model Editor, *➕ Add to system list* saves the model in your user folder
(`%APPDATA%\KinetusLab\user_models`). Julia finds it by name:

```julia-norun
lab_models()                        # ["my_furuta", …]
p = Plant(lab_model("my_furuta"))
```

**Model parameters.** A KinetusLab diagram can have model parameters (*Model settings ▸ Model parameters*), for
example a spring constant `k` used in several blocks. `lab_model(name; k = 20)` builds the model again with another
value: the app evaluates every field expression as KinetusLab does (derived parameters too), without opening a
window, and Julia loads the result. The change is logged in the model (`m.changes == ["k 8 → 20"]`), so a run's `info`
and CSV header list it.

`lab_design(name; …)` also gives the diagram's controller (its signal blocks, as a `BlockController`), so a
KinetusLab diagram can run in a parameter loop in Julia:

```julia-norun
for k in (8, 20, 40)
    m, make = lab_design("msd_params"; k)
    p = Plant(m)
    ctrl, q0, v0 = make(p, m.timestep)         # the controller and the initial state of the joint blocks
    r = simulate(p, ctrl; T = 80, Ts = m.timestep, qpos = q0, qvel = v0)
    println("k = $k: x(T) = ", r.y[end, 1])
end
```

With `Ts` equal to the physics time step, the run is identical to KinetusLab's ▶ Run. KinetusLab also
writes the controller as a file, `<model>_controller.jl`: `make = load_controller(file)` gives the same `make` function.

**Circuits.** A diagram with blocks from the Electrical library (resistors, capacitors, inductors, sources, sensors,
the Electromechanical Converter of a DC motor) is exported the same way. The controller file holds the circuit as
KinetusLab reduces it, `A_c, B_c, C_c, D_c` (states: capacitor voltages and inductor currents), and steps it exactly
with `KinetusLab.zoh(A_c, B_c, Ts)`. Its runs equal ▶ Run, and `lab_linearize` includes the circuit's states, e.g. the
DC motor's electrical pole.

**The controller file takes the model parameters too.** A diagram's `<model>_controller.jl` (from *Export as Julia
code*, `lab_design` or `lab_controller`) has the model parameters as keywords of `make`, so a sweep needs no
KinetusLab after the export:

```julia-norun
m, make = lab_design("msd_params")            # once (or load_controller on an exported file)
p = Plant(m)
for k in (8, 20, 40)
    ctrl, q0, v0 = make(p, m.timestep; k)     # the Gain 1/k follows, and so does the spring in p's model
    r = simulate(p, ctrl; T = 80, Ts = m.timestep, qpos = q0, qvel = v0)
end
```

Signal-block fields that use a parameter are Julia expressions in the file (`Gain = (1/P_k) * F`); mechanism fields
(masses, springs, dampers, lengths, offsets) are written back into the plant's MJCF, which is compiled again and
copied into `p.model` (its time step and integrator stay). The run is the same, bit for bit, as `lab_design` with
those values; `p.model.changes` lists them ("k 8 → 20"). A field the file cannot recompute (one set inside a masked
subsystem, an MPC design, a rotation angle) is an error that names it and points to `lab_design`.

**The whole diagram, linearised.** `linearize(p)` sees the plant alone. `lab_linearize(name)` linearises the
**whole** KinetusLab diagram: its mechanism and its signal blocks (controllers, filters, gains), with every loop closed
as drawn, about the point where the diagram settles with its sources held at their t = 0 values. It runs
`kinetuslab.exe --linearize` with no window, so the numbers are those of the app's Linearisation page. The inputs are
source blocks and the outputs Scope signals, by name; model parameters are keywords, as for `lab_design`:

```julia-norun
using KinetusLab, ControlSystemsBase
lin = lab_linearize("cruise_control_p"; inputs = "SetSpeed_mph")   # Lab 1b
lin.info["text"]        # "Operating point: … (after 4.32 s): Speed_mph = 44.09 mph."
G = ss(lin)             # SetSpeed_mph → Speed_mph, loop closed
poles(G)                # 0 (the car's position, not seen by the output) and −1.2685 = −(b + 2.237·Kp)/m
lab_linearize("cruise_control_p"; inputs = "SetSpeed_mph", b = 300).y_op   # [39.43]: another model parameter
```

A Saturation or PID limit that the operating point sits on is named in `lin.info["active_limits"]`, with a
warning: the loop is open through it in the linear model. Coulomb friction, end stops and force limits are left out,
as in MATLAB's `linearize`; `lin.info["left_out"]` says so, also with a warning. When nothing moves with the sources
held, the point is the joints' initial positions; a diagram that never settles is taken with every joint at 0. Relay, MPC and Julia Function blocks have no linear model
(an error says so).

**Export as Julia code** (*File* menu) writes `<model>.jl`, `<model>.xml` and `<model>_controller.jl` into a folder
`<model>_julia`, with a `Project.toml` and `Manifest.toml` cut down from the KinetusLab.jl environment the app used to what
the script needs (KinetusLab and GLMakie, with the same versions) and a copy of
KinetusLab.jl itself in `KinetusLab.jl/` (with the MuJoCo library in `KinetusLab.jl/lib`, about 7.5 MB in all). The
folder is a self-contained Julia environment with relative paths only: `julia --project=. <model>.jl` in it runs with
exactly the package versions it was made with, wherever the folder is moved. On another PC, run
`julia --project=. -e "using Pkg; Pkg.instantiate()"` once first (it downloads GLMakie and what it needs; with a
Julia version other than the Manifest's `julia_version`, use `Pkg.resolve()`). The plots use each signal's line style,
width, colour and legend name from the Scope's *Edit plot*.
The first run in a new folder precompiles its copy of KinetusLab.jl (under a minute).

## The app as a 3-D viewer and plotter

Start the KinetusLab app, then connect from Julia Editor, a Pluto notebook or any REPL:

```julia-norun
lab = connect_lab()                 # prints which app it reached and the model it shows
m   = lab_model(lab)                # the model the app shows
pid = PID(kp = 100, ki = 150, kd = 8, r = 0.1, Ts = 0.001)
r   = animate!(lab, Plant(m), pid; T = 5)      # live in the app's 3-D view, plotted as it runs
```

| Function | What the app does |
|---|---|
| `animate!(lab, p, ctrl; T, speed = 1)` | simulates in Julia and shows the run live, paced to real time × `speed`; then the full result |
| `show!(lab, r)` | replays a finished run in 3-D and plots it (`play = false` waits for ▶ Play) |
| `show!(lab, r2; label = "kd = 3", color = :red, clear = false)` | adds a second run beside the first, in one colour |
| `show_model!(lab, m)` | shows another model on every page (a changed model is saved first) |
| `lab_plot!(lab, t, v; name = "e", panel = :u)` | plots any signal in the upper (`:y`) or lower (`:u`) graph |
| `frame!(lab, d)` | shows one state of a MuJoCo `Data` |
| `status!(lab, "done")` | writes in the app's status bar |
| `lab_timing(lab)` | the simulation time `T` and sample time `Ts` set in the app |

**`animate!` in detail.**

- It takes the same keywords as `simulate`, plus `speed` and `fps`.
- `T` and `Ts` given to `animate!` are used. Without them, `T` is the app's simulation time and `Ts` the controller's
  own sample time, else the app's; one line says which values were used.
- At the end it prints the real-time factor it achieved. The first call compiles, so run it twice before you judge
  the speed.
- References of a `PID`, `Decentralized` or `DiscreteController` are drawn dashed beside their outputs. Your own
  controller can report its references with `reference_signals` and its inner signals with `probes`:

```julia-norun
mutable struct MySMC; s::Float64; eta::Float64; end
(c::MySMC)(t, y) = (c.s = y[2] + 5y[1]; c.eta += 0.01abs(c.s); [-c.eta * sign(c.s)])
KinetusLab.probes(c::MySMC) = (["s", "eta"], [c.s, c.eta])     # plotted in the app too
```

The app's ■ Stop ends a run early; the result so far is returned.

## The Analysis window's Julia commands

Each analysis in the app's Analysis window has a folded **⨍ Julia commands** box. It holds the Julia code that
gives the same result, and the app saves it as a file next to your scripts. *Open in Julia Editor* opens that
file; 📋 Copy puts it on the clipboard.

| Analysis | File | What the commands do |
|---|---|---|
| Response, Whole diagram, Time | `<model>_response.jl` | load the model and the diagram's controller files (`load_model`, `include`), step each source in turn with `simulate`, print the step metrics |
| Response, Whole diagram, Bode | `<model>_bode.jl` | the same files; at each ω a `simulate` run and a least-squares sine fit, the matrix of gains, `svdvals` for σ |
| Linearisation (linear model) | `<model>_linear.jl` | `ss(A, B, C, D)`, then `poles`, `minreal(tf(sys))`, G(0), `tzeros`, the RGA, the PBH test and `c2d` |

The Linearisation commands use ControlSystemsBase, the MATLAB-style toolbox bundled in the `examples`
environment. Two points where they differ from the shortest call:

- **G(0) entry by entry.** When A has a pole at s = 0 (a free cart, an integrator), `dcgain(sys)` returns Inf
  for every entry. The commands take `dcgain(minreal(sys[i, j]))` for each entry instead, so an entry that does
  not see the pole keeps its finite value, as on the page.
- **Controllability by modes.** `rank(ctrb(sys))` is unreliable when A has entries of very different sizes (on
  the two-link arm's closed loop it says 5 of 8). The commands use the PBH test instead: λ is controllable when
  rank [λI − A, B] = n, observable when rank [λI − A; C] = n.

```julia-norun
using ControlSystemsBase, LinearAlgebra
sys  = ss(A, B, C, D)                     # A, B, C, D as the page shows them
G    = minreal(tf(sys), 1e-4)             # the transfer matrix, entry by entry
tz   = tzeros(sys)                        # where G(s) loses rank (square systems)
G0   = [dcgain(minreal(sys[i, j], 1e-7))[1] for i in 1:size(C, 1), j in 1:size(B, 2)]
RGA  = G0 .* inv(G0)'                     # relative gain array at ω = 0
sysd = c2d(sys, 0.02, :zoh)               # the discrete model a controller sampling every 20 ms sees
```

Up to version 0.10.12 the app could also run its PID in Julia through `KinetusLab.serve()`. That was removed; build the PID in KinetusLab (PID Controller block) or write it in Julia with `PID` and
`animate!`.

## Pluto notebooks

Julia Editor's *Pluto* mode runs Pluto from the package's `pluto` environment. A notebook uses KinetusLab by
activating the `examples` environment in its first cell:

```julia-norun
begin
    import Pkg
    Pkg.activate("…/KinetusLab.jl/examples")
    using KinetusLab
end
```

Every notebook shares that environment (KinetusLab, ControlSystemsBase, GLMakie, CairoMakie), and Pluto's own package
manager is off. To use another package in a notebook, add it to the `examples` environment once.

## MuJoCo's own viewer

`viewer(m)` opens the model in MuJoCo's interactive viewer (`simulate.exe`), in its own window. Julia carries on.
