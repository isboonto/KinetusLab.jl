# Stable API

KinetusLab.jl follows semantic versioning from 1.0 on. The names on this page are **frozen**: from 1.0.0 to the
last 1.x release they keep their meaning and their arguments, so a lab sheet or a script written for 1.0 runs
unchanged on every 1.x. New keywords and new methods may be added; nothing on this page is removed or renamed before
2.0. The 1.0.0-beta releases are the last chance to change them.

## The frozen names

| Name | What it is |
|---|---|
| `Plant` | a MuJoCo model as a control block with named inputs and outputs |
| `simulate` | the nonlinear run, with or without a controller (its keywords included) |
| `animate!` | a run shown in the KinetusLab app's 3-D view and plots |
| `linearize` | A, B, C, D about an operating point (`ss(lin)` with ControlSystemsBase) |
| `PID`, `StateFeedback`, `DiscreteController` | the ready-made controllers |
| `frf`, `FRF` | the measured frequency response: `freqs` and `G.f` in Hz, `w = …` and `G.w` in rad/s |
| `write_csv` | a run as CSV with its `#` header: `write_csv(res, path)` and `write_csv(path, res)` both work |
| `lab_model`, `lab_design` | models (and their controllers) saved in the KinetusLab app |
| `lab_linearize` | a whole KinetusLab diagram (mechanism and signal blocks) linearised about its operating point |
| `connect_lab` | the link to the running KinetusLab app |
| the plot recipes | `plot(r)` and `plot(runs)` of runs, `stepplot`, `impulseplot`, `paper_theme` and the Bode, margin, Nyquist, root-locus and pole-zero plots for ControlSystemsBase systems (with Makie) |

The other exported names (the signals `chirp`, `prbs`, `multisine`, the model queries such as `joint_names`,
`set_param!`, …) are documented and kept, but may still gain or change details in a 1.x release; such a change is
listed in the release notes.

**Not frozen:** the matrix fields of a `SimResult` (`r.y`, `r.u`, `r.ua`, `r.ym`) and of a `LinearModel` may change
shape or gain columns. Read signals by name where you can (`r.output_names`, `r.input_names`, `plot(r; outputs = …)`),
or check `size` before you index. The text of `r.info` and of the CSV `#` header can also grow.

## Names that are not exported

The generic low-level names `Model`, `Data`, `step!`, `reset!`, `field` and `sensor` are **not exported**, because
other packages export the same names (ModelingToolkit, DifferentialEquations, JuMP). They are still there; write them
qualified:

```julia-out
using KinetusLab
import KinetusLab as KL
m = load_model("models/msd.xml")
d = KL.Data(m)
KL.step!(d)
sim_time(d)
```

Chapter 10 uses them this way.

## In a ModelingToolkit or Dyad course

ModelingToolkit also exports `linearize`, and the SciML packages export `step!`. When
KinetusLab.jl is used next to them, load it under a short name and write every KinetusLab name with it:

```julia-norun
using ModelingToolkit
import KinetusLab as KL

p = KL.Plant(KL.load_model("models/cartpole.xml"))
lin = KL.linearize(p)              # KinetusLab's, next to ModelingToolkit's linearize
r = KL.simulate(p, KL.PID(kp = -60, ki = -40, kd = -8, N = 50, Ts = 0.004); T = 3, qpos = [0, 0.15])
KL.write_csv("run.csv", r)
```

With `using KinetusLab` and another package that exports the same name, Julia refuses the bare name (`WARNING: both
… export "linearize"`) until you qualify it.
