# KinetusLab.jl

> **Renamed (2026-12).** This package was `MuJoCoLab.jl`. Write `using KinetusLab`. Scripts and lab sheets with
> `using MuJoCoLab` keep working for now: the `compat/MuJoCoLab` package (in the `examples` and `pluto` environments)
> re-exports everything and prints a one-line reminder.

> **Version 1.0.0-beta.4: the API freeze.** The names that stay fixed through 1.x are listed in the manual's chapter
> *Stable API* (`Plant`, `simulate`, `animate!`, `linearize`, `PID`, `StateFeedback`, `DiscreteController`, `frf`/`FRF`,
> `write_csv`, `lab_model`/`lab_design`, `connect_lab`, the plot recipes). The generic low-level names `Model`, `Data`,
> `step!`, `reset!`, `field` and `sensor` are no longer exported (they clash with ModelingToolkit, the SciML packages
> and JuMP): write `KinetusLab.step!(d, u)` etc., or `import KinetusLab as KL` and `KL.step!(d, u)`. Next to
> ModelingToolkit, load the whole package as `import KinetusLab as KL`. `write_csv(path, res)` now works beside
> `write_csv(res, path)`, and `frf(r; w = …)` takes rad/s.

Part of [KinetusLab](https://isboonto.github.io/KinetusLab/), free for students and teachers; you can support it
through [GitHub Sponsors](https://github.com/sponsors/isboonto).

**The manual:** [`docs/KinetusLab.jl-manual.html`](docs/KinetusLab.jl-manual.html) (also as PDF beside it, and
in the app under *Help ▸ KinetusLab.jl manual*) explains the package step by step, with checked examples and
figures, and has a reference of every exported function. Rebuild it with `julia --project=examples docs/make.jl`.

This package runs MuJoCo models from Julia and lets you put a Julia controller in the loop: you
**build or download the physical part as an MJCF model, then do the control in Julia**.

- **Simulator:** MuJoCo 4.1.0 through its own thin binding (`ccall` into `mujoco.dll`). The struct layout is generated from
  the MSVC-verified layout of the KinetusLab Rust edition.
- **Plant blocks:** a model becomes a block with named inputs (actuators) and outputs (sensors, joint positions/velocities, or the full state).
- **Simulation:** `simulate` runs the nonlinear MuJoCo simulation with a controller in the loop. The controller samples every
  `Ts` with a zero-order hold, as a digital controller would. `Ts` defaults to the controller's own sample time
  (`sample_time(c)`: a `PID`'s `Ts`); a controller built for another `Ts` than the one it runs at is an error, and a
  `Ts` that is not a multiple of the time step gets a warning. `PID(N = 0)` means no derivative filter, as in the app.
- **Linearisation:** `linearize` returns A, B, C, D from MuJoCo's finite differences of the nonlinear model. For the cart-pole
  it matches the analytical model to 1e-9.
- **Controllers:**
  - built in: `PID` (derivative on the measurement, filter, anti-windup), `StateFeedback` and `DiscreteController`;
  - your own: any function `(t, y) -> u`.
- **ControlSystems.jl:** `ss(lin)` gives a `StateSpace`, and `DiscreteController(C, Ts)` runs any ControlSystems controller.
  This works when ControlSystemsBase is loaded (as a package extension).
- **KinetusLab app:** `lab_model("name")` loads a model built in the app (block diagram or Model Editor).
- **Viewer:** `viewer(m)` opens MuJoCo's interactive viewer.

## Setup

1. Julia 1.10 or newer for the package. The `examples` environment (and the test suite, run with
   `julia --project=examples test/runtests.jl`) uses `[sources]`, which needs Julia 1.11 or newer.
2. MuJoCo 4.1.0's `mujoco.dll`. The package looks for it in this order:
   1. the `MUJOCO_LIB` environment variable (full path to the dll);
   2. `MUJOCO_DIR` (the MuJoCo folder, which contains `bin\mujoco.dll`);
   3. the package's own `lib` folder;
   4. the copy vendored in the Rust edition: `..\mujoco_lab_rs\third_party\mujoco-4.1.0\bin`;
   5. an installed KinetusLab: `%LOCALAPPDATA%\Programs\KinetusLab` (installed just for you, the default) or
      `%ProgramFiles%\KinetusLab`.

   You can also call `load_library!("C:/path/to/mujoco.dll")` yourself. Any version other than 4.1.0 is refused, because the
   struct layout is pinned.

```julia
using Pkg
Pkg.add(url = "https://github.com/isboonto/KinetusLab.jl")   # or, from a clone: Pkg.develop(path = "path/to/KinetusLab.jl")
using KinetusLab
mujoco_version()   # v"4.1.0"
```

## Quick tour

```julia
using KinetusLab, LinearAlgebra

m = load_model("models/cartpole.xml")      # any MJCF file
p = Plant(m; outputs = ["theta", "x"])     # inputs: force   outputs: theta, x (in this order)
output_labels(p)                           # ["theta", "x"]: `output = 1` below is the first of these

# open loop
r = simulate(p; T = 1.0, qpos = [0, 0.1])
r["theta"]                                 # a vector over r.t

# linear model about upright
lin = linearize(p)                         # lin.A, lin.B, lin.C, lin.D, lin.Ad, lin.Bd
eigvals(lin.A)                                 # ±3.974, 0, 0

# PID on the pole angle (negative plant gain → negative gains), 250 Hz (Ts: a multiple of the 2 ms step)
pid = PID(kp = -60, ki = -40, kd = -8, r = 0,
          output = 1,  # theta
          Ts = 0.004, umin = -20, umax = 20)
r = simulate(p, pid; T = 5, qpos = [0, 0.15])     # runs at the PID's Ts

# your own controller: any function of time and measurements (y[1] = theta, y[2] = x)
r = simulate(p, (t, y) -> [clamp(70 * y[1], -20, 20)]; T = 2, Ts = 0.004)
```

Check `output_labels(p)` before you pick an `output` or index `y`: the index is the position in that list.
`Plant(m)` without `outputs` uses the model's sensors in the order the MJCF lists them.

When a run diverges (NaN/Inf or huge accelerations), MuJoCo resets the simulation; `simulate`
then stops at the last good sample and warns once ("MuJoCo reset the simulation at t = … s").
Pass `on_diverge = :error` to get an exception instead, e.g. in a Monte-Carlo loop.

The cart-pole runs on a track that ends at x = ±5.86 m: a run stops there with a warning, as in the app
(`track_end = :ignore` lets it run on). The equations are those of a free cart, without an end stop.

### Choosing the ports

```julia
Plant(m; inputs = ["force"], outputs = ["theta", "qvel:x"])   # sensors, "qpos:<joint>", "qvel:<joint>"
Plant(m; outputs = :state)                                    # [qpos; qvel; act] for state feedback
```

- Multi-dimensional sensors (framepos, gyro, …) expand to `name[1]`, `name[2]`, ….
- `:state` needs `nq == nv`, so the model can have no free or ball joints. Use `linearize` for the tangent-space state of
  floating bases.
- `simulate` starts from the model's `qpos0`. Change that with `qpos`, `qvel` and `act`, or start from a keyframe with
  `keyframe = "name"` or `keyframe = 1`.
- `disturbance = t -> [...]` adds an input disturbance at every physics step.
- `r.u` records the inputs as applied, clamped to each actuator's `ctrlrange` the way MuJoCo clamps them.

### With ControlSystems.jl

With ControlSystemsBase loaded, `poles(lin)`, `state_names(lin)`, `input_names(lin)` and `output_names(lin)` also
work on a `LinearModel`. KinetusLab's own name functions are called `state_labels`, `input_labels` and `output_labels`, so
the two packages never clash.

```julia
using KinetusLab, ControlSystemsBase, LinearAlgebra
p   = Plant(m; outputs = :state)
lin = linearize(p)
K   = lqr(ss(lin), Diagonal([10, 100, 1, 1]), fill(0.1, 1, 1))
r   = simulate(p, StateFeedback(K, lin); T = 6, Ts = 0.01, qpos = [0, 0.2])   # x_ref = lin.x_op, u_ff = lin.u_op

s = tf("s")
C = -60 - 40/s - 8s/(0.01s + 1)                                 # any LTI controller from e to u
r = simulate(Plant(m; outputs = ["theta"]), DiscreteController(C, 0.004); T = 3)
```

The columns of `K` follow `linearize`'s state order `[qpos; qvel; act]` (here `x, theta, x_dot, theta_dot`), so the
plant must be `Plant(m; outputs = :state)`, not `Plant(m)` (its sensors, in their own order). `StateFeedback(K, lin)`
remembers the order, and `simulate` stops before the run, printing both orders, when the plant's outputs differ; a `K`
with the wrong number of columns gives a `DimensionMismatch`.

### For MATLAB users

| MATLAB (Control System Toolbox) | Julia (ControlSystemsBase + KinetusLab) |
|---|---|
| `s = tf('s'); G = 1/(s^2+2*s+5)` | `s = tf("s"); G = 1/(s^2 + 2s + 5)` |
| `C = pid(Kp,Ki,Kd,Tf)` | `C = Kp + Ki/s + Kd*s/(Tf*s + 1)` (see the note below) |
| `T = feedback(G*C, 1)` | `T = feedback(G*C)` (`minreal(T)` to cancel) |
| `[y,t] = step(G, 5)` | `y, t, x = step(G, 5)`: `y` is 1×N (outputs × time), so `vec(y)` for a plot |
| `stepinfo(G)` | `stepinfo(step(G, 5))` (from a simulation result). Its final value is the **last sample**, not the limit: simulate long enough, and compare with `dcgain(G)` (for 1/(s²+2s+5) over 5 s: 0.201 against 0.2) |
| `[y,t] = impulse(G, 5)` | `y, t, x = impulse(G, 5; method = :zoh)` (ControlSystemsBase alone needs `method = :zoh`; plain `impulse(G, 5)` asks for ControlSystems.jl), or the formula `y(t) = C·exp(A·t)·B`: `sys = ss(G); [(sys.C * exp(sys.A * t) * sys.B)[1] for t in 0:0.01:5]` |
| `[Gm,Pm,Wcg,Wcp] = margin(L)` | `mg = margin(L)`: 1×1 matrices, so `mg.gm[1]`, `mg.pm[1]`, `mg.wgm[1]`, `mg.wpm[1]` |
| `allmargin(L)` | `margin(L; allMargins = true)` |
| `[mag,ph,w] = bode(G, w)` | `mag, ph, w = bode(G, w)`: 1×1×N, so `vec(mag)` |
| `pole(G)`, `zero(G)`, `dcgain(G)`, `damp(G)` | `poles(G)`, `tzeros(G)`, `dcgain(G)` (a 1×1 matrix), `damp(G)` (the numbers); `dampreport(G)` prints MATLAB's table (pole, ζ, ω in rad/s and Hz, τ) |
| `K = lqr(sys,Q,R)`, `place`, `ctrb`, `obsv`, `c2d(sys,Ts)` | the same names (`c2d(sys, Ts, :zoh)`); `bandwidth` does not exist |
| `linearize(model, io)` (Simulink) | `lin = linearize(Plant(m; inputs, outputs))`, then `ss(lin)` |
| `G = minreal(tf(linsys))` | `G = tf(lin)` (cleaned and cancelled as the app's pages; `G[1, 1]` for one channel). Use `tf(lin)`, not `tf(ss(lin))`: the latter keeps finite-difference terms such as −2·10⁻¹⁴ s³, a zero near 10¹⁴ rad/s that makes `margin` report PM = 414° |
| `figure; bode(G)` | `using GLMakie`, then `bodeplot(G)` (a window; `display(bodeplot(G))` in a script) |
| `margin(L)` (the plot) | `marginplot(L)`: GM and PM marked and in the title |
| `step(G, 5)`, `impulse(G)` (the plots) | `stepplot(G, 5)`, `impulseplot(G)` |
| `nyquist(L)`, `rlocus(L)`, `pzmap(G)` | `nyquistplot(L)`, `rlocusplot(L)`, `pzmap(G)` |
| `hold on; bode(G1, G2)` | `bodeplot([G1, G2]; labels = ["G1", "G2"])` |
| `nichols(L)`, `sigma(G)` | not available: the figures are Makie, and ControlSystems' `nicholsplot` / `sigmaplot` are Plots.jl recipes |
| `plot(t, y)` | `lines(t, y)` (Makie), or `plot(res)` for a MuJoCo run |
| `idinput(N,'prbs')`, `frest.Sinestream`, `chirp` | `prbs(n; Ts)`, `multisine(freqs)`, `chirp(; f0, f1, T)` |
| `tfestimate` / `frestimate` | `frf(res; freqs = u)` (whole periods of a multisine/PRBS; one record for a chirp) |
| `writetable(T, "run.csv")` | `write_csv(res, "run.csv")` (with a `#` header: model, its changes, h, Ts, integrator, seed) |
| `set_param(mdl, 'Mass', '0.2')` | `set_param!(m, :body_mass, "pole", 0.2)`, or `with_params(m; …)` for a copy |
| `print -dpdf fig.pdf`, `exportgraphics` | `using CairoMakie; CairoMakie.activate!(); save("fig.pdf", fig)` (also `.svg`, `.png`) |

ControlSystemsBase's `pid(Kp, Ki, Kd; form = :parallel, Tf)` is **not** MATLAB's `pid(Kp,Ki,Kd,Tf)`: it filters the whole
controller with a second-order filter (denominator `s·(Tf²/2·s² + Tf·s + 1)`), not only the derivative. For MATLAB's
form write it out as above. KinetusLab's own `PID(kp, ki, kd, N = 1/Tf)` is MATLAB's discrete
`pid(Kp,Ki,Kd,1/N,Ts,'IFormula','ForwardEuler','DFormula','BackwardEuler')` (parallel form, not `pidstd`) with the
derivative on `-y`: its set-point response is `Tr = (Kp + Ki/s) * feedback(G, C)`.

### Plots (Makie)

Plots are drawn with [Makie](https://docs.makie.org): **GLMakie** opens each figure in its own window, like a MATLAB
figure (scroll to zoom, right-drag to pan, Ctrl+click to reset), and **CairoMakie** writes vector PDF/SVG for reports
and papers. Both are in the `examples` environment and in the app's installer; KinetusLab itself does not depend on them
(a package extension loads when Makie does). Every figure uses LaTeX (Computer Modern) fonts: loading Makie with
KinetusLab runs `set_theme!(theme_latexfonts())`; run it again after a `set_theme!` of your own.

```julia
using KinetusLab, ControlSystemsBase, GLMakie
s = tf("s"); G = 1 / (s^2 + 2s + 20); L = (40 + 60/s + 2s/(0.01s + 1)) * G
bodeplot(G)                    # |G| [dB] and ∠G [°] against ω [rad/s]
marginplot(L)                  # with GM and PM, like MATLAB's margin(L)
stepplot(feedback(L, 1), 3)    # also impulseplot, nyquistplot(L) (−1 marked), rlocusplot(L), pzmap(G)
r = simulate(Plant(m), ctrl; T = 3)
plot(r)                                                    # one panel per unit (θ [rad], x [m], force [N]), t [s] from 0
plot([r1, r2]; labels = ["kd = −8", "kd = −4"], legend = :outside)  # colour per run, line style per signal, one legend
```

Each function returns the Makie `Figure`: add to it (`ax = content(fig[1, 1]); vlines!(ax, [4.24])`) or save it.
In Julia Editor's command window a figure opens in a window by itself; a script calls `display(fig)` (as
`examples/06_plots.jl` does), and *Julia ▸ Close figures* closes them all. The names are ControlSystems' own
(`bodeplot`, `nyquistplot`, `rlocusplot`, `pzmap`, `marginplot`), drawn by KinetusLab's extension in the app's units;
ControlSystemsBase's own Makie versions stay available as `CSMakie.bodeplot` etc.

**Figures for a paper.** `set_theme!(paper_theme(columns = 1))` gives one journal column (3.5 in = 252 pt wide; 7.16 in
for `columns = 2`) with 9 pt LaTeX fonts; then with CairoMakie `save("fig.pdf", fig)` (vector, fonts embedded) or
`save("fig.png", fig; px_per_unit = 300 / 96)` for 300 dpi. Titles, axis labels and legends of `plot(res)` are LaTeX by
default: `texlabel("Error_MPC [m]")` gives `Error$_{\mathrm{MPC}}$ [m]` (underscores become subscripts, a one-letter or
Greek name such as `theta1` becomes math, units stay upright); a label with `$` in it is kept as written.

**No OpenGL** (an old graphics driver, Remote Desktop, a virtual machine): GLMakie cannot open a window. In Julia Editor's
command window the figure is then saved with CairoMakie as `figure_<n>.pdf` and `.png` in the current folder, with a
message; in your own scripts use `using CairoMakie; CairoMakie.activate!()` and `save`.

`lab_plot!(lab, t, v)` sends a signal to the app's Julia page (it was called `plot!`, which would clash with Makie's;
with Makie loaded `plot!(lab, t, v)` still works, and `KinetusLab.plot!` always does).

### Identification and parameter studies

Three alternative excitations (pick one); each is a function of t and an open-loop input:

```julia
# (a) a multisine: 0.1 … 3 Hz, Schroeder phases (crest factor ≈ 1.7), period 10 s.
#     amplitude is per tone: 30 tones of 0.5 peak at ≈ 3.3 (crest_factor(u.(0:0.001:10)) to check)
u = multisine((1:30) .* 0.1; amplitude = 0.5)
r = simulate(p, u; T = 4 * period(u))
H = frf(r; freqs = u)                          # Y/U over the last 3 whole periods: H.f [Hz], H.w [rad/s], H.mag_db, H.phase_deg

# (b) a maximum-length PRBS: 255 bits, flat spectrum up to ≈ 0.4/Ts
u = prbs(8; Ts = 0.02, amplitude = 0.5)
r = simulate(p, u; T = 4 * period(u))
H = frf(r; freqs = u)

# (c) a chirp (log sweep; kind = :lin for a linear one). It is not periodic: one record, the sweep
#     and then a ring-down (here 10 s) so the output has died away before the run ends
u = chirp(; f0 = 0.1, f1 = 5, T = 20, amplitude = 0.5)
r = simulate(p, u; T = 30)
H = frf(r; freqs = u)                          # method = :record: the DFT bins k/30 s between 0.1 and 5 Hz
```

For a multisine or PRBS `frf` Fourier-analyses the input and the output at the excited frequencies over a whole
number of periods (after a settle time of one period, by default), so there is no leakage; compare it with
`bode(ss(linearize(p)), H.w)`. **Units:** the signal functions and `H.f` use **Hz** (cycles per second, as MATLAB's
`idinput` and `chirp`); `bode`, `H.w`, the app and every Bode axis use **ω in rad/s**, with ω = 2π·f. Printing `H` gives
both ranges. To give the frequencies in rad/s, write `frf(r; w = [1.0, 2.0, 5.0])` instead of `freqs` (never
`freqs = 2π .* …`, which `frf` would read as Hz). For a chirp it takes one DFT ratio Y/U over the whole record with a
rectangular window (`method = :record`); the record must start at rest and end after the output has rung down (a
warning says when it has not). Any other signal is refused with an `ArgumentError`. Warnings also say when the
result is not the plant's linear response: frequencies where the output barely moves (below 1e-3 of the band's median:
*stuck (friction?)*), a model with Coulomb friction (`frictionloss`: the response depends on the amplitude), an input
that does not repeat with the period (a step with `freqs = 0.1:0.1:2` leaks) or does not excite a frequency (`NaN`
there), and a chirp whose sweep runs past the end of the run (its unexcited bins are `NaN`). When a force limit clips
the command, `frf(r; input = :applied, freqs = u)` (or `applied = true`) divides by the force that was applied
(`r.ua`) instead of the command.
On the mass-spring-damper of `models/msd.xml` it agrees with the linear model within 0.001 dB; the phase lags by half
a time step (0.5° at 3 Hz with h = 1 ms) because the input is held over each step.

**Parameters.** `KinetusLab.field(m, :body_mass)` (not exported) returns a copy (a `Vector`, or a `Matrix` with one row per element such as
`KinetusLab.field(m, :actuator_gear)`, `nu × 6`); `field_ptr` gives the raw pointer. `set_param!(m, key, name, value)` changes
the model in place and recomputes MuJoCo's derived constants (`mj_setConst`); `with_params` changes a copy:

```julia
set_param!(m, :body_mass, "pole", 0.2)      # kg; the body's inertia is scaled with it
set_param!(m, :opt_gravity, [0, 0, -1.62])
for mp in (0.05, 0.1, 0.2)                 # the cart-pole's unstable pole for three pole masses
    println(maximum(real, eigvals(linearize(with_params(p; body_mass = "pole" => mp)).A)))
end
```

Keys: `:dof_damping`, `:dof_frictionloss`, `:dof_armature`, `:jnt_stiffness`, `:jnt_range` (by joint),
`:actuator_gear`, `:actuator_forcerange`, `:actuator_ctrlrange`, `:actuator_gainprm`, `:actuator_biasprm` (by
actuator), `:body_mass`, `:opt_gravity`, `:opt_timestep`; another key gives an error that lists these. Geometry
(`geom_size`, `body_pos`) is not offered: MuJoCo computes the inertias from it when it compiles. Every change is
logged in `m.changes`, and a run of the changed model lists them (`info["changes"]`, `# changed:` lines in its CSV).
When a parameter is changed and changed back, the log keeps both lines and adds what they amount to
(`info["net change"]`, `# net change: none`). `save_model(m, "changed.xml")` writes the changed model as MJCF
(MuJoCo's `mj_saveLastXML`), starting with a comment `<!-- saved by KinetusLab.jl from cartpole.xml (sha1 …);
changed: … -->`; `load_model` reads it back into `m.origin`, and a run of that model records it (`info["origin"]`,
`# model saved from:`). `show_model!(lab, m)` saves and shows it as "cartpole (changed)", so the app's 3-D view shows
the plant that ran.

`ctrl_range(m)` gives the control limits; an actuator with only a force limit (KinetusLab's "Torque limit")
gets its force range ÷ gain, with a note. A command beyond a force limit is accepted but not applied: `res.u` holds the
commands, `res.ua` the forces MuJoCo applied (`actuator_force`), and the CSV adds "… (applied)" columns when they
differ.

**A real loop.** `simulate(p, ctl; noise = σ, seed = 1)` adds white noise of standard deviation σ (one number,
or one per output) to what the controller measures, `output_disturbance = t -> …` adds a signal, and `delay = n`
applies each controller output n controller calls later. `res.y` stays the true output and `res.ym` is the measured
one. With `noise = 0` and `delay = 0` the run is bit-identical to one without them, and the same `seed` gives the
same run (the seed is recorded; your own `rng = Xoshiro(1)` works too but is recorded as "user-supplied", and with
neither the run is not repeatable). (Without `delay`, u acts in the same step it is computed from y, as in a KinetusLab diagram, whose ▶ Run equals
`simulate` with `Ts` = the time step.)

**Saving a run.** `write_csv(res, "run.csv")` (or `write_csv("run.csv", res)`: both orders work) writes `t`, the outputs, the inputs (and the applied forces, and the
measured outputs) with the shortest digits that read back exactly, after `#` lines that say how the run was made:

```
# KinetusLab.jl 1.0.0-beta.1 (MuJoCo 4.1.0) · model cartpole (sha1 18578091…) · h = 0.002 s · Ts = 0.01 s · integrator RK4 · record every step · 2026-12-08 20:12 UTC
# changed: body_mass pole 0.1 → 0.2
# controller: PID
# note: PID, kd = -8
# noise σ = 0.001 0.002 · rng: seed 7 (Xoshiro)
# initial state: qpos = [0.0, 0.15] · qvel = [0.0, 0.0]
# columns: t [s], the outputs y (true values), the inputs u (the commands, after ctrlrange), the measured outputs (… measured)
t,x,theta,force,x (measured),theta (measured)
```

The SHA-1 is that of the MJCF text when it was loaded (editing the file later does not change it); `note = "…"` in
`simulate` adds the `note:` line. `info["controller"]` names the controller's type (`PID`, `StateFeedback`,
"function" for a function, "none" for no controller), and a `disturbance` adds "input disturbance: given (function)".
Times are written as k·h with h's digits (`0.009`, not `0.009000000000000001`). The app's 💾 Export CSV (every page, and the diagram's Scopes) writes the same
header format: UTC date, MuJoCo version, integrator spelled "RK4"/"implicitfast", shortest round-trip numbers and a
`columns:` line. To read such a
file: MATLAB `readtable("run.csv", "CommentStyle", "#")`, pandas `pd.read_csv("run.csv", comment="#")`, Julia
`using DelimitedFiles; data, names = readdlm("run.csv", ','; header = true, comments = true)`.
`examples/07_identification.jl` does all of this.

### Furuta pendulum

`models/furuta.xml` is the same rotary inverted pendulum as the app's built-in: one torque, two angles, θ = 0 upright,
torque limited to ±0.5 N·m, with a `"hanging"` keyframe. `examples/05_furuta.jl` goes through four steps:

1. It linearises about upright and hanging, and checks A and B against the hand-derived equations (they agree to 1e-10).
2. It balances the pendulum on the nonlinear model with LQR, then moves the arm to 1 rad.
3. It swings the pendulum up from hanging by energy pumping, `τ ∝ (E − E₀)·sign(θ̇ cos θ)`.
4. It hands over to the LQR within 0.3 rad of upright. With these settings it catches the pendulum after about 1.1 s.

The swing-up controller is a small callable struct with a `reset_controller!` method. Use this pattern for any controller
that keeps state or switches modes.

### Models from the KinetusLab app

The app stores your models in `%APPDATA%\KinetusLab\user_models` (or in `user_models` when run from source):

- KinetusLab (the block diagram) → **➕ Add to system list**;
- Model Editor → **➕ Add to system list**.

To use one from Julia:

```julia
lab_models()                       # ["my_furuta", …]
p = Plant(lab_model("my_furuta"))
```

**Model parameters from Julia.** A KinetusLab diagram with model parameters (*Model settings ▸ Model parameters*)
can be built with other values: `lab_model("msd_params"; k = 20)` runs the app's `kinetuslab.exe --export` with no
window, which evaluates them as the app does (derived parameters and every field expression follow, e.g. a Gain
of `1/k`), and loads the result. The changes are in the model's log in the app's words (`m.changes ==
["k 8 → 20"]`), so a run's `info` and CSV header list them. `lab_controller(name; k = 20)` gives the matching
controller (`ctrl, qpos0, qvel0 = make(p, Ts)`, the diagram's signal blocks as KinetusLab writes them), and
`lab_design(name; k = 20)` both from one export (about a second each):

```julia
for k in (8, 20, 40)
    m, make = lab_design("msd_params"; k)
    p = Plant(m)
    ctrl, q0, v0 = make(p, m.timestep)
    r = simulate(p, ctrl; T = 80, Ts = m.timestep, qpos = q0, qvel = v0)
    println("k = $k: x(T) = ", r.y[end, 1])          # F0/k
end
```

An unknown name, a derived parameter (set the ones it uses) or a field that no longer evaluates is an error that
says so. The program is found as `ENV["MUJOCO_LAB_EXE"]` (Julia Editor sets it), else the newest build in the source
tree, else the installed one (`Program Files\KinetusLab` or `%LOCALAPPDATA%\Programs\KinetusLab`); an older KinetusLab without `--export` is stopped after 60 s with a message.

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
warning: the loop is open through it in the linear model. Relay, MPC and Julia Function blocks have no linear model
(an error says so).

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
the values that change are copied into `p.model` (what you set there with `set_param!`, and its time step and
integrator, stay). The run is the same, bit for bit, as `lab_design` with
those values; `p.model.changes` lists them ("k 8 → 20"). A field the file cannot recompute (one set inside a masked
subsystem, an MPC design, a rotation angle) is an error that names it and points to `lab_design`.

### Driving the KinetusLab app (connect_lab)

The KinetusLab app can be the 3-D viewer and plotter for your Julia session — from Julia Editor (the app's
MATLAB-style Julia IDE), a Pluto notebook or any REPL. Start the app, then:

```julia
lab = connect_lab()                 # the app listens on 127.0.0.1:47801 (ENV["MUJOCO_LAB_LINK_PORT"])
m   = lab_model(lab)                # the model the app shows (every page of the app runs it)
pid = PID(kp = 100, ki = 150, kd = 8, r = 0.1, Ts = 0.001)
r   = animate!(lab, Plant(m), pid; T = 5, Ts = 0.001)    # live in the app's 3-D view, then plotted there

show_model!(lab, load_model("my.xml"))   # the app shows another model on every page (clear = false keeps the curves)
show!(lab, simulate(Plant(m); T = 3))    # replay and plot a result (play = false: wait for ▶ Play)
show!(lab, r2; label = "kd = 3", color = :red, clear = false)   # a second run beside it, in one colour
lab_plot!(lab, t, v; name = "e", panel = :u) # any signal, in the upper (:y) or lower (:u) graph
lab_plot!(lab, t, v; name = "e", color = "#2ca02c", linestyle = :dash, width = 1, unit = "rad")
frame!(lab, d)                           # one state of a KinetusLab.Data
status!(lab, "done")                     # the app's status bar
```

`animate!` takes the same keywords as `simulate` (plus `speed` and `fps`). `T` and `Ts` given there are used;
without them `T` is the app's simulation time and `Ts` the controller's own sample time, else the app's (one line
on stderr says which). It never changes the controller. It simulates in Julia, streams
the state to the app at `fps` paced to real time × `speed` (the factor achieved is printed at the end, with a warning
below 0.95: the first call compiles, so run twice before judging) together with the outputs and inputs (the
app's plots grow while it runs, up to ~2000 samples), then sends the full result. The references of a
`PID`, `Decentralized` or `DiscreteController` stream along as extra output rows named
`reference r (<output>)`, which the app draws dashed in the reference colour in their output's own plot (with the
outputs' units: `output_units(p)`, `input_units(p)`, also for `outputs = :state`), also in the final full-resolution
plot. Your own controller type can report its references with a method of `reference_signals(c)` and its
inner signals (a sliding variable, an adaptive gain, …) with `KinetusLab.probes(c) = (["s", "eta"], [c.s, c.eta])`;
they are plotted too. `connect_lab` prints which app it reached and the model it shows ("Connected to KinetusLab <version>
(process <pid>, model "Cart-pole (inverted pendulum)") on port 47801"), so a script that reached another
copy of the app can tell. `simulate` itself has a
`callback = (t, d) -> …` keyword, called at every physics step, and `record = (t, y, u) -> …`, called
with the outputs and applied inputs.

KinetusLab writes a diagram's signal blocks as a Julia controller, `<model>_controller.jl`:
`make = load_controller(file); ctrl, qpos0, qvel0 = make(p, Ts)` gives a `BlockController` (a controller with a
state vector, reset before each run) and the initial state set in the joint blocks; with `Ts` equal to
the physics step the run is identical to KinetusLab's ▶ Run. The controller also reports the Scope
signals (`ctrl.probe_names`, `ctrl.probes`); `animate!` streams them, and the app's
Scopes fill in live. The protocol (one text line per
command over TCP) is described at the top of `src/link.jl`.

### KinetusLab.serve (a controller server)

Up to app version 0.10.12 the app's **⟲ PID (page)** ran its PID in Julia through `KinetusLab.serve()`.
That page was removed in 0.10.13; `serve` stays for programs that want Julia in their loop. The caller
starts Julia with `KinetusLab.serve()`, sends the model and a script that defines `controller`, then the
state every `Ts`, and applies the `u` that comes back. The app's Analysis window now shows, for each
analysis, the Julia commands that give the same result (manual, chapter 8).

- **The script:** it receives `m` (the app's model) and `Ts` (the sampling time set in the app) and must define `controller`. It may also set `plant`, `qpos0` and `qvel0`. A `Ts = …` in the script is overridden by the app's value (with a note on stderr); outside the app it is used as before.
- **Block diagram signals:** with each call the app also sends the reference r(t) and the output disturbance chosen
  in its block diagram. `references()` returns them as a vector, one per loop output (MIMO), and `reference()` the
  first. The output disturbances are added to the measured outputs before `controller` sees them; the app adds the
  input disturbances to `u` itself. Outside the app `reference()` is 0 unless set with `set_reference!(r)` (a
  number or a vector).
- **Several loops:** `Decentralized(c1, c2, …)` adds up the commands of several controllers, e.g. one `PID(…; output = i, input = i, ninputs = n, r = t -> references()[i])` per loop.
- **Several slots:** one Julia process serves several controllers, each in a named slot (`SETUP@pid …`, `STEP@pid …`); a command without `@slot` uses the slot `main`.

The `serve` protocol is described at the top of `src/server.jl`.

### Pluto notebooks

`pluto/` is the environment Julia Editor runs Pluto from (`julia --project=pluto -e "import Pluto; Pluto.run()"`).
A notebook uses this package by activating the examples environment in its first cell, which also turns
Pluto's own package manager off:

```julia
begin
    import Pkg
    Pkg.activate("…/KinetusLab.jl/examples")
    using KinetusLab
end
```

So every notebook shares the **examples environment** (KinetusLab, ControlSystemsBase, GLMakie, CairoMakie); there is no
per-notebook environment, and a notebook cannot add a package with Pluto's package manager. Add it to the examples
environment once (`julia --project=examples -e "using Pkg; Pkg.add(\"Name\")"`) and every notebook can use it.

## How it works

- **The binding:** `tools/gen_layout.jl` reads the Rust edition's generated FFI (`src/ffi.rs`) and its MSVC-checked offsets
  (`tests/ffi_layout.rs`), then writes `src/layout.jl`. That file lists every `mjModel`, `mjData` and `mjOption` field with
  its offset, type and MuJoCo's description. To read one, use `KinetusLab.field(m, :jnt_range)` or `KinetusLab.field(m, :opt_gravity)`. To list
  them, use `fieldnames_mj(:model)`.
- **Linearisation:**
  - It differentiates one explicit Euler step, with implicit damping off, using `mjd_transitionFD`. This is done whatever
    the model's own integrator is (RK4 is not supported by MuJoCo's derivatives).
  - For that step, first-order actuator activations are integrated by Euler too (`filterexact` → `filter`) and `actearly`
    is off (both restored afterwards). Then the velocity and activation rows of the step are exactly `v⁺ = v + h·q̈(x, u)`,
    `act⁺ = act + h·ȧct(x, u)`, so A and B are the continuous-time Jacobians without discretisation error, also for a DC
    motor with electrical dynamics, at any time step. The app's Linearisation page uses the same method (on a model copy).
  - `Ad`, `Bd` are their zero-order-hold discretisation over one time step.
  - The state is `[δq (tangent space, nv); q̇; act]`.
  - Check `lin.qacc_norm`: it is ≈ 0 only at an equilibrium.
- **Model arrays:** `src/shapes.jl` (written by `tools/gen_shapes.jl` from the "(rows x cols)" comments of MuJoCo 4.1's
  `mjmodel.h`) gives each array field's shape, so `KinetusLab.field(m, name)` can return a copy of the right size.
- **Simulation:**
  - `mj_step` computes sensors before it integrates. So when the outputs include sensors, `simulate` calls `mj_forward`
    first, and the controller sees `y(t_k)` at the current state.
  - The physics runs at the model's `timestep`. The controller runs every `round(Ts/timestep)` steps.

## Examples and tests

`examples/` is its own environment: KinetusLab (from this folder) plus ControlSystemsBase, GLMakie and CairoMakie.
The examples are numbered in the order of a course: 01 the basics (load, simulate, linearise), 02 a PID that
balances the cart-pole, 03 an LQR designed with ControlSystemsBase, 04 your own MJCF model, 05 the Furuta pendulum,
06 the figures (Makie) and 07 identification and parameter studies. Each builds on the ones before it. Julia Editor has
06 and 07 under *File ▸ Examples*, with two examples of its own that drive the app.

```
julia --project=examples examples/01_basics.jl
julia --project=examples examples/02_pid_balance.jl
julia --project=examples examples/03_lqr_controlsystems.jl
julia --project=examples examples/04_your_model.jl path/to/model.xml
julia --project=examples examples/05_furuta.jl
julia --project=examples -i examples/06_plots.jl     # -i keeps the figure windows open
julia --project=examples -i examples/07_identification.jl
julia --project=. -e "using Pkg; Pkg.test()"
```

The tests include the link: a stand-in for the app checks what `connect_lab`, `lab_model`, `show_model!`,
`animate!`, `show!`, `lab_plot!` (with styles) and `status!` send.


## Licence

© 2026 Sudchai Boonto. The program code is free software under the MIT licence (`LICENSE`). The teaching
material — the KinetusLab.jl manual, the Teaching guide, the lab and example texts and models, and the example
scripts — is under the Creative Commons Attribution 4.0 licence (CC BY 4.0, `LICENSE-docs.md`): share and adapt
it for any purpose, crediting "KinetusLab by Sudchai Boonto". Parts made by others keep their own licences
(MuJoCo: Apache-2.0; Julia and the Julia packages: MIT; the Rust libraries: listed in the installed
`licenses` folder).
