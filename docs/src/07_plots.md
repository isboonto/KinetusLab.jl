# Plots

## Makie: GLMakie and CairoMakie

KinetusLab.jl draws its figures with Makie. Two versions come with KinetusLab:

- **GLMakie** opens each figure in its own window, like a MATLAB figure: scroll to zoom, right-drag to pan,
  Ctrl+click to reset the view.
- **CairoMakie** draws without a window and saves vector PDF and SVG files, for reports and papers.

Load one of them after KinetusLab. Every figure uses LaTeX (Computer Modern) fonts. In Julia Editor's command window a
figure opens by itself; in a script, call `display(fig)`. *Julia ▸ Close figures* closes them all.

```julia-norun
using KinetusLab, GLMakie          # windows
using KinetusLab, CairoMakie       # files only
```

!!! note "No OpenGL"
    On an old graphics driver, over Remote Desktop or in a virtual machine, GLMakie cannot open a window. Julia
    Editor then saves the figure with CairoMakie as `figure_<n>.pdf` and `.png` in the current folder. In your own
    scripts use `using CairoMakie; CairoMakie.activate!()` and `save`.

## Plotting a simulation

`plot(r)` draws a run against t [s]: one panel per unit, outputs first, then the inputs. Several runs go in one
figure, with one colour per run and one line style per signal:

```julia
using KinetusLab, CairoMakie
p = Plant(load_model("models/cartpole.xml"); outputs = ["theta", "x"])
runs = [simulate(p, PID(kp = -60, ki = -40, kd = kd, N = 50, Ts = 0.004, umin = -20, umax = 20);
                 T = 3, qpos = [0, 0.15]) for kd in (-8, -4)]
fig = plot(runs; labels = ["kd = −8", "kd = −4"], outputs = ["theta"], legend = :outside)
#figure compare_runs Two runs in one figure: one colour per run. A smaller derivative gain (kd = −4) gives a more oscillatory response.
```

Keywords of `plot`:

| Keyword | Effect |
|---|---|
| `outputs`, `inputs` | the signals to show (`inputs = String[]` hides the inputs) |
| `labels` | the runs' names (a vector), or a `Dict` from signal names to the text shown |
| `refs = ["theta" => values]` | dashed references, drawn in their output's panel |
| `units = Dict("theta" => "rad")` | override the units |
| `legend` | `:inside` (default), `:outside`, `:top` or `false` |
| `title` | a title |

## MATLAB-style control plots

With ControlSystemsBase loaded, these work on transfer functions, state-space models and `LinearModel`s, in the
app's units (ω in rad/s, magnitude in dB, phase in degrees):

| Julia | MATLAB |
|---|---|
| `bodeplot(G)`, `bodeplot([G1, G2]; labels = ["G1", "G2"])` | `bode(G)`, `bode(G1, G2)` |
| `marginplot(L)` | `margin(L)` (the plot, with GM and PM marked) |
| `stepplot(G, 5)`, `impulseplot(G, 5)` | `step(G, 5)`, `impulse(G, 5)` |
| `nyquistplot(L)` | `nyquist(L)` (with −1 marked) |
| `rlocusplot(L)` | `rlocus(L)` |
| `pzmap(G)` | `pzmap(G)` |

```julia
using ControlSystemsBase
s = tf("s")
G = 1 / (s^2 + 2s + 20)
L = (40 + 60 / s + 2s / (0.01s + 1)) * G
fig = marginplot(L)
#figure margin_plot marginplot(L): the gain and phase margins are marked on the Bode plot and given in the title, as MATLAB's margin(L) does.
```

```julia
fig = stepplot(feedback(L, 1), 3)
#figure step_plot stepplot of the closed loop feedback(L, 1).
```

Each function returns the Makie `Figure`, so you can add to it before saving:

```julia-norun
fig = stepplot(feedback(L, 1), 3)
ax = content(fig[1, 1])
hlines!(ax, [1.02, 0.98]; linestyle = :dot, color = :gray)   # the 2 % band
```

## Figures for reports and papers

`paper_theme(columns = 1)` sizes figures for one journal column (3.5 in wide, 9 pt LaTeX fonts; `columns = 2` gives
7.16 in). Save with CairoMakie:

```julia-norun
set_theme!(paper_theme(columns = 1))
fig = plot(r)
save("fig.pdf", fig)                              # vector, fonts embedded
save("fig.png", fig; px_per_unit = 300 / 96)      # 300 dpi
set_theme!(theme_latexfonts())                    # back to the default
```

**LaTeX labels.** Titles, axis labels and legends of `plot(r)` are LaTeX by default. `texlabel` shows how a plain
name is written: underscores become subscripts, a one-letter or Greek name becomes math, units stay upright:

```julia-out
texlabel("theta1 [rad]"), texlabel("Error_MPC [m]"), texlabel("t [s]")
```

A label that already contains `$` is kept as written. For your own Makie axes, `L"\theta"` (from LaTeXStrings, loaded
with Makie) writes math directly.
