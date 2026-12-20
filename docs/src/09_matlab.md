# For MATLAB users

Julia's ControlSystemsBase (loaded with `using ControlSystemsBase`) has most of the Control System Toolbox under the
same names. KinetusLab.jl adds the Simulink side: the nonlinear plant, its linearisation and the simulation with a
controller in the loop.

## Commands

| MATLAB | Julia (ControlSystemsBase + KinetusLab) |
|---|---|
| `s = tf('s'); G = 1/(s^2+2*s+5)` | `s = tf("s"); G = 1/(s^2 + 2s + 5)` |
| `C = pid(Kp,Ki,Kd,Tf)` | `C = Kp + Ki/s + Kd*s/(Tf*s + 1)` (see the note below) |
| `T = feedback(G*C, 1)` | `T = feedback(G*C)` (`minreal(T)` to cancel) |
| `[y,t] = step(G, 5)` | `y, t, x = step(G, 5)`: `y` is 1×N, so `vec(y)` for a plot |
| `stepinfo(G)` | `stepinfo(step(G, 5))`: the final value is the last sample, so simulate long enough |
| `[y,t] = impulse(G, 5)` | `y, t, x = impulse(G, 5; method = :zoh)` |
| `[Gm,Pm,Wcg,Wcp] = margin(L)` | `mg = margin(L)`: `mg.gm[1]`, `mg.pm[1]`, `mg.wgm[1]`, `mg.wpm[1]` |
| `allmargin(L)` | `margin(L; allMargins = true)` |
| `[mag,ph,w] = bode(G, w)` | `mag, ph, w = bode(G, w)`: 1×1×N arrays, so `vec(mag)` |
| `pole(G)`, `zero(G)`, `dcgain(G)` | `poles(G)`, `tzeros(G)`, `dcgain(G)` (a 1×1 matrix) |
| `damp(G)` | `damp(G)` (the numbers), `dampreport(G)` (MATLAB's table) |
| `lqr`, `place`, `ctrb`, `obsv` | the same names |
| `c2d(sys, Ts)` | `c2d(sys, Ts, :zoh)` |
| `linearize(model, io)` (Simulink) | `lin = linearize(Plant(m; inputs, outputs))`, then `ss(lin)` |
| `G = minreal(tf(linsys))` | `G = tf(lin)` (`G[1, 1]` for one channel) |
| `sim(model)` (Simulink) | `simulate(p, controller; T)` |
| `set_param(mdl, 'Mass', '0.2')` | `set_param!(m, :body_mass, "pole", 0.2)`, or `with_params(m; …)` for a copy |
| `idinput(N,'prbs')`, `chirp` | `prbs(n; Ts)`, `multisine(freqs)`, `chirp(; f0, f1, T)` |
| `tfestimate` / `frestimate` | `frf(res; freqs = u)` |
| `writetable(T, "run.csv")` | `write_csv(res, "run.csv")` |

## Plots

| MATLAB | Julia (after `using GLMakie` or `using CairoMakie`) |
|---|---|
| `bode(G)`, `bode(G1, G2)` | `bodeplot(G)`, `bodeplot([G1, G2]; labels = ["G1", "G2"])` |
| `margin(L)` (the plot) | `marginplot(L)` |
| `step(G, 5)`, `impulse(G)` | `stepplot(G, 5)`, `impulseplot(G)` |
| `nyquist(L)`, `rlocus(L)`, `pzmap(G)` | `nyquistplot(L)`, `rlocusplot(L)`, `pzmap(G)` |
| `plot(t, y)` | `lines(t, y)`, or `plot(res)` for a run |
| `print -dpdf fig.pdf`, `exportgraphics` | `save("fig.pdf", fig)` with CairoMakie (also `.svg`, `.png`) |
| `nichols(L)`, `sigma(G)` | not available |

## Differences to watch for

- **Indexing** starts at 1, as in MATLAB, but `y[1]` uses square brackets, and `A[2, :]` is a row.
- **Element-wise operations** need a dot: `x .^ 2`, `sin.(t)`, `a .* b`.
- **Strings** use double quotes: `"theta"`. Single quotes are for single characters.
- **Keyword arguments** come after a `;` or by name: `simulate(p, ctrl; T = 5)`, not positional name-value pairs.
- **ControlSystemsBase's `pid`** is not MATLAB's `pid`: `pid(Kp, Ki, Kd; Tf)` filters the whole controller with a
  second-order filter, not only the derivative. Write MATLAB's form out: `Kp + Ki/s + Kd*s/(Tf*s + 1)`.
- **KinetusLab's `PID`** is MATLAB's discrete `pid(Kp,Ki,Kd,1/N,Ts,'IFormula','ForwardEuler','DFormula','BackwardEuler')`
  with the derivative on −y (chapter 5). Its set-point response is `Tr = (Kp + Ki/s) * feedback(G, C)`.
- **`stepinfo`** takes a simulation result, and its final value is the last sample, not the limit. Compare with
  `dcgain(G)`.

A short check of the table:

```julia-out
using ControlSystemsBase
s = tf("s")
G = 1 / (s^2 + 2s + 5)
y, t, x = step(G, 5)
stepinfo(step(G, 10))
```
