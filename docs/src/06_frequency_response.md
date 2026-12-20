# Frequency response and identification

A Bode plot can be **measured** on the nonlinear model: excite the input with a rich signal, record the output, and
divide their Fourier transforms. This is how a real machine is identified, and on a simulated model it also checks
the linear model of chapter 4.

## Units: Hz and rad/s

!!! warning "Two units of frequency"
    The excitation signals and `H.f` use **Hz** (cycles per second), as MATLAB's `idinput` and `chirp` do. Bode
    plots, `bode`, `H.w` and every page of the app use **ω in rad/s**. They are related by **ω = 2π·f**.
    `frf(r; freqs = …)` takes Hz; to give rad/s, write `frf(r; w = …)` instead (never `freqs = 2π .* …`).

## Excitation signals

Each signal is a function of time, and also a controller (an open-loop input), so it goes straight into `simulate`.

| Signal | Call | Use it when |
|---|---|---|
| multisine | `multisine(freqs; amplitude)` | you want chosen frequencies with a low peak (Schroeder phases, crest factor ≈ 1.7) |
| PRBS | `prbs(nbits; Ts, amplitude)` | you want a flat spectrum up to ≈ 0.4/Ts Hz with the largest power for a given peak |
| chirp | `chirp(; f0, f1, T, amplitude)` | you want a sweep (logarithmic by default, `kind = :lin` for linear) |

A multisine and a PRBS are **periodic**: `period(u)` gives the period, and `frf` analyses whole periods, so there is
no leakage. Use frequencies that are multiples of one base frequency, for example `(1:30) .* 0.1` Hz, which repeats
every 10 s. A chirp is not periodic: it is analysed as one record, which must start at rest and end after the output
has died away.

```julia-out
using KinetusLab
u = multisine((1:30) .* 0.1; amplitude = 0.5)      # 0.1 … 3 Hz, 0.5 N per tone
period(u), crest_factor(u.(0:0.001:10))
```

## Measuring the frequency response

Simulate a few periods and call `frf`. It leaves out the first period (the transient) and uses the rest:

```julia-out
p = Plant(load_model("models/msd.xml"))
r = simulate(p, u; T = 4 * period(u))
H = frf(r; freqs = u)
```

`H.f` [Hz], `H.w` [rad/s], `H.G` (the complex gain), `H.mag_db` and `H.phase_deg` hold the result. Compare it with
the linear model:

```julia-out
using ControlSystemsBase
G = tf(linearize(p))
mag, ph, w = bode(G, H.w)
maximum(abs, H.mag_db .- 20log10.(vec(mag)))       # largest difference [dB]
```

```julia
@assert maximum(abs, H.mag_db .- 20log10.(vec(mag))) < 0.01 #hide
using CairoMakie #hide
fig = Figure(size = (720, 460))
ax1 = Axis(fig[1, 1]; xscale = log10, ylabel = L"|G|" * " [dB]", title = "Mass-spring-damper: measured and linear model")
ax2 = Axis(fig[2, 1]; xscale = log10, xlabel = L"\omega" * " [rad/s]", ylabel = L"\angle G" * " [°]")
wl = exp10.(range(log10(0.5), log10(25); length = 400))
ml, pl, _ = bode(G, wl)
lines!(ax1, wl, 20log10.(vec(ml)); label = "linear model")
scatter!(ax1, H.w, H.mag_db; color = :black, markersize = 7, label = "measured (multisine)")
lines!(ax2, wl, vec(pl))
scatter!(ax2, H.w, H.phase_deg; color = :black, markersize = 7)
axislegend(ax1; position = :lb)
linkxaxes!(ax1, ax2)
#figure msd_frf The frequency response measured with a multisine (dots) lies on the Bode plot of the linear model (line). The resonance is at ωn = 6.32 rad/s.
```

The measured points lie on the linear model within 0.01 dB. The phase lags by half a time step (0.5° at 3 Hz with
h = 1 ms), because the input is held over each physics step.

With a PRBS or a chirp the same three lines work:

```julia-out
u2 = prbs(8; Ts = 0.02, amplitude = 0.5)           # 255 bits of 20 ms: period 5.1 s
r2 = simulate(p, u2; T = 4 * period(u2))
H2 = frf(r2; freqs = u2)
length(H2.f)
```

```julia-norun
c = chirp(; f0 = 0.1, f1 = 5, T = 20, amplitude = 0.5)
r3 = simulate(p, c; T = 30)          # the sweep, then 10 s for the output to die away
H3 = frf(r3; freqs = c)              # one record: the DFT bins between 0.1 and 5 Hz
```

## When the result is not the linear response

`frf` warns when its result is not the plant's linear frequency response:

- the output barely moves at some frequencies (*stuck (friction?)*): Coulomb friction (`frictionloss`) holds the
  joint, so the response depends on the amplitude; use a larger amplitude;
- the input does not repeat with the period (for example a step), so the periodic method leaks;
- a frequency is not excited (`NaN` there);
- a chirp's sweep runs past the end of the run, or the output has not died away.

When a force limit clips the command, `frf(r; freqs = u, applied = true)` divides by the force that was actually
applied (`r.ua`) instead of the command.

## Parameter studies

`with_params` (chapter 2) gives a changed copy of a plant, so a loop over parameter values is short. For example, the
resonance of the mass-spring-damper for three spring constants:

```julia-out
for k in (20, 40, 80)
    pk = with_params(p; jnt_stiffness = "x" => k)
    wn = sqrt(k / 1.0)
    println("k = $k N/m: ωn = ", round(wn; digits = 2), " rad/s, |G(jωn)| = ",
            round(20log10(abs(freqresp(tf(linearize(pk)), wn)[1])); digits = 1), " dB")
end
```

`examples/07_identification.jl` puts all of this together and saves each run with `write_csv`.
