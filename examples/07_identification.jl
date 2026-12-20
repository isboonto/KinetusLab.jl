# 07 · Identification and parameter studies: excite a MuJoCo model with a multisine, PRBS or chirp,
#   measure its frequency response, compare it with the linear model, and study how a parameter,
#   measurement noise and a controller delay change a loop. Every run can be saved as CSV.
#   julia --project=examples examples/07_identification.jl        (from the package folder)
#   In Julia Editor: run one ## section at a time with Ctrl+Enter.
using KinetusLab, ControlSystemsBase, GLMakie
set_theme!(theme_latexfonts())
models = joinpath(pkgdir(KinetusLab), "models")

## The plant: a mass-spring-damper (m = 1 kg, k = 40 N/m, c = 2 N·s/m), force F → position x
p = Plant(joinpath(models, "msd.xml"))
G = ss(linearize(p))                     # the linear model from MuJoCo (MATLAB: linearize)

## Excitation signals (MATLAB: idinput / frest.Sinestream / chirp). Each is a function of t and
## can be passed to simulate as an open-loop input.
u_ms = multisine((1:30) .* 0.1; amplitude = 0.5)       # 0.1 … 3 Hz, Schroeder phases, period 10 s;
                                                       # 0.5 N per tone: peaks at ≈ 3.3 N (crest factor ≈ 1.7)
u_prbs = prbs(8; Ts = 0.02, amplitude = 0.5)           # 255 bits of 0.02 s: period 5.1 s
u_chirp = chirp(; f0 = 0.1, f1 = 5.0, T = 20.0, amplitude = 0.5)
period(u_ms), period(u_prbs)

## Simulate 4 periods of the multisine and measure the frequency response over the last 3
r = simulate(p, u_ms; T = 4 * period(u_ms))
H = frf(r; freqs = u_ms)                 # H.f in Hz (H.w = 2π·H.f in rad/s), H.mag_db, H.phase_deg

## Compare with the Bode diagram of the linear model (MATLAB: bode(G) with the measured points).
## bode takes ω in rad/s; frf measures at f in Hz: w = 2π f.
w = 2π .* H.f
mag, phase, _ = bode(G, w)
fig = Figure(size = (640, 480))
# decade ticks (10⁻¹, 10⁰, 10¹) with minor ticks between, the model and the measurement in different colours
logx = (xscale = log10, xticks = (10.0 .^ (-2:3), ["0.01", "0.1", "1", "10", "100", "1000"]), xminorticksvisible = true,
        xminorticks = IntervalsBetween(9))
a1 = Axis(fig[1, 1]; logx..., ylabel = "|X/F| [dB re 1 m/N]", title = "msd: measured (dots) vs linear model")
a2 = Axis(fig[2, 1]; logx..., xlabel = "ω [rad/s]", ylabel = "∠X/F [°]")
cm, cf = Makie.wong_colors()[1], Makie.wong_colors()[2]
lines!(a1, w, 20 .* log10.(vec(mag)); color = cm, label = "model: linearize")
scatter!(a1, w, H.mag_db; color = cf, markersize = 7, label = "measured: frf (multisine)")
lines!(a2, w, vec(phase); color = cm)
scatter!(a2, w, H.phase_deg; color = cf, markersize = 7)
axislegend(a1; position = :lb)
display(fig)
println("largest difference: ", round(maximum(abs, H.mag_db .- 20 .* log10.(vec(mag))), digits = 3), " dB, ",
        round(maximum(abs, H.phase_deg .- vec(phase)), digits = 2), "°")

## The same with a PRBS (its spectrum is flat up to about 0.4/Ts = 20 Hz) and measurement noise
r2 = simulate(p, u_prbs; T = 4 * period(u_prbs), noise = 1e-4, seed = 1)    # seed: a repeatable run, recorded in the CSV
H2 = frf(r2; freqs = u_prbs, measured = true)     # from the noisy outputs res.ym
H2.f[1:5]

## A parameter study: the cart-pole's unstable pole for three pole masses (MATLAB: a loop over models)
cp = Plant(joinpath(models, "cartpole.xml"))
for mp in (0.05, 0.1, 0.2)
    pk = with_params(cp; body_mass = "pole" => mp)   # a copy; cp is unchanged
    println("pole mass $mp kg: unstable pole at ", round(maximum(real, poles(ss(linearize(pk)))), digits = 3), " rad/s")
end

## Noise and controller delay in a loop: the PID of 02_pid_balance.jl on the pole angle, Ts = 10 ms
cp2 = Plant(joinpath(models, "cartpole.xml"); outputs = ["theta", "x"])
pid = PID(kp = -60.0, ki = -40.0, kd = -8.0, N = 50, r = 0.0, output = 1, Ts = 0.01, umin = -20, umax = 20)
runs = [simulate(cp2, pid; T = 2, qpos = [0, 0.05]),
        simulate(cp2, pid; T = 2, qpos = [0, 0.05], noise = [0.002, 0.0], seed = 2),
        simulate(cp2, pid; T = 2, qpos = [0, 0.05], delay = 2)]
display(plot(runs; labels = ["ideal", "noise σ = 0.002 rad", "delay 2 samples"], outputs = ["theta"]))

## Save a run with its metadata (model, SHA-1 of the MJCF, h, Ts, integrator, noise) as CSV
write_csv(runs[2], joinpath(pwd(), "cartpole_noise.csv"))
# MATLAB: readtable('cartpole_noise.csv', 'CommentStyle', '#')
# Python: pandas.read_csv('cartpole_noise.csv', comment='#')
# Julia:  using DelimitedFiles; readdlm("cartpole_noise.csv", ','; header = true, comments = true)
