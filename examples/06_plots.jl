# 06 · Plots with Makie: Bode, margins, step, root locus, Nyquist, pole-zero map and MuJoCo runs.
#   GLMakie opens each figure in its own window (like a MATLAB figure): scroll to zoom, right-drag to
#   pan, Ctrl+click to reset. CairoMakie saves vector PDF/SVG for reports and papers.
#   julia --project=examples examples/06_plots.jl        (from the package folder)
#   In Julia Editor: run one ## section at a time with Ctrl+Enter; Julia ▸ Close figures closes the windows.
#   (The first `using GLMakie` in a session takes a few seconds.)
using KinetusLab, ControlSystemsBase, GLMakie
set_theme!(theme_latexfonts())      # LaTeX (Computer Modern) fonts, as in the app's equations

## A plant and a PID loop (MATLAB: s = tf('s'); G = 1/(s^2 + 2*s + 20); ...)
s = tf("s")
G = 1 / (s^2 + 2s + 20)
C = 40 + 60 / s + 2s / (0.01s + 1)      # Kp + Ki/s + Kd s/(Tf s + 1)
L = C * G                               # loop gain

## Bode diagram (MATLAB: bode(G)): the resonance peak is at ωr = √18 ≈ 4.24 rad/s
display(bodeplot(G))

## Gain and phase margins of the loop (MATLAB: margin(L))
display(marginplot(L))

## Closed-loop step response over 3 s (MATLAB: step(feedback(L, 1), 3))
display(stepplot(feedback(L, 1), 3))

## Root locus of G with a PI zero at −3 (MATLAB: rlocus(G*(s + 3)/s)), pole-zero map, Nyquist
display(rlocusplot(G * (s + 3) / s))
display(pzmap(feedback(L, 1)))
display(nyquistplot(L))

## A MuJoCo run: the cart-pole balanced by a PID on the pole angle (see 02_pid_balance.jl)
p = Plant(joinpath(pkgdir(KinetusLab), "models", "cartpole.xml"); outputs = ["theta", "x"])
Ts = 0.004
balance(kd) = simulate(p, PID(kp = -60.0, ki = -40.0, kd = kd, N = 50, r = 0.0, output = 1, Ts = Ts, umin = -20, umax = 20);
                       T = 3.0, Ts = Ts, qpos = [0.0, 0.15])
r1, r2 = balance(-8.0), balance(-4.0)
# one run: outputs above, the force below; units on the axes
display(plot(r1; units = Dict("theta" => "rad", "x" => "m", "force" => "N")))
# two runs overlaid: one colour and one line style per run, the same in both panels
display(plot([r1, r2]; labels = ["kd = −8", "kd = −4"], outputs = ["theta"], units = Dict("theta" => "rad", "force" => "N")))

## A figure is a normal Makie figure: add to it
fig = bodeplot([G, feedback(L, 1)]; labels = ["G", "T = L/(1+L)"])
ax = content(fig[1, 1])
vlines!(ax, [sqrt(18)]; color = :gray, linestyle = :dash)
display(fig)

## Figures for a report or paper: vector PDF/SVG with CairoMakie, one journal column wide (3.5 in)
using CairoMakie
CairoMakie.activate!()
set_theme!(paper_theme(columns = 1))     # theme_latexfonts() at 9 pt, 252 pt wide
fig = plot([r1, r2]; labels = ["kd = −8", "kd = −4"], outputs = ["theta"], units = Dict("theta" => "rad", "force" => "N"))
save("cartpole_runs.pdf", fig)                          # vector, in the current folder (pwd())
save("cartpole_runs.png", fig; px_per_unit = 300 / 96)  # 300 dpi
println("saved cartpole_runs.pdf and .png in ", pwd())
# back to windows
GLMakie.activate!()
set_theme!(theme_latexfonts())
