# 05 · Furuta pendulum: linearise, balance with LQR, then swing up from hanging and catch.
#   julia --project=examples examples/05_furuta.jl        (from the package folder; ControlSystemsBase is in that environment)
#
# A motor turns a horizontal arm (φ); a pendulum swings at the arm's tip (θ, 0 = upright).
# One torque, two angles: an underactuated plant, the same one as in the KinetusLab app.
using KinetusLab, ControlSystemsBase, LinearAlgebra, Printf

m = load_model(joinpath(@__DIR__, "..", "models", "furuta.xml"))
p = Plant(m; outputs = :state)                     # y = [φ, θ, φ̇, θ̇]
println(p)

# ---- 1. Linear models: MuJoCo vs. the hand-derived equations ------------------------------
J, r, mp, l, b, c, g = 0.01, 0.3, 0.1, 0.3, 0.01, 0.0005, 9.81   # values in models/furuta.xml
Mlin = [J+mp*r^2 mp*r*l; mp*r*l mp*l^2] + 1e-6I   # (1e-6: the point mass's tiny inertia in the MJCF)
A_th = [zeros(2, 2) I; Mlin\[0 0; 0 mp*g*l] -Mlin\Diagonal([b, c])]
B_th = [0; 0; Mlin\[1.0, 0]]

up = linearize(p)                                  # θ = 0, upright
down = linearize(p; keyframe = "hanging")          # θ = π
@printf "upright: max |A - A_theory| = %.1e, max |B - B_theory| = %.1e\n" maximum(abs, up.A - A_th) maximum(abs, up.B - B_th)
println("upright poles: ", round.(poles(up), digits = 3), "   ← one in the right half-plane")
println("hanging poles: ", round.(poles(down), digits = 3))
println("controllable: ", rank(ctrb(up.A, up.B)) == 4)

# ---- 2. LQR balance on the nonlinear model ------------------------------------------------
sys = ss(up)
K = lqr(sys, Diagonal([1.0, 10.0, 0.1, 0.1]), fill(1.0, 1, 1))
println("\nLQR K = ", round.(K, digits = 3), "   closed-loop poles: ", round.(eigvals(up.A - up.B * K), digits = 2))

# start tilted 0.2 rad; at t = 3 s, ask the arm to go to 1 rad while staying balanced
bal = simulate(p, StateFeedback(K; x_ref = t -> [t < 3 ? 0.0 : 1.0, 0, 0, 0]); T = 8.0, Ts = 0.005, qpos = [0.0, 0.2])
println("balance:")
for t in (0.0, 0.5, 1.0, 3.0, 4.0, 8.0)
    k = argmin(abs.(bal.t .- t))
    @printf "  t = %3.1f s   φ = %6.3f rad   θ = %7.4f rad   τ = %6.3f N·m\n" t bal["phi"][k] bal["theta"][k] bal["torque"][k]
end

# ---- 3. Swing-up (energy pumping) and catch (LQR) -----------------------------------------
# Pendulum energy, zero potential at the pivot:  E = m g l cos θ + ½ m l² θ̇²;  upright at rest: E₀ = m g l.
# With the arm's acceleration as the "input",  dE/dt = -m r l cos θ · θ̇ · φ̈, so pushing the arm against
# θ̇ cos θ pumps energy in. Aim a little above E₀ (friction, arm coupling), then hand over to the LQR
# once the pendulum is within 0.3 rad of upright.
E(θ, θd) = mp * g * l * cos(θ) + 0.5 * mp * l^2 * θd^2
E0 = mp * g * l
wrap(a) = mod(a + π, 2π) - π                         # angle in (-π, π]

mutable struct SwingUp
    K::Matrix{Float64}
    umax::Float64
    mode::Symbol
    t_catch::Float64
end
KinetusLab.reset_controller!(c::SwingUp) = (c.mode = :swing; c.t_catch = NaN; nothing)

function (c::SwingUp)(t, y)
    φ, θ, φd, θd = y
    θw = wrap(θ)
    if c.mode === :swing && abs(θw) < 0.3
        c.mode, c.t_catch = :balance, t
    end
    if c.mode === :balance                         # the arm may have turned a full circle: wrap φ too
        return clamp.(-c.K * [wrap(φ), θw, φd, θd], -c.umax, c.umax)
    end
    s = θd * cos(θ) == 0 ? 1.0 : sign(θd * cos(θ))
    [clamp(20 * (E(θ, θd) - 1.1E0) * s - 0.03φd, -c.umax, c.umax)]
end

ctrl = SwingUp(K, 0.5, :swing, NaN)
sw = simulate(p, ctrl; T = 8.0, Ts = 0.005, qpos = [0.0, π - 0.05])   # hanging, a small nudge
θw = wrap.(sw["theta"])
@printf "\nswing-up: caught at t = %.2f s; final θ = %.4f rad; arm turned %.2f rad; |τ| ≤ %.2f N·m\n" ctrl.t_catch θw[end] sw["phi"][end] maximum(abs, sw["torque"])
for t in (0.0, 0.5, 1.0, 1.5, 2.0, 3.0, 8.0)
    k = argmin(abs.(sw.t .- t))
    @printf "  t = %3.1f s   θ = %7.3f rad   E/E₀ = %5.2f   τ = %6.3f\n" t θw[k] E(sw["theta"][k], sw["theta_dot"][k]) / E0 sw["torque"][k]
end

# Plot with any package, e.g.  using Plots; plot(sw.t, wrap.(sw["theta"])); plot!(sw.t, sw["phi"])
# Watch the model in MuJoCo's viewer:  viewer(m)
