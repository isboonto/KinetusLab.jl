# 02 · PID in the loop: balance the cart-pole by feeding back the pole angle only.
#   julia --project=examples examples/02_pid_balance.jl        (from the package folder)
using KinetusLab

p = Plant(joinpath(@__DIR__, "..", "models", "cartpole.xml"); outputs = ["theta", "x"])

# θ/F has a negative gain (pushing the cart tips the pole back), so the gains are negative.
# The controller runs every Ts = 4 ms (two 2 ms physics steps) with zero-order hold, like a real
# digital controller. Ts must be a multiple of the model's time step.
Ts = 0.004
pid = PID(kp = -60.0, ki = -40.0, kd = -8.0, N = 50, r = 0.0, output = 1, Ts = Ts, umin = -20, umax = 20)

r = simulate(p, pid; T = 5.0, Ts = Ts, qpos = [0.0, 0.15])
println(r)
for t in (0.0, 0.5, 1.0, 2.0, 5.0)
    k = argmin(abs.(r.t .- t))
    println("t = $(rpad(t, 4)) s   θ = $(round(r["theta"][k], digits = 4)) rad   x = $(round(r["x"][k], digits = 3)) m   F = $(round(r["force"][k], digits = 2)) N")
end
println("the pole is balanced, but the cart drifts: angle-only feedback cannot hold the cart position (see 03 for LQR)")

# Your own controller is just a function of time and measurements:
# (PID works on the error e = r − y = −θ, so kp = −70 there is u = +70 θ here)
my_p = (t, y) -> [clamp(70.0 * y[1], -20, 20)]    # y[1] = θ; P only, so it oscillates
r2 = simulate(p, my_p; T = 2.0, Ts = Ts, qpos = [0.0, 0.05])
println("P-only max |θ| over 2 s: ", round(maximum(abs, r2["theta"]), digits = 3), " rad")
