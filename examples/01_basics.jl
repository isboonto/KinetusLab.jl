# 01 · Basics: load an MJCF model, look at it as a control block, simulate, linearise.
#   julia --project=examples examples/01_basics.jl        (from the package folder)
using KinetusLab, LinearAlgebra

m = load_model(joinpath(@__DIR__, "..", "models", "cartpole.xml"))
println(m)
println("joints:    ", joint_names(m), "  ", joint_types(m))
println("actuators: ", actuator_names(m), "  range ", ctrl_range(m))
println("sensors:   ", sensor_names(m))
println("state:     ", state_labels(m))

# The model as a block: inputs = actuators, outputs = sensors (pick others with `outputs = [...]`)
p = Plant(m)
println(p)

# Open loop: start 0.1 rad from upright and let it fall
r = simulate(p; T = 1.0, qpos = [0.0, 0.1])
println(r)
println("θ after 1 s: ", round(r["theta"][end], digits = 3), " rad (it falls)")

# Linearise about upright (MuJoCo finite differences of the nonlinear model)
lin = linearize(p)
println(lin)
println("A = "); show(stdout, "text/plain", round.(lin.A, digits = 4)); println()
println("B = "); show(stdout, "text/plain", round.(lin.B, digits = 4)); println()
println("poles: ", round.(eigvals(lin.A), digits = 4), "   (a positive pole: upright is unstable and needs feedback)")

# Plot with any package, e.g.  using Plots; plot(r.t, r["theta"])
# Watch it in MuJoCo's viewer:  viewer(m)
