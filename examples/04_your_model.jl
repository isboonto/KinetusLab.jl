# 04 · Your own model: any MJCF file (written by hand, downloaded, e.g. from MuJoCo Menagerie,
# or built in the KinetusLab app and added to its system list).
#   julia --project=examples examples/04_your_model.jl path/to/model.xml     (from the package folder)
#   julia --project=examples examples/04_your_model.jl my_diagram_model      (a name from lab_models())
using KinetusLab, LinearAlgebra

println("models saved in the KinetusLab app (", lab_models_dir(), "): ", lab_models())

arg = isempty(ARGS) ? joinpath(@__DIR__, "..", "models", "cartpole.xml") : ARGS[1]
m = isfile(arg) ? load_model(arg) : lab_model(arg)
println(m)

# Choose the block's ports. Outputs can be sensors, "qpos:<joint>", "qvel:<joint>" or :state.
scalar = [j for (j, t) in zip(joint_names(m), joint_types(m)) if t in (:slide, :hinge)]
p = Plant(m; outputs = vcat(sensor_names(m), ["qpos:" * j for j in scalar]))
println(p)

# Equilibrium check and linear model at the initial pose
lin = linearize(p)
println(lin)
println("poles: ", round.(eigvals(lin.A), sigdigits = 4))

# A controller is any (t, y) -> u. Here: a small sinusoidal input on every actuator.
nu = length(input_labels(p))
wave = (t, y) -> fill(0.1 * sin(2π * t), nu)
r = simulate(p, wave; T = 2.0)
println(r)
for (k, n) in enumerate(output_labels(p))
    println(rpad(n, 20), " range ", round.(extrema(r.y[:, k]), sigdigits = 3))
end
