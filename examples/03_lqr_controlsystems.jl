# 03 · LQR with ControlSystemsBase: design on the linearised MuJoCo model, test on the nonlinear one.
#   julia --project=examples examples/03_lqr_controlsystems.jl        (from the package folder)
#   (ControlSystemsBase is in the examples environment and in Julia Editor: nothing to install.)
using KinetusLab, ControlSystemsBase, LinearAlgebra

m = load_model(joinpath(@__DIR__, "..", "models", "cartpole.xml"))
p = Plant(m; outputs = :state)            # full state [x, θ, ẋ, θ̇] for state feedback
lin = linearize(p)
sys = ss(lin)                             # a ControlSystems StateSpace
println(sys)

Q = Diagonal([10.0, 100.0, 1.0, 1.0]); R = fill(0.1, 1, 1)
K = lqr(sys, Q, R)
println("K = ", round.(K, digits = 2))
println("closed-loop poles: ", round.(eigvals(lin.A - lin.B * K), digits = 3))

# Nonlinear MuJoCo simulation, controller at 100 Hz, move the cart to x = 0.5 m
# StateFeedback(K, lin) remembers the state order K was designed for and checks it against the plant
ctrl = StateFeedback(K, lin; x_ref = t -> [t < 1 ? 0.0 : 0.5, 0, 0, 0])
r = simulate(p, ctrl; T = 6.0, Ts = 0.01, qpos = [0.0, 0.2])
println(r)
println("final x = ", round(r["x"][end], digits = 3), " m,  θ = ", round(r["theta"][end], digits = 4), " rad,  max |F| = ",
        round(maximum(abs, r["force"]), digits = 1), " N")

# Any ControlSystems controller (transfer function or state space) can run in the loop too:
s = tf("s")
C = -60.0 - 40.0 / s - 8.0s / (0.01s + 1)   # PID on θ (same gains as 02) in MATLAB's pid(Kp,Ki,Kd,Tf) form, Tustin at Ts
# (ControlSystemsBase's pid(...; Tf) would filter the whole controller with a 2nd-order filter instead)
pa = Plant(m; outputs = ["theta"])
rc = simulate(pa, DiscreteController(C, 0.004); T = 3.0, qpos = [0.0, 0.1])   # runs at its Ts = 4 ms
println("ControlSystems PID: final θ = ", round(rc["theta"][end], digits = 4), " rad")
