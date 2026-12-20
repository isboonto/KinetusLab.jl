# Built-in controllers (no extra packages needed). Any `(t, y) -> u` function works too.

"""
    PID(; kp, ki = 0, kd = 0, N = 100, r = 0, output = 1, input = 1, ninputs = 1,
          umin = -Inf, umax = Inf, Ts)

Discrete PID controller `u = kp e + ki ∫e + kd ė`, `e = r - y[output]`, for `simulate`:

* the derivative acts on the measurement (no kick on setpoint steps) through a first-order
  filter `kd s / (s/N + 1)`; `N = 0` (or `Inf`) means no filter: a plain backward difference
  `kd (y[k-1] - y[k]) / Ts`, as in the app,
* the integrator stops while the output is saturated at `umin`/`umax` (anti-windup),
* `r` is a number or a function of time `r(t)`,
* `Ts` is the controller's sample time; [`simulate`](@ref) runs it every `Ts` (and refuses a
  different `Ts`),
* the result goes to input `input` of `ninputs` (the others are 0).

Use negative gains when the plant gain is negative (e.g. the angle of a cart-pole or Furuta pendulum).

**Discrete form** (parallel, not MATLAB's `pidstd`): the integral by forward Euler, the filtered
derivative by backward Euler, i.e. MATLAB's
`pid(kp, ki, kd, 1/N, Ts, 'IFormula', 'ForwardEuler', 'DFormula', 'BackwardEuler')`, except that
the derivative acts on `-y` instead of `e` (the same loop gain; a softer set-point response:
`Y/R = (kp + ki/s) G / (1 + C G)`, in Julia `Tr = (kp + ki/s) * feedback(G, C)`).
"""
mutable struct PID
    kp::Float64
    ki::Float64
    kd::Float64
    N::Float64
    r::Any
    output::Int
    input::Int
    ninputs::Int
    umin::Float64
    umax::Float64
    Ts::Float64
    integ::Float64
    dterm::Float64
    yprev::Float64
    started::Bool
end

PID(; kp, ki = 0.0, kd = 0.0, N = 100.0, r = 0.0, output = 1, input = 1, ninputs = 1, umin = -Inf, umax = Inf, Ts) =
    PID(kp, ki, kd, N, r, output, input, ninputs, umin, umax, Ts, 0.0, 0.0, 0.0, false)

function reset_controller!(c::PID)
    c.integ = 0.0; c.dterm = 0.0; c.yprev = 0.0; c.started = false
    nothing
end

"""
    BlockController(f, s0; Ts = nothing)
    BlockController(f, s0, probe_names; Ts = nothing)

A controller with a state vector: `u = f(t, y, s)` may update `s` in place; `s` starts as `s0`
and [`simulate`](@ref) resets it before every run. With `probe_names`, `f(t, y, s, pr)` also
writes the values of named inner signals into `pr` (`c.probes`): [`animate!`](@ref) sends them to
KinetusLab, whose Scopes then follow the run. KinetusLab writes a diagram's
signal blocks as one (the `<model>_controller.jl` file next to the control script).
`Ts`: the sample time `f` was written for (its integrators and filters step by it), if any;
[`simulate`](@ref) then runs it at that period.
"""
mutable struct BlockController
    f::Function
    s0::Vector{Float64}
    s::Vector{Float64}
    probe_names::Vector{String}
    probes::Vector{Float64}
    Ts::Union{Nothing, Float64}
end
BlockController(f, s0, names::AbstractVector; Ts = nothing) =
    BlockController(f, collect(Float64, s0), collect(Float64, s0), String.(names), zeros(length(names)),
                    Ts === nothing ? nothing : Float64(Ts))
BlockController(f, s0; Ts = nothing) = BlockController((t, y, s, pr) -> f(t, y, s), s0, String[]; Ts)
reset_controller!(c::BlockController) = (copyto!(c.s, c.s0); fill!(c.probes, 0.0); nothing)
# a state or probe signal that blew up (non-finite or > 1e12, as KinetusLab's ▶ Run): where
function controller_blew_up(c::BlockController)
    bad(v) = !isfinite(v) || abs(v) > 1e12
    for (i, v) in enumerate(c.probes)
        bad(v) && return "in signal $(c.probe_names[i])"
    end
    i = findfirst(bad, c.s)
    i === nothing ? nothing : "in block state $i"
end
# invokelatest: a controller file loaded while a function runs (lab_controller, WP53) is callable at
# once; c.f is called dynamically anyway
(c::BlockController)(t, y) = Base.invokelatest(c.f, t, y, c.s, c.probes)
Base.show(io::IO, c::BlockController) =
    print(io, "BlockController(", length(c.s0), " states", isempty(c.probe_names) ? "" : ", probes: " * join(c.probe_names, ", "), ")")

"""
    tf_rk4!(s, r, a, u, h)

One RK4 step of length `h`, with the input `u` held, of a transfer function in controllable
canonical form whose state is `s[r]`: `x' = [x2, …, xn, u - a·x]` (used by KinetusLab's
Transfer Fcn blocks).
"""
function tf_rk4!(s, r, a, u, h)
    x = s[r]
    n = length(x)
    der(x) = [i < n ? x[i + 1] : u - sum(a[j] * x[j] for j in 1:n) for i in 1:n]
    k1 = der(x)
    k2 = der(x .+ 0.5h .* k1)
    k3 = der(x .+ 0.5h .* k2)
    k4 = der(x .+ h .* k3)
    s[r] .= x .+ h / 6 .* (k1 .+ 2 .* k2 .+ 2 .* k3 .+ k4)
    nothing
end

function (c::PID)(t, y)
    r = c.r isa Function ? c.r(t) : c.r
    yo = y[c.output]
    e = r - yo
    if !c.started
        c.yprev = yo
        c.started = true
    end
    # filtered derivative of -y (backward Euler):  Tf ḋ + d = -kd ẏ,  Tf = 1/N
    # (N ≤ 0 or N = Inf: no filter, Tf = 0, a plain backward difference)
    tf = c.N > 0 && isfinite(c.N) ? 1 / c.N : 0.0
    c.dterm = (tf * c.dterm - c.kd * (yo - c.yprev)) / (tf + c.Ts)
    c.yprev = yo
    v = c.kp * e + c.integ + c.dterm
    u = clamp(v, c.umin, c.umax)
    # conditional integration: do not wind up further while saturated in the same direction
    # (the integrator moves v by ki*e, so its sign decides, which matters for negative gains)
    de = c.ki * e
    if !((v > c.umax && de > 0) || (v < c.umin && de < 0))
        c.integ += c.ki * e * c.Ts
    end
    out = zeros(c.ninputs)
    out[c.input] = u
    out
end

"""
    StateFeedback(K, lin::LinearModel; x_ref = lin.x_op, u_ff = lin.u_op)
    StateFeedback(K; x_ref = 0, u_ff = 0, states = nothing)

State feedback `u = u_ff - K (y - x_ref)` for a plant whose outputs are the state
(`Plant(m; outputs = :state)`), e.g. with an LQR gain `K = lqr(sys, Q, R)` from ControlSystems.

**The columns of `K` follow the states of the model it was designed on** (`linearize`'s order
`[qpos; qvel; act]`, e.g. `x, theta, x_dot, theta_dot`), so the plant's outputs must come in that
order: build it with `Plant(m; outputs = :state)`, not `Plant(m)` (the sensors, in their own order).
Given the `LinearModel` (or `states = [...]`), [`simulate`](@ref) checks this before the run and
stops with both orders when they differ; without them it warns once when the plant's outputs
are not the model's state.
"""
struct StateFeedback
    K::Matrix{Float64}
    x_ref::Any
    u_ff::Any
    states::Union{Nothing, Vector{String}}
end
StateFeedback(K::AbstractMatrix; x_ref = 0.0, u_ff = 0.0, states = nothing) =
    StateFeedback(Matrix{Float64}(K), x_ref, u_ff, states === nothing ? nothing : collect(String, states))
StateFeedback(K::AbstractVector; kw...) = StateFeedback(reshape(collect(Float64, K), 1, :); kw...)
StateFeedback(K::AbstractVecOrMat, lin::LinearModel; x_ref = lin.x_op, u_ff = lin.u_op) =
    StateFeedback(K; x_ref, u_ff, states = lin.state_names)

# checked by `simulate` before a run: a gain whose columns do not match the plant's outputs
# would run (and diverge) without any error
check_controller(p, c) = nothing
function check_controller(p, c::StateFeedback)
    ol = output_labels(p)
    size(c.K, 2) == length(ol) || throw(DimensionMismatch(
        "StateFeedback: K has $(size(c.K, 2)) columns but the plant has $(length(ol)) outputs ($(join(ol, ", ")))"))
    if c.states !== nothing
        ol == c.states || error("StateFeedback: K was designed for the states [$(join(c.states, ", "))], but the plant's " *
                                "outputs are [$(join(ol, ", "))]. Build the plant with Plant(m; outputs = :state) " *
                                "(the order of linearize).")
    elseif ol != state_labels(p.model)
        @warn "StateFeedback: the plant's outputs [$(join(ol, ", "))] are not the model's state " *
              "[$(join(state_labels(p.model), ", "))] in that order: K's columns must follow the outputs. " *
              "Use Plant(m; outputs = :state), or StateFeedback(K, lin) to have this checked." maxlog = 1
    end
    nothing
end

function (c::StateFeedback)(t, y)
    xr = c.x_ref isa Function ? c.x_ref(t) : c.x_ref
    uf = c.u_ff isa Function ? c.u_ff(t) : c.u_ff
    uf .- c.K * (y .- xr)
end

"""
    DiscreteController(A, B, C, D; r = 0, output = 1:size(B,2), Ts = nothing)

A discrete-time linear controller `x⁺ = A x + B e`, `u = C x + D e` with `e = r - y[output]`,
stepped once per call. `Ts` is the sample time it was designed for: [`simulate`](@ref) then runs
it at that period (without `Ts`, at the `Ts` given to `simulate`). With
ControlSystemsBase loaded you can build one from any `StateSpace`/transfer function:
`DiscreteController(K, Ts)` discretises a continuous controller with Tustin's method.
"""
mutable struct DiscreteController
    A::Matrix{Float64}
    B::Matrix{Float64}
    C::Matrix{Float64}
    D::Matrix{Float64}
    r::Any
    output::Any
    x::Vector{Float64}
    Ts::Union{Nothing, Float64}
end
DiscreteController(A, B, C, D; r = 0.0, output = 1:size(B, 2), Ts = nothing) =
    DiscreteController(Matrix{Float64}(A), Matrix{Float64}(B), Matrix{Float64}(C), Matrix{Float64}(D), r, output,
                       zeros(size(A, 1)), Ts === nothing ? nothing : Float64(Ts))

reset_controller!(c::DiscreteController) = (fill!(c.x, 0.0); nothing)

function (c::DiscreteController)(t, y)
    r = c.r isa Function ? c.r(t) : c.r
    e = r .- y[c.output]
    e = e isa Number ? [e] : collect(e)
    u = c.C * c.x .+ c.D * e
    c.x = c.A * c.x .+ c.B * e
    u
end

"""
    Decentralized(controllers...)

Several controllers acting together: `u` is the sum of their outputs. The usual MIMO PID — one loop
per output/input pair — is

    Decentralized(PID(kp = 80, ki = 100, kd = 10, output = 1, input = 1, ninputs = 2, r = t -> references()[1], Ts = Ts),
                  PID(kp = 80, ki = 100, kd = 10, output = 2, input = 2, ninputs = 2, r = t -> references()[2], Ts = Ts))
"""
struct Decentralized
    parts::Vector{Any}
    Decentralized(cs...) = new(collect(Any, cs))
end

reset_controller!(c::Decentralized) = (foreach(reset_controller!, c.parts); nothing)

(c::Decentralized)(t, y) = reduce(+, (collect(Float64, p(t, y)) for p in c.parts))

"""
    reference_signals(controller) -> [(output index, r), …]

The references a controller follows, so [`animate!`](@ref) can draw each dashed beside its output:
`r` is a function of t or a constant. Built in for `PID`, `DiscreteController` and `Decentralized`;
none for other controllers. Add a method for your own controller type, e.g.
`KinetusLab.reference_signals(c::MyCtrl) = [(1, c.r)]`.
"""
reference_signals(c) = Tuple{Int, Any}[]
reference_signals(c::PID) = Tuple{Int, Any}[(c.output, c.r)]
function reference_signals(c::DiscreteController)
    outs = collect(c.output)
    [(o, t -> (v = c.r isa Function ? c.r(t) : c.r; v isa Number ? v : v[k])) for (k, o) in enumerate(outs)]
end
reference_signals(c::Decentralized) = reduce(vcat, map(reference_signals, c.parts); init = Tuple{Int, Any}[])
reference_value(r, t) = Float64(r isa Function ? r(t) : r)

check_controller(p, c::Decentralized) = foreach(x -> check_controller(p, x), c.parts)

"""
    probes(controller) -> (names, values)

Inner signals of a controller that [`animate!`](@ref) streams to the app beside the outputs (the
Scope signals of a KinetusLab diagram for a `BlockController`). Default: none. Add a method for your own
controller type to watch, e.g., a sliding variable and an adaptive gain:

```julia
mutable struct MySMC; s::Float64; eta::Float64; end
(c::MySMC)(t, y) = (c.s = y[2] + 5y[1]; c.eta += 0.01abs(c.s); [-c.eta * sign(c.s)])
KinetusLab.probes(c::MySMC) = (["s", "eta"], [c.s, c.eta])
```

The names must not change during a run. A controller can also say which references it follows
with a method of `KinetusLab.reference_signals(c)` returning `(output index, r)` pairs (`r` a
function of t or a constant); they are plotted dashed beside their output.
"""
probes(c) = (String[], Float64[])
probes(c::BlockController) = (c.probe_names, c.probes)
probes(c::Decentralized) = (reduce(vcat, (probes(p)[1] for p in c.parts); init = String[]),
                            reduce(vcat, (probes(p)[2] for p in c.parts); init = Float64[]))

"""
    sample_time(controller) -> Ts or nothing

The sample time a controller was built for (`PID`, a `DiscreteController` or `BlockController`
given `Ts`, a `Decentralized` of those), or `nothing` when it works at any rate (a function,
`StateFeedback`). [`simulate`](@ref) runs the controller at this period. Add a method for your
own controller type if its arithmetic assumes a step.
"""
sample_time(c) = nothing
sample_time(c::PID) = c.Ts
sample_time(c::DiscreteController) = c.Ts
sample_time(c::BlockController) = c.Ts
function sample_time(c::Decentralized)
    ts = unique(filter(!isnothing, map(sample_time, c.parts)))
    isempty(ts) && return nothing
    all(t -> isapprox(t, ts[1]; rtol = 1e-9), ts) ||
        error("the parts of this Decentralized controller have different sample times: $(join(ts, ", ")) s")
    ts[1]
end
