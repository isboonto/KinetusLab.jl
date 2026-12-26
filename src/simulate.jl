# Closed-loop and open-loop simulation with a Julia controller in the loop.

"""
    SimResult

Result of [`simulate`](@ref). Fields: `t` (N), `y` (N × outputs, the true outputs), `u` (N × inputs,
the commands: clamped to the actuators' `ctrlrange`, as MuJoCo clamps them), `qpos` (N × nq),
`qvel` (N × nv), the `output_names` / `input_names`, `ym` (N × outputs: what the controller
measured, with `noise` and `output_disturbance`; empty when neither was given), `info` (how the run
was made: model, the SHA-1 of the MJCF it was loaded from, its parameter changes, h, Ts,
integrator, seed, initial state, noise, delay, note; written into the header of
[`write_csv`](@ref)) and `ua` (N × inputs: the actuator force MuJoCo applied, gain·u + bias after
the actuator's `forcerange`; for a motor with a "Torque limit" this is the torque the joint got,
which `u` is not when the command exceeds the limit; empty for actuators with several outputs).
`res[name]` (or `res[:name]`) returns one output (or input) as a vector. `res(t)` gives the outputs
at time `t` (a vector, linear interpolation between the samples, clamped to the run), `res(t, name)`
one output or input; `t` may be a vector (`res(0:0.1:1, :x)`).
"""
struct SimResult
    t::Vector{Float64}
    y::Matrix{Float64}
    u::Matrix{Float64}
    qpos::Matrix{Float64}
    qvel::Matrix{Float64}
    output_names::Vector{String}
    input_names::Vector{String}
    ym::Matrix{Float64}
    info::Dict{String, Any}
    ua::Matrix{Float64}
end
SimResult(t, y, u, qpos, qvel, output_names, input_names) =
    SimResult(t, y, u, qpos, qvel, output_names, input_names, zeros(0, 0), Dict{String, Any}(), zeros(0, 0))
SimResult(t, y, u, qpos, qvel, output_names, input_names, ym, info) =
    SimResult(t, y, u, qpos, qvel, output_names, input_names, ym, info, zeros(0, 0))

function Base.getindex(r::SimResult, name::AbstractString)
    k = findfirst(==(name), r.output_names)
    k !== nothing && return r.y[:, k]
    k = findfirst(==(name), r.input_names)
    k !== nothing && return r.u[:, k]
    error("no output or input named '$name'; outputs: $(join(r.output_names, ", ")); inputs: $(join(r.input_names, ", ")) " *
          "(names inside subsystems follow their ports, e.g. Arm.Q1 (README: Subsystems))")
end
Base.getindex(r::SimResult, name::Symbol) = r[String(name)]

# linear interpolation of the columns of `v` (N × k) at time `t`, clamped to [t₁, t_N]
function interp_row(t::Vector{Float64}, v::AbstractMatrix, x::Real)
    isempty(t) && error("the run has no samples")
    x <= t[1] && return v[1, :]
    x >= t[end] && return v[end, :]
    i = searchsortedlast(t, x)
    w = (x - t[i]) / (t[i+1] - t[i])
    (1 - w) .* v[i, :] .+ w .* v[i+1, :]
end
(r::SimResult)(t::Real) = interp_row(r.t, r.y, t)
(r::SimResult)(t::AbstractVector) = permutedims(reduce(hcat, [r(x) for x in t]))
function (r::SimResult)(t::Real, name::Union{AbstractString, Symbol})
    v = r[String(name)]
    interp_row(r.t, reshape(v, :, 1), t)[1]
end
(r::SimResult)(t::AbstractVector, name::Union{AbstractString, Symbol}) = [r(x, name) for x in t]

Base.show(io::IO, r::SimResult) =
    print(io, "SimResult($(length(r.t)) samples, t = 0…$(round(r.t[end], sigdigits=4)) s, outputs: $(join(r.output_names, ", ")))")

"""
    reset_controller!(c)

Called by [`simulate`](@ref) before a run so a stateful controller starts fresh. Add a method
for your own controller types; plain functions need nothing.
"""
reset_controller!(c) = nothing

"""
    simulate(p::Plant, controller = nothing; T, Ts = sample_time(controller) or timestep,
             qpos = nothing, qvel = nothing, act = nothing, keyframe = nothing, disturbance = nothing) -> SimResult

Simulate `p` for `T` seconds with MuJoCo's nonlinear dynamics. Every `Ts` seconds the
controller is called as `u = controller(t, y)` with the measured outputs `y`, and `u` is held
until the next call (zero-order hold, like a digital controller).

`Ts` defaults to the controller's own sample time ([`sample_time`](@ref): a `PID`'s `Ts`), else the
physics time step. The controller runs every `round(Ts/timestep)` physics steps; a `Ts` that is
not a multiple of the time step gets a warning, and a controller built for a different sample
time than the one it would run at is an error (its integrator and derivative would be wrong).
`controller` can be:

* a function `(t, y) -> u` (feedback; ignore `y` for an open-loop input such as a step),
* a constant vector (constant input), or `nothing` (zero input),
* one of the built-in controllers: [`PID`](@ref), [`StateFeedback`](@ref), or a ControlSystems
  `StateSpace` wrapped with `DiscreteController` (when ControlSystemsBase is loaded).

`disturbance(t)` is added to `u` at every physics step (an input disturbance).

Measurement and timing effects (a real loop's imperfections):

* `noise = σ` (a number, or one per output) adds white Gaussian noise of standard deviation σ to
  the outputs the controller sees, drawn at every physics step: `seed = n` makes the run
  repeatable (a `Random.Xoshiro(n)`, and `info` records the seed); `rng` takes your own generator
  instead (recorded as "user-supplied", since its seed cannot be read back); with neither, Julia's
  default generator gives a different run each time. `output_disturbance(t)` (a number or one per
  output) is added too. `res.y` stays the true output, `res.ym` is the measured one.
* `delay = n` applies each controller output `n` controller calls later (zeros before), e.g. the
  computation time of a digital controller: `delay = 1` is one sample `Ts`. (Without it, u acts
  in the same step it is computed from y, as in KinetusLab's diagram: its ▶ Run equals `simulate`
  with `Ts` = the time step and `delay = 0`.)

With `noise = 0`, no `output_disturbance` and `delay = 0` the run is bit-identical to one without
them.
`callback(t, d)` is called at every physics step with the time and the `KinetusLab.Data` (e.g. to show it
live: see [`animate!`](@ref)); when it returns `:stop` the simulation ends there.
`record(t, y, u)` is called at every physics step with the outputs and the applied inputs (before
`callback`), e.g. to plot them while the simulation runs.
The initial state is the model's `qpos0` (or a keyframe), overridden by `qpos`/`qvel`/`act`;
`info` records the one used (`qpos0`, `qvel0`). `note = "LQR, Q = I"` adds a line of your own to
`info` and the CSV header.

When the run diverges (NaN/Inf or huge accelerations), MuJoCo resets the simulation: the result
then stops at the last good sample, and `on_diverge = :warn` (default) gives one warning,
`on_diverge = :error` throws instead (useful in Monte-Carlo scripts). The same holds when the
controller returns a control MuJoCo would ignore (non-finite or |u| > 1e10: MuJoCo zeroes every
control and runs on, so the loop is no longer closed), and when a `BlockController`'s state or
probe signal blows up (non-finite or > 1e12), as KinetusLab's ▶ Run does.

A cart on a drawn track (the cart-poles: the model has a `<numeric name="travel_x" data="-5.86 5.86"/>`)
ends the run, with a warning, where it would leave the track, as in the app. `track_end = :ignore`
lets it run on.
"""
function simulate(p::Plant, controller = nothing; T::Real, Ts::Union{Real, Nothing} = nothing,
                  qpos = nothing, qvel = nothing, act = nothing, keyframe = nothing, disturbance = nothing,
                  callback = nothing, record = nothing, on_diverge::Symbol = :warn,
                  noise = 0.0, rng = nothing, seed::Union{Integer, Nothing} = nothing, output_disturbance = nothing,
                  delay::Integer = 0, note::AbstractString = "", track_end::Symbol = :stop)
    track_end in (:stop, :ignore) || throw(ArgumentError("track_end must be :stop or :ignore, not :$track_end"))
    on_diverge in (:warn, :error) || throw(ArgumentError("on_diverge must be :warn or :error, not :$on_diverge"))
    seed !== nothing && rng !== nothing && throw(ArgumentError("give seed or rng, not both"))
    gen = seed !== nothing ? Random.Xoshiro(seed) : something(rng, Random.default_rng())
    delay >= 0 || throw(ArgumentError("delay must be 0 or more controller calls (got $delay)"))
    check_controller(p, controller)
    m = p.model
    dt = m.timestep
    nsteps = round(Int, T / dt)
    every = controller_period(controller, Ts, dt)
    d = Data(m)
    reset!(d; keyframe)
    set_state!(d; qpos, qvel, act)
    forward!(d)
    reset_controller!(controller)
    nin, nout = length(p.inputs), length(p.outputs)
    N = nsteps + 1
    t = zeros(N); Y = zeros(N, nout); U = zeros(N, nin); Q = zeros(N, m.nq); V = zeros(N, m.nv)
    # F195: the force MuJoCo applied (after forcerange), one per input, when every actuator has one output
    single = m.nu == Int(field(m, :nout))
    UA = single ? zeros(N, nin) : zeros(0, 0)
    applied!(k) = single && (UA[k, :] = data_array(d, :actuator_force, m.nu)[p.inputs])
    u = zeros(nin)
    σ = noise isa Number ? fill(Float64(noise), nout) : collect(Float64, noise)
    length(σ) == nout || throw(DimensionMismatch("noise: $(length(σ)) values for $nout outputs"))
    noisy = any(!=(0), σ)
    measuring = noisy || output_disturbance !== nothing
    YM = measuring ? zeros(N, nout) : zeros(0, 0)
    queue = [zeros(nin) for _ in 1:delay]           # controller outputs waiting to be applied
    # MuJoCo clamps controls to ctrlrange (unless the clampctrl flag is disabled): record what is applied
    clampflag = (Int(field(m, :opt_disableflags)) & mjDSBL_CLAMPCTRL) == 0
    cr = ctrl_range(m; forcerange = false)[p.inputs, :]
    lo, hi = clampflag ? (cr[:, 1], cr[:, 2]) : (fill(-Inf, nin), fill(Inf, nin))
    # mj_step leaves sensordata at the state *before* the step; recompute it at the current
    # state so the controller sees y(t_k) (costs one extra mj_forward per step)
    fresh = any(o -> o.kind === :sensor, p.outputs)
    t0 = sim_time(d)
    tracks = track_end === :stop ? travels(m) : Travel[]
    for k in 1:N
        tk = snap_time(t0 + (k - 1) * dt)   # not MuJoCo's running sum of dt: 0.7 s, not 0.7000000000000005
        fresh && k > 1 && c_forward(m.ptr, d.ptr)
        y = read_outputs(p, d)
        ym = y
        if measuring
            ym = copy(y)
            noisy && (ym .+= σ .* randn(gen, nout))
            output_disturbance === nothing || (ym .+= output_disturbance(tk))
            YM[k, :] = ym
        end
        if (k - 1) % every == 0
            unew = call_controller(controller, tk, ym, nin)
            blew = controller_blew_up(controller)
            if blew !== nothing
                N = max(k - 1, 1)
                msg = "the simulation became unstable at t = $(round(tk, sigdigits = 4)) s ($blew); the result stops there"
                on_diverge === :error && error(msg)
                @warn msg
                break
            end
            if delay == 0
                u = unew
            else
                push!(queue, unew)
                u = popfirst!(queue)
            end
        end
        ua = clamp.(disturbance === nothing ? u : u .+ disturbance(tk), lo, hi)
        t[k] = tk; Y[k, :] = y; U[k, :] = ua; Q[k, :] = KinetusLab.qpos(d); V[k, :] = KinetusLab.qvel(d)
        record !== nothing && record(tk, y, ua)
        stop = callback !== nothing && callback(tk, d) === :stop
        if stop || k == N
            # the last sample's applied force: the controls written and the forces computed, no step
            if single && all(v -> isfinite(v) && abs(v) <= BADCTRL_MAX, ua)
                write_inputs!(p, d, ua)
                c_forward(m.ptr, d.ptr)
                applied!(k)
            end
            stop && (N = k)
            break
        end
        # MuJoCo zeroes every control that is non-finite or above mjMAXVAL (mjWARN_BADCTRL) and runs on
        if any(v -> !isfinite(v) || abs(v) > BADCTRL_MAX, ua)
            N = max(k - 1, 1)
            msg = "MuJoCo ignored the control from t = $(round(tk, sigdigits = 4)) s (non-finite or huge u): the loop " *
                  "is no longer closed; the result stops there"
            on_diverge === :error && error(msg)
            @warn msg
            break
        end
        write_inputs!(p, d, ua)
        c_step(m.ptr, d.ptr)
        applied!(k)             # mj_step computed the actuator forces of this step
        # MuJoCo resets the data (its clock jumps back to 0) when the accelerations blow up
        if sim_time(d) < tk + 0.5dt || !all(isfinite, KinetusLab.qpos(d))
            N = k
            msg = "MuJoCo reset the simulation at t = $(round(tk, sigdigits = 4)) s (NaN/Inf or huge accelerations: " *
                  "the run diverged); the result stops there"
            on_diverge === :error && error(msg)
            @warn msg
            break
        end
        # a cart that was on its drawn track and would now leave it (one that started beyond the end runs on)
        off = findfirst(tr -> tr.lo <= Q[k, tr.q] <= tr.hi && !(tr.lo <= KinetusLab.qpos(d)[tr.q] <= tr.hi), tracks)
        if off !== nothing
            N = k
            tr = tracks[off]
            stop_at = KinetusLab.qpos(d)[tr.q] > tr.hi ? tr.hi : tr.lo
            @warn "$(tr.joint) reached the end of its track ($stop_at m) at t = $(round(tk + dt, sigdigits = 4)) s; the result " *
                  "stops there (track_end = :ignore lets it run on)"
            break
        end
    end
    info = run_info(m, dt, every * dt, T)
    measuring && (info["noise"] = σ)
    if noisy
        info["rng"] = seed !== nothing ? "seed $seed (Xoshiro)" :
                      rng !== nothing ? "user-supplied (seed not known)" : "Julia's default (not repeatable: pass seed = n)"
        seed === nothing || (info["seed"] = Int(seed))
    end
    output_disturbance === nothing || (info["output_disturbance"] = true)
    delay > 0 && (info["delay"] = delay)
    info["qpos0"] = Q[1, :]
    info["qvel0"] = V[1, :]
    isempty(note) || (info["note"] = String(note))
    info["controller"] = controller_name(controller)
    # F279: Coulomb friction makes a response amplitude-dependent (frf says so)
    fl = m.nv > 0 && (Int(field(m, :opt_disableflags)) & mjDSBL_FRICTIONLOSS) == 0 ?
         maximum(model_array(m, :dof_frictionloss, m.nv)) : 0.0
    fl > 0 && (info["coulomb friction"] = fl)
    disturbance === nothing || (info["disturbance"] = "given (function)")
    # units for plots (the app's Julia page and plot(res)): one per output and input, "" unknown
    info["output_units"] = output_units(p)
    info["input_units"] = input_units(p)
    SimResult(t[1:N], Y[1:N, :], U[1:N, :], Q[1:N, :], V[1:N, :], output_labels(p), input_labels(p),
              measuring ? YM[1:N, :] : YM, info, single ? UA[1:N, :] : UA)
end

# how far a joint can go on the track drawn for it: q is its index in qpos
const Travel = @NamedTuple{joint::String, q::Int, lo::Float64, hi::Float64}

# the tracks the model marks with <custom><numeric name="travel_<joint>" data="lo hi"/></custom>
function travels(m::Model)
    n = Int(field(m, :nnumeric))
    n == 0 && return Travel[]
    names = names_of(m, 21, n)                 # 21 = mjOBJ_NUMERIC
    adr, len = model_array(m, :numeric_adr, n), model_array(m, :numeric_size, n)
    data = model_array(m, :numeric_data, Int(field(m, :nnumericdata)))
    out = Travel[]
    for (j, joint) in enumerate(joint_names(m))
        i = findfirst(==("travel_$joint"), names)
        (i === nothing || len[i] != 2) && continue
        lo, hi = data[adr[i] + 1], data[adr[i] + 2]
        lo < hi && push!(out, (joint = joint, q = model_array(m, :jnt_qposadr, m.njnt)[j] + 1, lo = lo, hi = hi))
    end
    out
end

"""
    KinetusLab.snap_time(t)

The time of a sample as its decimal number (0.7000000000000001 → 0.7), so `t >= 0.7` is true at the
sample at 0.7 s. KinetusLab rounds the times of its runs the same way.
"""
function snap_time(t::Real)
    q = abs(t) < 4000 ? 1e12 : 1e9
    abs(t) < 4e6 ? round(t * q) / q : Float64(t)
end

"A control MuJoCo does not take (mjMAXVAL): it zeroes every control then (mjWARN_BADCTRL)."
const BADCTRL_MAX = 1e10

# a block signal that blew up (KinetusLab's rule): nothing, or where (see controllers.jl)
controller_blew_up(c) = nothing

# the app's MODEL file is "<name>.kinetuslab.xml" ("<name>.mujoco_lab.xml" before 0.10): the name is "<name>"
model_name(m::Model) = isempty(m.path) ? "(from a string)" : replace(splitext(basename(m.path))[1], r"\.(kinetuslab|mujoco_lab)$" => "")
"SHA-1 (hex) of the MJCF text the model was compiled from, read when it was loaded (F193)."
model_sha1(m::Model) = m.sha1

function run_info(m::Model, h, Ts, T)
    i = Dict{String, Any}("model" => model_name(m), "path" => m.path, "sha1" => model_sha1(m), "changes" => copy(m.changes),
                          "h" => h, "Ts" => Ts, "T" => Float64(T), "integrator" => integrator_text(something(integrator(m), -1)),
                          "date" => utc_now())
    # F278: a saved model says where it came from; several changes get their net effect
    isempty(m.origin) || (i["origin"] = m.origin)
    length(m.changes) > 1 && (i["net change"] = net_change(m.changes))
    i
end

# F278: the controller in a run's info: its type ("PID", "StateFeedback"), "function" for a plain
# function or closure, "none" for an open-loop run without input
controller_name(::Nothing) = "none"
controller_name(::Function) = "function"
controller_name(c) = string(nameof(typeof(c)))

"The date and time now in UTC, \"2026-12-08 14:03 UTC\" (the app's CSV header writes the same)."
function utc_now()
    s = floor(Int, time())
    days, rem = fldmod(s, 86_400)
    # civil date from days since 1970-01-01 (H. Hinnant's algorithm)
    z = days + 719_468
    era = fld(z, 146_097)
    doe = z - era * 146_097
    yoe = (doe - doe ÷ 1460 + doe ÷ 36_524 - doe ÷ 146_096) ÷ 365
    doy = doe - (365yoe + yoe ÷ 4 - yoe ÷ 100)
    mp = (5doy + 2) ÷ 153
    d = doy - (153mp + 2) ÷ 5 + 1
    mo = mp < 10 ? mp + 3 : mp - 9
    y = yoe + era * 400 + (mo <= 2)
    string(lpad(y, 4, '0'), '-', lpad(mo, 2, '0'), '-', lpad(d, 2, '0'), ' ', lpad(rem ÷ 3600, 2, '0'), ':',
           lpad(rem % 3600 ÷ 60, 2, '0'), " UTC")
end

# physics steps per controller call; checks the controller's own sample time against the period
function controller_period(controller, Ts, dt)
    cts = sample_time(controller)
    Ts = Ts === nothing ? something(cts, dt) : Float64(Ts)
    Ts > 0 || throw(ArgumentError("Ts must be positive (got Ts = $Ts)"))
    every = max(1, round(Int, Ts / dt))
    period = every * dt
    if !isapprox(period, Ts; rtol = 1e-9)
        @warn "Ts = $Ts s is not a multiple of the time step $dt s: the controller runs every $every step(s) = $period s"
    end
    if cts !== nothing && isapprox(cts, Ts; rtol = 1e-9) && !isapprox(cts, period; rtol = 1e-9)
        throw(ArgumentError("Ts = $cts s is not a multiple of the time step $dt s. Use a multiple of it in the controller " *
                            "and in simulate, for example Ts = $period."))
    end
    if cts !== nothing && !isapprox(cts, period; rtol = 1e-9)
        throw(ArgumentError("the controller was built for Ts = $cts s but would run every $period s " *
                            "(Ts = $Ts, time step $dt s). Give simulate the controller's Ts (or leave it out), " *
                            "or build the controller with Ts = $period."))
    end
    every
end

function call_controller(c, t, y, nin)
    u = c === nothing ? zeros(nin) : c isa AbstractVector ? c : c isa Number ? fill(Float64(c), nin) : c(t, y)
    u = u isa Number ? [Float64(u)] : collect(Float64, u)
    length(u) == nin || throw(DimensionMismatch("the controller returned $(length(u)) values; the plant has $nin inputs"))
    u
end

"""
    step_input(amplitude; t0 = 0.0)

Open-loop step: a controller that returns `amplitude` (number or vector) from `t0` on.
"""
step_input(amplitude; t0 = 0.0) = (t, y) -> t >= t0 ? amplitude : zero.(amplitude)
