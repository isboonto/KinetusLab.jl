# Controller server for the KinetusLab app (its Julia controller runs): the app runs the physics and the 3-D view,
# Julia runs the controller. One text line per message over stdin/stdout:
#
#   app → Julia                                         Julia → app
#   (start)                                             HELLO <KinetusLab version> <MuJoCo version>
#   SETUP[@slot] <model.xml>\t<script.jl>[\tTs=<s>]     READY[@slot] <key=value fields, tab separated>
#                                                       |  ERR[@slot] <msg>
#   STEP[@slot] <t> <qpos…> | <qvel…> | <act…> [| <r…> [| <k dy>…]]
#                                                       U <u…> | <y…>                     |  ERR <msg>
#   RESET[@slot]                                        OK
#   QUIT                                                (exits)
#
# Slots: several controllers can be loaded at once (up to app version 0.10.12 the app used "main"
# for scripts and "pid" for its PID); a command without @slot uses "main". The replies to SETUP carry the slot when the command did,
# so the app can tell them from the reply to a STEP sent in between.
#
# Ts: when SETUP gives the sample time, the script sees it as `Ts` and the app's value is used even if
# the script assigns another one (a note goes to the console).
#
# The optional STEP fields come from the app's block diagram: the references r₁…rₙ (what
# `references()` returns, `reference()` is r₁) and output disturbances: pairs "k dy" adding dy to
# output k (1-based) before the controller sees y. Error messages have their newlines escaped as "\n".
# Everything the user's script prints goes to stderr, which the app shows in its console; stdout
# carries only the protocol.

const SCRIPT_HELP = """
The script runs with `m` (the app's current model, a KinetusLab.Model), `model_path` and `Ts` (the
sampling time set in the app) defined, after `using KinetusLab, LinearAlgebra` (and `using
ControlSystemsBase` when it is installed). It must define

    controller    # any (t, y) -> u callable: a function, PID(...), StateFeedback(K), DiscreteController(...)

and may define

    plant         # default: Plant(m; outputs = :state) when possible, else Plant(m)
    qpos0, qvel0  # initial state for the app's run (full nq / nv vectors)

`reference()` returns the reference r(t) chosen in the app's block diagram, `references()` all of
them (one per loop output of a MIMO loop).
"""

const APP_REFERENCES = Ref(Float64[0.0])

"""
    reference()
    reference(t)

The reference r(t) chosen in the KinetusLab app's block diagram (step, square, sine, ramp), at the
time of the current controller call — for a MIMO loop the first one (see [`references`](@ref)). `t` is
ignored, so `reference` can be passed wherever a function of time is expected, e.g.
`PID(...; r = reference)`. Outside the app it is 0 unless set with [`set_reference!`](@ref).
"""
reference(t = nothing) = isempty(APP_REFERENCES[]) ? 0.0 : APP_REFERENCES[][1]

"""
    references()
    references(t)

All references of the app's block diagram, one per loop output (a vector; `references()[i]` belongs
to the i-th selected output). For a single loop it is `[reference()]`.
"""
references(t = nothing) = copy(APP_REFERENCES[])

"""
    set_reference!(r)

Set the value(s) [`reference`](@ref) / [`references`](@ref) return (the app does this before every
controller call): a number or a vector.
"""
set_reference!(r::Real) = (APP_REFERENCES[] = [Float64(r)]; nothing)
set_reference!(r::AbstractVector) = (APP_REFERENCES[] = collect(Float64, r); nothing)

mutable struct ServerState
    model::Union{Nothing,Model}
    data::Union{Nothing,Data}
    plant::Union{Nothing,Plant}
    controller::Any
    Ts::Float64
    script::Union{Nothing,String}
end

ServerState() = ServerState(nothing, nothing, nothing, nothing, 0.01, nothing)

escape_msg(s) = replace(String(s), "\r" => "", "\n" => "\\n")

function errmsg(e, bt, script)
    io = IOBuffer()
    showerror(io, e)
    # point at the line of the user's script, if the error happened there
    if !(e isa LoadError) && script !== nothing
        for fr in Base.stacktrace(bt)
            if basename(String(fr.file)) == basename(script)
                print(io, "\n  at script line ", fr.line)
                break
            end
        end
    end
    String(take!(io))
end

fmtnum(x) = isfinite(x) ? repr(Float64(x)) : (isnan(x) ? "NaN" : (x > 0 ? "Inf" : "-Inf"))
joinnums(v) = join((fmtnum(x) for x in v), ' ')

function default_plant(m::Model)
    m.nq == m.nv ? Plant(m; outputs = :state) : Plant(m)
end

"""
    setup!(st, xml, script; Ts = nothing)

Load the model and run the script; `Ts` (the app's sampling time) is defined before the script runs
and wins over a value the script assigns.
"""
function setup!(st::ServerState, xml::AbstractString, script::AbstractString; Ts = nothing)
    st.plant = nothing                       # a failed setup must not leave an old controller running
    st.controller = nothing
    st.script = String(script)
    m = load_model(xml)
    mod = Module(:KinetusLabScript)
    Core.eval(mod, :(using KinetusLab, LinearAlgebra))
    if Base.find_package("ControlSystemsBase") !== nothing
        Core.eval(mod, :(using ControlSystemsBase))
    end
    Core.eval(mod, :(const m = $m))
    Core.eval(mod, :(const model_path = $(String(xml))))
    Ts === nothing || Core.eval(mod, :(Ts = $(Float64(Ts))))
    Base.include(mod, script)
    # the script's bindings and methods are newer than this running code (world age): look them up
    # and call them through invokelatest
    has(name) = Base.invokelatest(isdefined, mod, name)
    get(name) = Base.invokelatest(getfield, mod, name)
    has(:controller) || error("the script must define `controller`, e.g.  controller = (t, y) -> [0.0]

" * SCRIPT_HELP)
    plant = has(:plant) ? get(:plant) : default_plant(m)
    plant isa Plant || error("`plant` must be a Plant, e.g. plant = Plant(m; outputs = [\"theta\"])")
    plant.model === m || plant.model.path == m.path || error("`plant` must be built from `m`, the app's model")
    script_ts = has(:Ts) ? Float64(get(:Ts)) : 0.01
    if Ts === nothing
        Ts = script_ts
    elseif !isapprox(script_ts, Ts; rtol = 1e-9)
        println(stderr, "note: the script sets Ts = $(script_ts) s; the app's sampling time Ts = $(Ts) s is used")
    end
    Ts = Float64(Ts)
    Ts > 0 || error("Ts must be positive")
    ctrl = get(:controller)
    q0 = has(:qpos0) ? collect(Float64, get(:qpos0)) : Float64[]
    v0 = has(:qvel0) ? collect(Float64, get(:qvel0)) : Float64[]
    isempty(q0) || length(q0) == m.nq || error("qpos0 must have nq = $(m.nq) values")
    isempty(v0) || length(v0) == m.nv || error("qvel0 must have nv = $(m.nv) values")
    d = Data(m)
    # warm-up call (compiles the controller now rather than during the run), then reset it
    reset!(d)
    isempty(q0) || set_qpos!(d, q0)
    isempty(v0) || set_qvel!(d, v0)
    forward!(d)
    # (the warm-up sees a zero reference for every output, as the app sends one per loop output)
    set_reference!(zeros(max(length(plant.outputs), 1)))
    Base.invokelatest(call_controller, ctrl, 0.0, read_outputs(plant, d), length(plant.inputs))
    Base.invokelatest(reset_controller!, ctrl)
    st.model, st.data, st.plant, st.controller, st.Ts = plant.model, Data(plant.model), plant, ctrl, Ts
    fields = ["Ts=" * fmtnum(Ts),
              "inputs=" * join(string.(plant.inputs .- 1), ','),
              "input_names=" * join(input_labels(plant), ';'),
              "outputs=" * join(output_labels(plant), ';'),
              "qpos0=" * join(fmtnum.(q0), ','),
              "qvel0=" * join(fmtnum.(v0), ',')]
    "READY " * join(fields, '\t')
end

parsenums(s) = [parse(Float64, x) for x in split(s)]

function serve_step(st::ServerState, args::AbstractString)
    st.plant === nothing && error("no script loaded")
    parts = split(args, '|')
    length(parts) in (3, 4, 5) || error("malformed STEP")
    length(parts) >= 4 && set_reference!(parsenums(parts[4]))
    dist = length(parts) == 5 ? parsenums(parts[5]) : Float64[]
    iseven(length(dist)) || error("malformed STEP disturbances")
    head = parsenums(parts[1])
    t, q = head[1], head[2:end]
    v, a = parsenums(parts[2]), parsenums(parts[3])
    d = st.data
    set_time!(d, t)
    set_qpos!(d, q)
    set_qvel!(d, v)
    length(a) > 0 && set_act!(d, a)
    forward!(d)
    y = read_outputs(st.plant, d)
    for i in 1:2:length(dist)
        k = round(Int, dist[i])
        1 <= k <= length(y) && (y[k] += dist[i+1])
    end
    u = Base.invokelatest(call_controller, st.controller, t, y, length(st.plant.inputs))
    "U " * joinnums(u) * " | " * joinnums(y)
end

"""
    serve(input = stdin, output = stdout)

Run the controller server the KinetusLab app uses for its Julia controller runs (see the protocol at the top of
`server.jl`). Not needed for scripts and notebooks.
"""
function serve(input::IO = stdin, output::IO = stdout)
    proto = output
    # user output (println in scripts) must not mix with the protocol
    output === stdout && redirect_stdout(stderr)
    send(s) = (println(proto, s); flush(proto))
    slots = Dict{String,ServerState}()
    slot(name) = get!(ServerState, slots, name)
    send("HELLO $(pkgversion(KinetusLab)) $(mujoco_version())")
    while !eof(input)
        line = readline(input)
        word, rest = let i = findfirst(' ', line)
            i === nothing ? (line, "") : (line[1:i-1], line[i+1:end])
        end
        cmd, name = let j = findfirst('@', word)
            j === nothing ? (word, "") : (word[1:j-1], word[j+1:end])
        end
        st = slot(isempty(name) ? "main" : name)
        tag = isempty(name) ? "" : "@" * name
        try
            if cmd == "STEP"
                send(serve_step(st, rest))
            elseif cmd == "SETUP"
                fields = split(rest, '\t')
                length(fields) >= 2 || error("malformed SETUP")
                ts = nothing
                for f in fields[3:end]
                    k, v = split(f, '='; limit = 2)
                    k == "Ts" && (ts = parse(Float64, v))
                end
                try
                    reply = setup!(st, fields[1], fields[2]; Ts = ts)
                    send("READY" * tag * reply[6:end])
                catch e
                    send("ERR" * tag * " " * escape_msg(errmsg(e, catch_backtrace(), st.script)))
                end
            elseif cmd == "RESET"
                st.controller === nothing || Base.invokelatest(reset_controller!, st.controller)
                send("OK")
            elseif cmd == "PING"
                send("OK")
            elseif cmd == "QUIT"
                break
            elseif !isempty(cmd)
                send("ERR unknown command '$cmd'")
            end
        catch e
            send("ERR " * escape_msg(errmsg(e, catch_backtrace(), st.script)))
        end
        flush(stderr)
    end
    nothing
end
