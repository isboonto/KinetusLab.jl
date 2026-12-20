# Driving the KinetusLab app from Julia (an IDE, the REPL or a Pluto notebook): the app is the
# 3-D viewer and plotter, Julia does the work.
#
# Protocol (TCP on 127.0.0.1, one text line per command; the app answers `OK …` or `ERR …`,
# except FRAME, which has no answer so it can be sent at video rate):
#   HELLO                         → OK <app name and version>
#   MODEL                         → OK <path of the app's current MJCF>\t<name>
#   LOAD <name>\t<path>[\tkeep]   → OK      (the app shows that model on every page; `keep`: the
#                                 Julia page keeps its plotted series)
#   FRAME <t>\t<q1 q2 …>          (no answer) the 3-D view shows this state
#   TRAJ <t…>\t<qpos row by row…>[\tpaused] → OK  a trajectory for the 3-D player (replayed now
#                                 unless `paused`)
#   SERIES clear                  → OK      forget the plotted series
#   SERIES <y|u>\t<name>\t<t…>\t<v…>[\t<style>] → OK   add a series to the output (y) or input (u)
#                                 plot; style: `color=#1f77b4;dash=dash|dot;width=2;unit=rad` (any part)
#   STATUS <text>                 → OK      shown in the app's status bar
#   TIMING                        → OK <T> <Ts>  the simulation time and sampling time set in the app
#   POLL                          → OK run | OK stop   (stop: the app's ■ Stop was pressed)
#   LIVE begin\t<y names;…>\t<u names;…>[\t<probe names;…>[\t<y units;…>\t<u units;…>]] → OK
#                                 a live run starts: the plots restart empty (probes: inner controller
#                                 signals, e.g. Scope signals; units: one per name, empty if unknown)
#   LIVE <t…>\t<y rows…>\t<u rows…>[\t<probe rows…>]  (no answer) samples of the live run

using Sockets

const LAB_PORT = 47801

"""
    Lab

A connection to a running KinetusLab app, made with [`connect_lab`](@ref).
"""
mutable struct Lab
    sock::TCPSocket
    port::Int
    app::String
end

Base.show(io::IO, l::Lab) = print(io, "Lab(", l.app, " on port ", l.port, isopen(l.sock) ? "" : ", closed", ")")

"""
    connect_lab(; port = 47801) -> Lab

Connect to the KinetusLab app running on this computer (start the app first). Then the app shows
what Julia sends: `lab_model(lab)` is the model the app shows, `show_model!(lab, m)` makes the app
show another one, `show!(lab, result)` replays a simulation in 3-D and plots it, and
`animate!(lab, plant, controller; T)` runs a simulation live in the app's 3-D view.
The port can also be set with `ENV["MUJOCO_LAB_LINK_PORT"]`.
"""
function connect_lab(; port::Integer = parse(Int, get(ENV, "MUJOCO_LAB_LINK_PORT", string(LAB_PORT))))
    sock = try
        Sockets.connect(ip"127.0.0.1", port)
    catch e
        error("could not reach KinetusLab on port $port — is the app running? ($(sprint(showerror, e)))")
    end
    l = Lab(sock, port, "")
    hello = request(l, "HELLO")
    # newer apps add "pid=<process id> port=<port> model=<name>": say which app this is and what it
    # shows, so a script that reached another copy of the app can tell (F154, F203)
    pid = match(r"pid=(\d+)", hello)
    model = match(r"model=(.*)$", hello)
    l.app = String(strip(replace(hello, r"\s*model=.*$" => "", r"\s*pid=\d+" => "", r"\s*port=\d+" => "")))
    about = String[]
    pid === nothing || push!(about, "process $(pid[1])")
    model === nothing || push!(about, "model \"$(strip(model[1]))\"")
    println(stderr, "Connected to ", l.app, isempty(about) ? "" : " (" * join(about, ", ") * ")", " on port $port")
    l
end

Base.close(l::Lab) = close(l.sock)

function request(l::Lab, line::AbstractString)
    isopen(l.sock) || error("the connection to KinetusLab is closed: connect_lab() again")
    write(l.sock, line, '\n')
    flush(l.sock)
    reply = readline(l.sock)
    isempty(reply) && !isopen(l.sock) && error("KinetusLab closed the connection")
    startswith(reply, "OK") && return strip(reply[3:end])
    error("KinetusLab: " * (startswith(reply, "ERR") ? strip(reply[4:end]) : reply))
end

nums(v) = join((repr(Float64(x)) for x in v), ' ')

"""
    lab_model(lab::Lab) -> Model

The model the KinetusLab app is showing (the same one every page of the app runs).
"""
function lab_model(l::Lab)
    path, _ = split(request(l, "MODEL"), '\t'; limit = 2)
    load_model(path)
end

"""
    show_model!(lab, m::Model; name, clear = true)
    show_model!(lab, path::AbstractString; name, clear = true)

Make the KinetusLab app show this model on every page (Open-loop, Frequency, Linearisation,
Control, and the Julia page's 3-D view). `clear = false` keeps the curves on the Julia page, to
compare runs of two models (send them with `show!(lab, r; label, clear = false)`).
A model changed with [`set_param!`](@ref) or [`with_params`](@ref) (or compiled from a string) is
saved with [`save_model`](@ref) first and that file is shown, so the 3-D view and the app's pages
show the plant that ran (F193). It goes next to the original when the model uses mesh or texture
files (`<name>.changed.xml`), else to the temporary folder.
"""
function show_model!(l::Lab, m::Model; name = nothing, clear::Bool = true)
    if isempty(m.changes) && !isempty(m.path) && isfile(m.path) && bytes2hex(SHA.sha1(read(m.path))) == m.sha1
        return show_model!(l, m.path; name, clear)
    end
    # the model's own name ("cartpole", also for the app's "cartpole.kinetuslab.xml")
    base = isempty(m.path) ? "model" : model_name(m)
    assets = occursin(r"\bfile\s*=", m.xml)
    dir = assets && !isempty(m.path) ? dirname(m.path) : mkpath(joinpath(tempdir(), "KinetusLab"))
    path = joinpath(dir, assets ? "$base.changed.xml" : "$(base)_$(string(hash((m.sha1, m.changes)); base = 16)).xml")
    save_model(m, path)
    show_model!(l, path; name = something(name, isempty(m.changes) ? base : "$base (changed)"), clear)
end

function show_model!(l::Lab, path::AbstractString; name = nothing, clear::Bool = true)
    isfile(path) || error("no such file: $path")
    nm = name === nothing ? splitext(basename(path))[1] : String(name)
    request(l, "LOAD $nm\t$(abspath(path))" * (clear ? "" : "\tkeep"))
    nothing
end

# ---- series styles (SERIES' fifth field) ----------------------------------------------------

# Makie's / matplotlib's default colours
const LAB_COLORS = ["#1f77b4", "#ff7f0e", "#2ca02c", "#d62728", "#9467bd", "#8c564b", "#e377c2", "#7f7f7f", "#bcbd22", "#17becf"]
const LAB_COLOR_NAMES = Dict(:blue => 1, :orange => 2, :green => 3, :red => 4, :purple => 5, :brown => 6, :pink => 7,
                             :gray => 8, :grey => 8, :olive => 9, :cyan => 10)

"A colour for the app: `\"#rrggbb\"`, a name (`:blue`, `:orange`, `:green`, `:red`, `:purple`, …, `:black`) or a number (the k-th default colour)."
lab_color(c::Integer) = LAB_COLORS[mod1(c, length(LAB_COLORS))]
function lab_color(c::Union{Symbol, AbstractString})
    s = String(c)
    occursin(r"^#[0-9a-fA-F]{6}$", s) && return lowercase(s)
    Symbol(s) === :black && return "#000000"
    haskey(LAB_COLOR_NAMES, Symbol(s)) && return LAB_COLORS[LAB_COLOR_NAMES[Symbol(s)]]
    error("unknown colour '$s': give \"#rrggbb\", a number or one of " * join(sort(collect(keys(LAB_COLOR_NAMES))), ", ") * ", black")
end

function series_style(; color = nothing, linestyle::Symbol = :solid, width = nothing, unit = nothing)
    linestyle in (:solid, :dash, :dot) || error("linestyle must be :solid, :dash or :dot (not :$linestyle)")
    parts = String[]
    color === nothing || push!(parts, "color=" * lab_color(color))
    linestyle === :solid || push!(parts, "dash=$linestyle")
    width === nothing || push!(parts, "width=$(Float64(width))")
    unit === nothing || push!(parts, "unit=" * replace(String(unit), r"[;=\t\n]" => ""))
    join(parts, ';')
end

series_line(panel, name, t, v, style) =
    "SERIES $panel\t$name\t$(nums(t))\t$(nums(v))" * (isempty(style) ? "" : "\t$style")

"""
    frame!(lab, d::Data)
    frame!(lab, t, qpos)

Show one state in the app's 3-D view (fast: no answer is awaited).
"""
frame!(l::Lab, d::Data) = frame!(l, sim_time(d), qpos(d))
function frame!(l::Lab, t::Real, q::AbstractVector)
    write(l.sock, "FRAME ", repr(Float64(t)), '\t', nums(q), '\n')
    nothing
end

"""
    show!(lab, r::SimResult; play = true, clear = true, refs = [], label = nothing, color = nothing)

Send a simulation result to the KinetusLab app: it plots the outputs and inputs on its Julia page
and loads the motion into the 3-D player (`play = true` replays it at once, `false` waits for ▶ Play).
`clear = false` adds to the plots already there. `refs`: `name => values` (at the times `r.t`)
plotted with the outputs, e.g. `"reference r (theta)" => r_values` (drawn dashed, in the reference
colour). Units recorded by `simulate` label the app's panels.

To compare runs, give each a `label` (its curves are named `"theta (label)"`, so a second run does
not replace the first) and a `color` (`:blue`, `"#d62728"`, or a number: one colour for all of the
run's curves):

```julia
show!(lab, r1; label = "kd = 2", color = 1)
show!(lab, r2; label = "kd = 8", color = 2, clear = false, play = false)
```
"""
function show!(l::Lab, r::SimResult; play::Bool = true, clear::Bool = true, refs = Pair{String, Vector{Float64}}[],
               label = nothing, color = nothing)
    lab(n) = label === nothing ? n : "$n ($label)"
    # a reference "reference r (theta)" belongs to "theta (label)"
    labref(n) = label === nothing ? n :
                (m = match(r"^reference r \((.*)\)$", n)) === nothing ? lab(n) : "reference r ($(lab(m[1])))"
    # units (from simulate) label the app's panels: signals with one unit share a panel
    yu = get(r.info, "output_units", fill("", length(r.output_names)))
    uu = get(r.info, "input_units", fill("", length(r.input_names)))
    unit_of(us, k) = k <= length(us) && !isempty(us[k]) ? us[k] : nothing
    clear && request(l, "SERIES clear")
    for (k, n) in enumerate(r.output_names)
        request(l, series_line("y", lab(n), r.t, r.y[:, k], series_style(; color, unit = unit_of(yu, k))))
    end
    # a reference is drawn by the app in the reference colour, dashed
    for (n, v) in refs
        length(v) == length(r.t) || error("show!: reference '$n' has $(length(v)) values for $(length(r.t)) times")
        m = match(r"^reference r \((.*)\)$", n)
        k = m === nothing ? nothing : findfirst(==(m[1]), r.output_names)
        request(l, series_line("y", labref(n), r.t, v,
                               series_style(; linestyle = :dash, unit = k === nothing ? nothing : unit_of(yu, k))))
    end
    for (k, n) in enumerate(r.input_names)
        request(l, series_line("u", lab(n), r.t, r.u[:, k], series_style(; color, unit = unit_of(uu, k))))
    end
    if size(r.qpos, 2) > 0
        request(l, "TRAJ $(nums(r.t))\t$(nums(vec(permutedims(r.qpos))))" * (play ? "" : "\tpaused"))
    end
    nothing
end

"""
    lab_plot!(lab, t, v; name = "y", panel = :y, clear = false,
              color = nothing, linestyle = :solid, width = nothing, unit = nothing)

Plot any signal in the app's Julia page (`panel = :y` the outputs, `:u` the inputs). A signal with
the same name replaces the earlier one. Style: `color` (`"#rrggbb"`, `:blue`, `:red`, … or a number),
`linestyle = :solid | :dash | :dot`, `width` (pixels, default 2), `unit` (e.g. `"rad"`: signals with
the same unit share a panel, labelled with it). (Also `plot!(lab, t, v)` once Makie is loaded, or
`KinetusLab.plot!(lab, t, v)`: the name `lab_plot!` keeps clear of Makie's own `plot!`.)
"""
function lab_plot!(l::Lab, t::AbstractVector, v::AbstractVector; name = "y", panel::Symbol = :y, clear::Bool = false,
                   color = nothing, linestyle::Symbol = :solid, width = nothing, unit = nothing)
    length(t) == length(v) || error("t and v must have the same length")
    st = series_style(; color, linestyle, width, unit)
    clear && request(l, "SERIES clear")
    request(l, series_line(panel === :u ? "u" : "y", name, t, v, st))
    nothing
end

"""
    status!(lab, text)

Show a message in the app's status bar.
"""
function status! end

# the old name, not exported (it would clash with Makie's `plot!`); with Makie loaded, `plot!(lab, …)` works too
plot!(l::Lab, args...; kw...) = lab_plot!(l, args...; kw...)

status!(l::Lab, text::AbstractString) = (request(l, "STATUS " * replace(text, '\n' => ' ')); nothing)

"""
    lab_timing(lab) -> (T = …, Ts = …)

The simulation time `T` and the controller's sampling time `Ts` set in the KinetusLab app (its
Control ▸ Julia page). [`animate!`](@ref) uses them when you give no `T` / `Ts` of your own; build
controllers with the same `Ts`:

```julia
T, Ts = lab_timing(lab)
pid = PID(kp = 100, ki = 150, kd = 8, r = 0.1, Ts = Ts)
```
"""
function lab_timing(l::Lab)
    v = parse.(Float64, split(request(l, "TIMING")))
    length(v) >= 2 || error("KinetusLab sent no timing")
    (T = v[1], Ts = v[2])
end

"""
    set_sample_time!(controller, Ts)

Make a controller use the sampling time `Ts` (PID and Decentralized; other controllers are left
as they are), e.g. `set_sample_time!(pid, lab_timing(lab).Ts)`. Neither [`simulate`](@ref) nor
[`animate!`](@ref) changes a controller's `Ts` themselves.
"""
set_sample_time!(c, Ts) = c
set_sample_time!(c::PID, Ts) = (c.Ts = Float64(Ts); c)
set_sample_time!(c::Decentralized, Ts) = (foreach(p -> set_sample_time!(p, Ts), c.parts); c)

# the app's ■ Stop: asked every few tenths of a second while animating
stop_requested(l::Lab) = try request(l, "POLL") == "stop" catch; false end

# A POLL whose answer is read later, so the paced loop never waits for the app (F133).
mutable struct Poller
    l::Lab
    task::Union{Nothing, Task}
end
Poller(l::Lab) = Poller(l, nothing)
# true when an earlier POLL answered "stop"; sends the next POLL when the last one has answered
function poll!(pl::Poller)
    if pl.task !== nothing
        istaskdone(pl.task) || return false
        r = fetch(pl.task)
        pl.task = nothing
        r && return true
    end
    try
        write(pl.l.sock, "POLL\n"); flush(pl.l.sock)
        pl.task = @async try strip(readline(pl.l.sock)) == "OK stop" catch; false end
    catch
    end
    false
end
# wait for an outstanding answer before the next request (its reply would be read as theirs)
finish!(pl::Poller) = (pl.task === nothing || (try fetch(pl.task) catch end); pl.task = nothing; nothing)

"""
    animate!(lab, p::Plant, controller = nothing; speed = 1.0, fps = 60, kwargs...) -> SimResult

Simulate like [`simulate`](@ref) while the app shows it as it happens (paced to real time ×
`speed`): the 3-D view moves and the output and input plots grow sample by sample. At the end the
full result is sent (plots at every step with the references, and ▶ Play replays it) and returned,
and one line gives the real-time factor achieved (a warning below 0.95). A controller's inner
signals ([`probes`](@ref)) and references are plotted too.

`T` and `Ts` given here are used; without them, `T` is the simulation time set in the app and
`Ts` is the controller's own sample time (a `PID`'s `Ts`), else the app's ([`lab_timing`](@ref)).
One line says which values were used. The controller is never changed: one built for another `Ts`
than the one it would run at is an error, as in `simulate`. The app's ■ Stop ends the run early
(the result so far is returned and shown).
"""
function animate!(l::Lab, p::Plant, controller = nothing; speed::Real = 1.0, fps::Real = 60, kwargs...)
    kw = Dict{Symbol, Any}(kwargs)
    app = try lab_timing(l) catch; nothing end
    src = Dict{Symbol, String}()
    for k in (:T, :Ts)
        haskey(kw, k) && (src[k] = "given here")
    end
    if !haskey(kw, :Ts) && sample_time(controller) !== nothing
        kw[:Ts] = sample_time(controller); src[:Ts] = "the controller's"
    end
    if app !== nothing
        for (k, v) in ((:T, app.T), (:Ts, app.Ts))
            haskey(kw, k) || (kw[k] = v; src[k] = "the app's")
        end
    end
    haskey(kw, :T) || error("give T (the app did not send its simulation time)")
    haskey(kw, :Ts) || (kw[:Ts] = p.model.timestep; src[:Ts] = "the time step")
    differs = app === nothing ? "" : join(("the app's $k = $v s" for (k, v) in ((:T, app.T), (:Ts, app.Ts))
                                           if !isapprox(Float64(kw[k]), v; rtol = 1e-9)), ", ")
    println(stderr, "animate!: T = $(kw[:T]) s ($(src[:T])), Ts = $(kw[:Ts]) s ($(src[:Ts]))",
            isempty(differs) ? "" : "; not $differs")
    # live plots: up to ~2000 samples per run, sent with every frame
    # inner signals (`probes`): a KinetusLab diagram controller's Scope signals (the app's
    # Scopes follow), or those of a user's controller type
    pnames = copy(probes(controller)[1])
    # the controller's references ride along as extra output rows, plotted dashed beside their output
    ynames = output_labels(p)
    refs = filter(((o, _),) -> 1 <= o <= length(ynames), reference_signals(controller))
    rnames = ["reference r ($(ynames[o]))" for (o, _) in refs]
    yunits = output_units(p)
    yu = vcat(yunits, [yunits[o] for (o, _) in refs])
    live = try
        request(l, "LIVE begin\t$(join(vcat(ynames, rnames), ';'))\t$(join(input_labels(p), ';'))\t$(join(pnames, ';'))" *
                   "\t$(join(yu, ';'))\t$(join(input_units(p), ';'))")
        true
    catch
        false
    end
    rec_dt = Float64(kw[:T]) / 2000
    buf_t, buf_y, buf_u, buf_p = Float64[], Float64[], Float64[], Float64[]
    next_rec = Ref(0.0)
    rec = function (t, y, u)
        if live && t >= next_rec[] - 1e-12
            push!(buf_t, t); append!(buf_y, y)
            for (_, r) in refs
                push!(buf_y, try reference_value(r, t) catch; NaN end)
            end
            append!(buf_u, u)
            if !isempty(pnames)
                pv = probes(controller)[2]
                append!(buf_p, length(pv) == length(pnames) ? pv : fill(NaN, length(pnames)))
            end
            next_rec[] = t + rec_dt
        end
        nothing
    end
    flush_live = function ()
        if live && !isempty(buf_t)
            write(l.sock, "LIVE ", nums(buf_t), '\t', nums(buf_y), '\t', nums(buf_u), '\t', nums(buf_p), '\n')
            empty!(buf_t); empty!(buf_y); empty!(buf_u); empty!(buf_p)
        end
    end
    wall0 = Ref(time())
    start = Ref(time())
    lost = Ref(0.0)
    next = Ref(0.0)
    poll = Ref(0.0)
    stopped = Ref(false)
    poller = Poller(l)
    cb = function (t, d)
        if t >= next[]
            flush_live()
            frame!(l, t, qpos(d))
            next[] = t + speed / fps
            lag = t / speed - (time() - wall0[])
            if lag > 0
                sleep(lag)
            elseif lag < -0.25
                # behind (the first call compiles, or a slow frame): carry on from here at real
                # time instead of racing to catch up, which would also skip the ■ Stop checks;
                # the time lost is reported at the end
                lost[] += -lag
                wall0[] = time() - t / speed
            end
        end
        if time() >= poll[]
            poll[] = time() + 0.25
            if poll!(poller)
                stopped[] = true
                return :stop
            end
        end
        nothing
    end
    r = try
        simulate(p, controller; callback = cb, record = rec, kw...)
    finally
        finish!(poller)
    end
    wall = time() - start[]
    flush_live()
    # the final redraw keeps the references (dashed, and the app's divergence check needs them)
    t1 = time()
    rrows = [n => [try reference_value(rs, t) catch; NaN end for t in r.t] for (n, (_, rs)) in zip(rnames, refs)]
    show!(l, r; play = false, refs = rrows)
    transfer = time() - t1
    stopped[] && println(stderr, "stopped from KinetusLab at t = $(round(r.t[end], digits = 3)) s")
    # honest pacing (F133): the real-time factor of the paced run, without the final transfer
    sim = r.t[end] - r.t[1]
    rtf = sim > 0 && wall > 0 ? sim / (wall * speed) : NaN
    println(stderr, "animate!: $(round(sim, sigdigits = 4)) s simulated in $(round(wall, sigdigits = 3)) s ",
            "(real-time factor $(round(rtf, digits = 2))", speed == 1 ? "" : " of ×$speed",
            lost[] > 0.05 ? "; $(round(lost[], sigdigits = 2)) s lost behind" : "",
            "; final transfer $(round(transfer, sigdigits = 2)) s)")
    if isfinite(rtf) && rtf < 0.95 && sim >= 1
        @warn "animate! ran slower than real time (factor $(round(rtf, digits = 2))): the first call compiles, " *
              "the controller is slow, or fps = $fps is too high for this computer (try fps = 30)."
    end
    r
end
