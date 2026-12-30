# Models saved by the KinetusLab app (diagram models and Model Editor files).

"""
    lab_models_dir() -> String

The folder where the KinetusLab app keeps your models (same rules as the app):
`ENV["MUJOCO_LAB_MODELS"]` if set, else `%APPDATA%\\KinetusLab\\user_models` when it exists,
else the source tree's `user_models` folder next to this package.
"""
function lab_models_dir()
    haskey(ENV, "MUJOCO_LAB_MODELS") && return ENV["MUJOCO_LAB_MODELS"]
    if haskey(ENV, "APPDATA")
        d = joinpath(ENV["APPDATA"], "KinetusLab", "user_models")
        isdir(d) && return d
    end
    normpath(joinpath(@__DIR__, "..", "..", "user_models"))
end

"""
    lab_models() -> Vector{String}

Names of the models saved in the KinetusLab app (KinetusLab diagram → "Add to system list",
Model Editor → "Add"). Load one with [`lab_model`](@ref).
"""
function lab_models()
    d = lab_models_dir()
    isdir(d) || return String[]
    sort([splitext(f)[1] for f in readdir(d) if endswith(f, ".xml")])
end

"""
    lab_model(name) -> Model
    lab_model(name; k = 20, m = 2.0, …) -> Model

Load a model saved in the KinetusLab app by name, e.g. a Furuta pendulum built in
KinetusLab: `p = Plant(lab_model("my_furuta"))`.

With keywords, a KinetusLab diagram model is built again with other values of its **model parameters**
(Model settings in KinetusLab): the app's `kinetuslab.exe --export` evaluates them as the
app does (derived parameters and every field expression follow, e.g. a Gain of `1/k`), with no
window. The changes go into `m.changes` in the app's words ("k 8 → 20"), so a run's `info` and
CSV header list them. [`lab_controller`](@ref) gives the matching controller, [`lab_design`](@ref)
both from one export:

```julia
for k in (8, 20, 40)
    m, make = lab_design("msd_params"; k)
    p = Plant(m)
    ctrl, q0, v0 = make(p, m.timestep)
    r = simulate(p, ctrl; T = 10, Ts = m.timestep, qpos = q0, qvel = v0)
end
```
"""
function lab_model(name::AbstractString; params...)
    isempty(params) || return lab_design(name; params...).model
    path = joinpath(lab_models_dir(), name * ".xml")
    isfile(path) || error("no KinetusLab model named '$name' in $(lab_models_dir()); available: $(join(lab_models(), ", "))")
    load_model(path)
end

"""
    lab_exe() -> String or nothing

The KinetusLab program that `lab_model(name; params…)` runs: `ENV["MUJOCO_LAB_EXE"]` (Julia Editor sets
it), else the newest build in the source tree next to this package, else the installed one
(`Program Files/KinetusLab`, or `Programs/KinetusLab` in the user's `%LOCALAPPDATA%`).
"""
function lab_exe()
    e = get(ENV, "MUJOCO_LAB_EXE", "")
    !isempty(e) && isfile(e) && return e
    src = normpath(joinpath(@__DIR__, "..", "..", "mujoco_lab_rs"))
    builds = filter(isfile, [joinpath(src, t, "release", "kinetuslab.exe") for t in ("target", "target_dev")])
    isempty(builds) || return builds[argmax(mtime.(builds))]
    # installed for all users, or for this user only (the installer's default)
    ps = [joinpath(get(ENV, "ProgramFiles", "C:\\Program Files"), "KinetusLab", "kinetuslab.exe"),
          joinpath(get(ENV, "LOCALAPPDATA", ""), "Programs", "KinetusLab", "kinetuslab.exe")]
    i = findfirst(isfile, ps)
    i === nothing ? nothing : ps[i]
end

# a saved diagram: a file path as it is (Simscape review L2), else name.kinetus in the models folder, or
# name.scape.json from KinetusLab 0.10.20 and earlier
function design_file(name)
    (isfile(name) || endswith(name, ".kinetus") || endswith(name, ".scape.json")) && return abspath(name)
    new, old = joinpath.(lab_models_dir(), name .* (".kinetus", ".scape.json"))
    !isfile(new) && isfile(old) ? old : new
end

# the model's name from a name or a file path: "motor" for "C:/models/motor.kinetus"
design_name(name) = replace(basename(name), r"\.(kinetus|scape\.json)$" => "")

"""
    lab_design(name; params...) -> (model = Model, make = Function, changes = Vector{String})

A KinetusLab diagram model with other values of its model parameters, and its controller (the diagram's
signal blocks, as KinetusLab writes them to `<name>_controller.jl`): `make(p, Ts)` returns
`(controller, qpos0, qvel0)`. One call of `kinetuslab.exe --export`; see [`lab_model`](@ref).
"""
function lab_design(name::AbstractString; params...)
    design = design_file(name)
    isfile(design) || error("lab_design: '$name' is not a KinetusLab diagram model (no $design): " *
                            "only a diagram model has model parameters")
    name = design_name(name)
    exe = lab_exe()
    exe === nothing && error("lab_design: KinetusLab (kinetuslab.exe) was not found: set ENV[\"MUJOCO_LAB_EXE\"] to its path")
    out = mktempdir()
    args = String["--export", design, "--out", out]
    for (k, v) in params
        v isa Real || error("lab_design: model parameter $k must be a number (got $(repr(v)))")
        push!(args, "--param", "$k=$(repr(Float64(v)))")
    end
    proc = run_lab_exe(exe, args, "lab_design", "export '$name'", "--export")
    errf = joinpath(out, "$name.error.txt")
    if proc.exitcode != 0 || isfile(errf)
        error("lab_design: KinetusLab could not build '$name': " * (isfile(errf) ? read(errf, String) : "exit code $(proc.exitcode)"))
    end
    m = load_model(joinpath(out, "$name.xml"))
    changes = filter(!isempty, readlines(joinpath(out, "$name.changes.txt")))
    # what KinetusLab noted while reading the file (unknown fields, a dropped wire): said, not hidden
    notes_file = joinpath(out, "$name.notes.txt")
    for n in (isfile(notes_file) ? filter(!isempty, readlines(notes_file)) : String[])
        @warn "lab_design: $name: $n"
    end
    append!(m.changes, changes)
    (model = m, make = load_controller(joinpath(out, "$name" * "_controller.jl")), changes = changes)
end

# Run kinetuslab.exe with no window. An older KinetusLab without the mode would open its window: give up
# after 60 s.
function run_lab_exe(exe, args, fn, what, mode)
    proc = run(ignorestatus(Cmd([exe; args])); wait = false)
    t0 = time()
    while process_running(proc) && time() - t0 < 60
        sleep(0.05)
    end
    if process_running(proc)
        kill(proc)
        error("$fn: $exe did not $what within 60 s: it is probably older than $mode; set " *
              "ENV[\"MUJOCO_LAB_EXE\"] to a newer kinetuslab.exe")
    end
    proc
end

"""
    lab_linearize(name; inputs = nothing, outputs = nothing, params...) -> LinearModel

The **whole** KinetusLab diagram `name` (its mechanism and its signal blocks, every loop closed as
drawn) linearised about its operating point, as KinetusLab's Linearisation page does it, so the
numbers are the same. Compare [`linearize`](@ref), which takes a [`Plant`](@ref) alone.

* `name` is a model in KinetusLab's models folder, or a `.kinetus` file's path.
* The **inputs** are the diagram's source blocks (Constant, Step, Sine Wave, Ramp, Signal Generator, and a
  constant Voltage or Current Source: `inputs = ["V"]` gives the circuit's transfer function from its supply), by block name;
  the **outputs** are its Scope signals (references left out). Default: all of each. A diagram with
  no source block gives a model with no inputs (`B` and `D` with zero columns), about the joints'
  initial positions and speeds, with a warning that says so.
* The **operating point** is where the diagram settles with every source held at its value at
  t = 0 (`lin.info["operating_point"]`, `lin.u_op`, `lin.y_op`). When it is not an equilibrium (a joint
  accelerates, a capacitor still charges) `lin.info["operating_point"]` is `"not_equilibrium"`, with a warning. A Saturation or PID limit that
  the operating point sits on is named in `lin.info["active_limits"]` (with a warning): the loop is
  open there in the linear model. What the linear model leaves out (Coulomb friction, end stops) is in
  `lin.info["left_out"]`. A diagram that does not settle is linearised with every joint position and speed 0.
* The states are named ([`state_labels`](@ref)`(lin)`): the mechanism's, as `state_labels(m)` names them
  (`Hinge`, then `Hinge_dot`, `Motor_act`), then each signal block's (`PID[1]` …), then
  the circuit's (`C1.v`, `La.i`). Capacitors in parallel and inductors in series share one state:
  `lin.info["merged"]` lists the others (`"C2.v = C1.v   (merged: in parallel)"`). `lin.x_op` is the
  state at the operating point.
* Keywords other than `inputs`/`outputs` set model parameters, as in [`lab_design`](@ref):
  `lab_linearize("cruise"; Kp = 1000)`.

```julia
using KinetusLab, ControlSystemsBase
lin = lab_linearize("cruise_control_p"; inputs = ["SetSpeed_mph"])
G = ss(lin)            # SetSpeed_mph → Speed_mph, the closed loop
poles(G), dcgain(G)
```

One call of `kinetuslab.exe --linearize` (no window).
"""
function lab_linearize(name::AbstractString; inputs = nothing, outputs = nothing, params...)
    design = design_file(name)
    isfile(design) || error("lab_linearize: '$name' is not a KinetusLab diagram model (no $design); " *
                            "for a plant alone use linearize(Plant(m))")
    name = design_name(name)
    exe = lab_exe()
    exe === nothing && error("lab_linearize: KinetusLab (kinetuslab.exe) was not found: set ENV[\"MUJOCO_LAB_EXE\"] to its path")
    out = joinpath(mktempdir(), "$name.linear.jl")
    args = String["--linearize", design, "--out", out]
    names(x) = x === nothing ? String[] : x isa AbstractString ? [String(x)] : String.(collect(x))
    for i in names(inputs); push!(args, "--input", i); end
    for o in names(outputs); push!(args, "--output", o); end
    for (k, v) in params
        v isa Real || error("lab_linearize: model parameter $k must be a number (got $(repr(v)))")
        push!(args, "--param", "$k=$(repr(Float64(v)))")
    end
    proc = run_lab_exe(exe, args, "lab_linearize", "linearise '$name'", "--linearize")
    errf = out * ".error.txt"
    if proc.exitcode != 0 || isfile(errf) || !isfile(out)
        error("lab_linearize: " * (isfile(errf) ? read(errf, String) : "KinetusLab could not linearise '$name' (exit code $(proc.exitcode))"))
    end
    r = Base.include_string(Module(:LabLinear), read(out, String), out)
    mat(rows, nc) = isempty(rows) ? zeros(0, nc) : Float64[rows[i][j] for i in eachindex(rows), j in 1:nc]
    nx, nu, ny = length(r.states), length(r.inputs), length(r.outputs)
    A = mat(r.a, nx); B = mat(r.b, nu); C = mat(r.c, nx); D = mat(r.d, nu)
    Ad, Bd = zoh(A, B, r.timestep)
    y_op = Float64[y === nothing ? NaN : y for y in r.y_op]
    info = Dict{String, Any}("operating_point" => r.operating_point,
                             "settle_time" => r.settle_time === nothing ? NaN : Float64(r.settle_time),
                             "text" => r.operating_point_text, "active_limits" => String.(r.active_limits),
                             "saturations" => String.(r.saturations), "output_units" => String.(r.output_units),
                             "changes" => String.(r.changes), "n_mech" => r.n_mech, "model" => name,
                             "left_out" => hasproperty(r, :left_out) ? String.(r.left_out) : String[],
                             "merged" => hasproperty(r, :merged) ? String.(r.merged) : String[])
    for n in r.notes
        @warn "lab_linearize: $name: $n"
    end
    r.operating_point == "moving" && @warn "lab_linearize: $name does not settle with its sources held: the linear model is " *
                                            "taken with every joint position and speed 0"
    for s in info["left_out"]
        @warn "lab_linearize: $name: $s"
    end
    for a in r.active_limits
        @warn "lab_linearize: $a is at its limit at the operating point: the loop is open there in the linear model"
    end
    x_op = hasproperty(r, :x_op) ? Float64.(r.x_op) : Float64[]
    LinearModel(A, B, C, D, Ad, Bd, Float64(r.timestep), x_op, Float64.(r.u_op), y_op, Float64(r.qacc_norm),
                String.(r.states), String.(r.inputs), String.(r.outputs), info)
end

"""
    lab_controller(name; params...) -> make

The controller of a KinetusLab diagram model for these model parameters (the file's values without
keywords): `ctrl, qpos0, qvel0 = make(p, Ts)`. See [`lab_design`](@ref).
"""
function lab_controller(name::AbstractString; params...)
    if isempty(params)
        f = joinpath(lab_models_dir(), name * "_controller.jl")
        isfile(f) && return load_controller(f)
    end
    lab_design(name; params...).make
end

"""
    load_controller(path) -> make

Load a controller file written by KinetusLab (`<model>_controller.jl`, e.g. from *File ▸ Export as
Julia code* or an older export) in a module of its own and return its `make` function:
`ctrl, qpos0, qvel0 = make(p, Ts)`. Unlike `include(path)`, the result can be called at once, also
inside a function (no world-age error). [`lab_controller`](@ref) finds the file of a saved model by name.
"""
function load_controller(path::AbstractString)
    mod = Module(:LabController)
    # files written before 1.0 call Data(m) etc. unqualified: those names are no longer exported
    Core.eval(mod, :(using KinetusLab; using KinetusLab: Model, Data, step!, reset!, field, sensor))
    f = Base.include(mod, path)
    # keywords: the model parameters of a file that takes them (make(p, Ts; k = 20))
    (p, Ts; params...) -> Base.invokelatest(f, p, Ts; params...)
end
