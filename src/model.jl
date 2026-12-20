# Model (compiled MJCF) and Data (simulation state), with typed access to their fields.

"""
    KinetusLab.Model

A compiled MuJoCo model (`mjModel`). Not exported (the name clashes with other packages): write `KinetusLab.Model` (or `KL.Model` after `import KinetusLab as KL`). Usually you never name the type: a model
comes from [`load_model`](@ref). Create one with [`load_model`](@ref) or
[`load_model_string`](@ref). Read any `mjModel` field with `getfield`-style access through
[`KinetusLab.field`](@ref), or the common sizes as properties: `m.nq`, `m.nv`, `m.nu`, `m.na`, `m.timestep`.

`m.sha1` is the SHA-1 of the MJCF text that was compiled (read when it was loaded: editing the
file afterwards does not change it), `m.xml` that text, and `m.changes` the log of
[`set_param!`](@ref) / [`with_params`](@ref) / [`set_option!`](@ref) changes since
(`"body_mass Payload 0.3 → 1.2"`); both go into a run's `info` and the CSV header. `m.origin` says
where a file written by [`save_model`](@ref) came from ("arm.xml (sha1 …); changed: …"), read back
from the comment `save_model` puts at its top; empty for other files.
"""
mutable struct Model
    ptr::Ptr{Cvoid}
    path::String
    sha1::String
    xml::String
    changes::Vector{String}
    origin::String
    function Model(ptr::Ptr{Cvoid}, path::String, sha1::String = "", xml::String = "", changes::Vector{String} = String[],
                   origin::String = "")
        m = new(ptr, path, sha1, xml, changes, origin)
        finalizer(m) do x
            x.ptr != C_NULL && c_delete_model(x.ptr)
            x.ptr = C_NULL
        end
    end
end

"""
    KinetusLab.Data(m)

Simulation state (`mjData`) for model `m`: time, positions, velocities, controls, sensors.
Not exported (the name clashes with other packages): write `KinetusLab.Data` (or `KL.Data` after `import KinetusLab as KL`).
"""
mutable struct Data
    ptr::Ptr{Cvoid}
    model::Model
    function Data(m::Model)
        p = c_make_data(m.ptr)
        p == C_NULL && error("mj_makeData failed")
        d = new(p, m)
        finalizer(d) do x
            x.ptr != C_NULL && c_delete_data(x.ptr)
            x.ptr = C_NULL
        end
    end
end

"""
    load_model(path) -> Model

Compile an MJCF (MuJoCo XML) file. Meshes and textures are found relative to the file,
so downloaded robots (for example from MuJoCo Menagerie) load as they are.
"""
function load_model(path::AbstractString)
    isfile(path) || error("no such file: $path")
    # the text compiled now (F193: the hash names this model, not whatever the file holds later)
    xml = read(path, String)
    p, msg = c_loadxml(abspath(path))
    p == C_NULL && error("MuJoCo could not load $path:\n$msg")
    Model(p, abspath(path), bytes2hex(SHA.sha1(xml)), xml, String[], model_origin(xml))
end

# F278: the provenance comment save_model writes, read back
const ORIGIN_RX = r"<!-- saved by KinetusLab\.jl from (.*?) -->"s
model_origin(xml::AbstractString) = (c = match(ORIGIN_RX, xml)) === nothing ? "" : String(strip(c[1]))

"""
    net_change(changes) -> String

What a list of changes ("body_mass pole 0.1 → 0.2", …) amounts to: each parameter's first old
value against its last new one, "none" when all came back ("k 40 → 80" then "k 80 → 40").
"""
function net_change(changes::AbstractVector{<:AbstractString})
    first_old = Dict{String, String}()
    last_new = Dict{String, String}()
    order = String[]
    for c in changes
        m = match(r"^(.*) ((?:\[[^\]]*\])|\S+) → (.*)$", c)
        m === nothing && continue
        k = String(m[1])
        haskey(first_old, k) || (first_old[k] = String(m[2]); push!(order, k))
        last_new[k] = String(m[3])
    end
    net = ["$k $(first_old[k]) → $(last_new[k])" for k in order if first_old[k] != last_new[k]]
    isempty(net) ? "none" : join(net, "; ")
end

"""
    load_model_string(xml) -> Model

Compile MJCF given as a string (assets are looked up in the current directory).
"""
function load_model_string(xml::AbstractString)
    path, io = mktemp(; cleanup = false)
    write(io, xml)
    close(io)
    try
        p, msg = c_loadxml(path)
        p == C_NULL && error("MuJoCo could not compile the model:\n$msg")
        Model(p, "", bytes2hex(SHA.sha1(String(xml))), String(xml))
    finally
        rm(path; force = true)
    end
end

"""
    save_model(m::Model, path) -> path

Write the model as MJCF, with its current parameter values (those changed with
[`set_param!`](@ref) / [`with_params`](@ref) included): MuJoCo's `mj_saveLastXML`. Load it again
with [`load_model`](@ref), archive it with a run, or show it in the app ([`show_model!`](@ref)
does this for a changed model). Mesh and texture files are referred to as in the original, so
save next to it when the model uses them. The file starts with a comment saying where it came
from, `<!-- saved by KinetusLab.jl from arm.xml (sha1 …); changed: …; net change: … -->`, which
`load_model` reads back into `m.origin` (F278).
"""
function save_model(m::Model, path::AbstractString)
    isempty(m.xml) && error("save_model: this model has no MJCF text (it was not loaded with load_model)")
    # mj_saveLastXML writes the last MJCF that mj_loadXML parsed, with m's values copied into it:
    # parse this model's own text again first (the file may have changed since it was loaded)
    src = m.path
    tmp = ""
    if isempty(src) || !isfile(src) || bytes2hex(SHA.sha1(read(src))) != m.sha1
        dir = !isempty(src) && isdir(dirname(src)) ? dirname(src) : tempdir()
        tmp = joinpath(dir, ".mujocolab_" * string(rand(UInt32); base = 16) * ".xml")
        try
            write(tmp, m.xml)
        catch
            tmp = tempname() * ".xml"
            write(tmp, m.xml)
        end
        src = tmp
    end
    try
        p, msg = c_loadxml(src)
        p == C_NULL && error("save_model: MuJoCo could not parse the model's MJCF again:\n$msg")
        c_delete_model(p)
        ok, err = c_save_last_xml(abspath(path), m.ptr)
        ok == 1 || error("save_model: MuJoCo could not write $path: $err")
    finally
        isempty(tmp) || rm(tmp; force = true)
    end
    # F278: provenance, as a comment at the top (after an <?xml …?> line, if any)
    txt = read(path, String)
    c = "<!-- saved by KinetusLab.jl from " * replace(origin_text(m), "--" => "- -") * " -->\n"
    i = startswith(txt, "<?xml") ? something(findfirst('\n', txt), 0) : 0
    write(path, txt[1:i] * c * txt[i+1:end])
    String(path)
end

# "arm.xml (sha1 …); changed: a; b; net change: …" (and what the source itself came from)
function origin_text(m::Model)
    s = (isempty(m.path) ? "a string" : basename(m.path)) * (isempty(m.sha1) ? "" : " (sha1 $(m.sha1))")
    isempty(m.changes) || (s *= "; changed: " * join(m.changes, "; "))
    length(m.changes) > 1 && (s *= "; net change: " * net_change(m.changes))
    isempty(m.origin) || (s *= "; that file from " * m.origin)
    s
end

# ---- raw field access ------------------------------------------------------------------

@inline function rawfield(ptr::Ptr{Cvoid}, table, name::Symbol)
    off, T, _ = table[name]
    unsafe_load(Ptr{T}(ptr + off))
end

"""
    KinetusLab.field(m, name::Symbol)
    KinetusLab.field(d, name::Symbol)

Not exported (the name clashes with other packages): write `KinetusLab.field` (or `KL.field` after `import KinetusLab as KL`).

Read a field of `mjModel` / `mjData` by its C name (e.g. `:nbody`, `:body_mass`, `:time`).
Array fields of the model come back as a copy: a `Vector` for one column (`KinetusLab.field(m, :body_mass)`,
one value per body), else a `Matrix` with one row per element (`KinetusLab.field(m, :actuator_gear)` is
`nu × 6`). Changing the copy does not change the model: use [`set_param!`](@ref) for that.
Options (`mjOption`) are read with `KinetusLab.field(m, :opt_timestep)` etc. [`field_ptr`](@ref) gives the raw
pointer; see [`fieldnames_mj`](@ref) for the list with descriptions.
"""
function field(m::Model, name::Symbol)
    s = String(name)
    if startswith(s, "opt_")
        off0 = MODEL_FIELDS[:opt][1]
        off, T, _ = OPTION_FIELDS[Symbol(s[5:end])]
        v = unsafe_load(Ptr{T}(m.ptr + off0 + off))
        return T <: NTuple ? collect(v) : v
    end
    haskey(MODEL_FIELDS, name) || error("mjModel has no field '$name' (see fieldnames_mj(:model))")
    v = rawfield(m.ptr, MODEL_FIELDS, name)
    v isa Ptr || return v
    haskey(MODEL_SHAPES, name) || return v   # shape not known: the raw pointer
    r, c = model_shape(m, name)
    a = r * c == 0 ? eltype(v)[] : copy(unsafe_wrap(Array, v, r * c))
    c == 1 ? a : permutedims(reshape(a, c, r))
end
field(d::Data, name::Symbol) = rawfield(d.ptr, DATA_FIELDS, name)

"""
    field_ptr(m::Model, name::Symbol) -> Ptr

The raw pointer of an `mjModel` array field (row-major C data), for code that writes into the
model directly. Most code wants [`KinetusLab.field`](@ref) (a copy) or [`set_param!`](@ref).
"""
function field_ptr(m::Model, name::Symbol)
    v = rawfield(m.ptr, MODEL_FIELDS, name)
    v isa Ptr || error("'$name' is not an array field of mjModel")
    v
end

shape_term(m::Model, t::Integer) = Int(t)
shape_term(m::Model, t::Symbol) = Int(rawfield(m.ptr, MODEL_FIELDS, t))
shape_term(m::Model, t::Tuple) = prod(shape_term(m, x) for x in t)
"(rows, cols) of a model array field, from its MuJoCo 4.1 shape (src/shapes.jl)."
model_shape(m::Model, name::Symbol) = map(x -> shape_term(m, x), MODEL_SHAPES[name])

"""
    fieldnames_mj(:model | :data | :option) -> Vector{Pair{Symbol,String}}

The C fields KinetusLab can read, with MuJoCo's own one-line descriptions.
"""
function fieldnames_mj(which::Symbol = :model)
    t = which === :model ? MODEL_FIELDS : which === :data ? DATA_FIELDS : OPTION_FIELDS
    sort([k => v[3] for (k, v) in t]; by = x -> t[x.first][1])
end

function setraw!(ptr::Ptr{Cvoid}, table, name::Symbol, v)
    off, T, _ = table[name]
    unsafe_store!(Ptr{T}(ptr + off), convert(T, v))
end

# ---- sizes and names -------------------------------------------------------------------

function Base.getproperty(m::Model, s::Symbol)
    s in (:ptr, :path) && return getfield(m, s)
    s === :timestep && return field(m, :opt_timestep)
    haskey(MODEL_FIELDS, s) && MODEL_FIELDS[s][2] <: Integer && return Int(rawfield(getfield(m, :ptr), MODEL_FIELDS, s))
    getfield(m, s)
end
Base.propertynames(::Model) = (:path, :nq, :nv, :nu, :na, :nbody, :njnt, :nsensor, :nsensordata, :nkey, :timestep)

"""
    set_option!(m, name, value)

Change a scalar physics option (`mjOption`) of a loaded model, e.g.
`set_option!(m, :timestep, 0.001)` or `set_option!(m, :integrator, :implicitfast)`.
"""
function set_option!(m::Model, name::Symbol, v)
    if name === :integrator && v isa Symbol
        # the app writes RK4, Euler, Implicit…: accept any case (Dyad review L4: :RK4 was a raw KeyError)
        key = Symbol(lowercase(String(v)))
        haskey(INTEGRATORS, key) || error("set_option!: integrator $(repr(v)) is not known; use one of " *
                                          join(repr.(sort(collect(keys(INTEGRATORS)))), ", "))
        v = INTEGRATORS[key]
    end
    off0 = MODEL_FIELDS[:opt][1]
    haskey(OPTION_FIELDS, name) || error("set_option!: there is no option $(repr(name)); the options are " *
                                         join(repr.(sort(collect(keys(OPTION_FIELDS)))), ", "))
    off, T, _ = OPTION_FIELDS[name]
    T <: Number || error("option '$name' is not a scalar")
    old = unsafe_load(Ptr{T}(m.ptr + off0 + off))
    unsafe_store!(Ptr{T}(m.ptr + off0 + off), convert(T, v))
    if name === :integrator
        log_change!(m, "opt integrator $(integrator_text(old)) → $(integrator_text(v))")
    else
        log_change!(m, "opt $name $(fmt_value(old)) → $(fmt_value(v))")
    end
    m
end

# the change log of a model (F193), and how its values are written: shortest round-trip digits
log_change!(m::Model, s::AbstractString) = (push!(m.changes, String(s)); m)
fmt_value(x::Real) = isfinite(x) ? repr(Float64(x)) : (x > 0 ? "Inf" : x < 0 ? "-Inf" : "NaN")
fmt_value(v::AbstractVector) = "[" * join(fmt_value.(v), ", ") * "]"
# the integrator as the app spells it (one header format on both sides)
function integrator_text(v)
    s = v isa Symbol ? v : findfirst(==(Int(v)), INTEGRATORS)
    s === :rk4 ? "RK4" : s === :euler ? "Euler" : s === nothing ? "?" : string(s)
end

"Set the integration time step (s)."
set_timestep!(m::Model, dt::Real) = set_option!(m, :timestep, Float64(dt))

const INTEGRATORS = Dict(:euler => 0, :rk4 => 1, :implicit => 2, :implicitfast => 3)

"The model's integrator as a symbol (`:euler`, `:rk4`, `:implicit`, `:implicitfast`)."
integrator(m::Model) = (v = Int(field(m, :opt_integrator)); findfirst(==(v), INTEGRATORS))

# read n elements of a model array (copy)
function model_array(m::Model, name::Symbol, n::Integer)
    p = field_ptr(m, name)
    n == 0 ? eltype(p)[] : copy(unsafe_wrap(Array, p, n))
end

names_of(m::Model, objtype, n) = [c_id2name(m.ptr, objtype, i - 1) for i in 1:n]

"Joint names in model order."
joint_names(m::Model) = names_of(m, mjOBJ_JOINT, m.njnt)
"Actuator names (the order of `ctrl`)."
actuator_names(m::Model) = names_of(m, mjOBJ_ACTUATOR, m.nu)
"Sensor names (in `sensordata` order)."
sensor_names(m::Model) = names_of(m, mjOBJ_SENSOR, m.nsensor)
"Body names."
body_names(m::Model) = names_of(m, mjOBJ_BODY, m.nbody)

"Joint types as symbols: `:free`, `:ball`, `:slide`, `:hinge`."
function joint_types(m::Model)
    map(model_array(m, :jnt_type, m.njnt)) do t
        t == mjJNT_FREE ? :free : t == mjJNT_BALL ? :ball : t == mjJNT_SLIDE ? :slide : :hinge
    end
end

"`(name, adr, dim)` of every sensor: its slice of `sensordata` is `adr+1 : adr+dim`."
function sensor_layout(m::Model)
    adr = model_array(m, :sensor_adr, m.nsensor)
    dim = model_array(m, :sensor_dim, m.nsensor)
    [(n, Int(a), Int(k)) for (n, a, k) in zip(sensor_names(m), adr, dim)]
end

"""
    ctrl_range(m; forcerange = true) -> nu × 2 matrix

Control limits (rows without limits are `[-Inf Inf]`). An actuator without a control range but
with a force range (KinetusLab's "Torque limit") gets its force range ÷ its gain instead,
with a note saying so (F195): MuJoCo clamps that actuator's force, not its control, so a larger
command is accepted but not applied (see `res.ua` of [`simulate`](@ref)). `forcerange = false`
gives the control ranges only.
"""
function ctrl_range(m::Model; forcerange::Bool = true)
    nu = m.nu
    lim = model_array(m, :actuator_ctrllimited, nu)
    r = reshape(model_array(m, :actuator_ctrlrange, 2nu), 2, nu)'
    out = fill(Inf, nu, 2)
    out[:, 1] .= -Inf
    flim = model_array(m, :actuator_forcelimited, nu)
    fr = reshape(model_array(m, :actuator_forcerange, 2nu), 2, nu)'
    gain = reshape(model_array(m, :actuator_gainprm, 10nu), 10, nu)'
    bias = reshape(model_array(m, :actuator_biasprm, 10nu), 10, nu)'
    names = actuator_names(m)
    for i in 1:nu
        if lim[i] != 0
            out[i, :] = r[i, :]
        elseif forcerange && flim[i] != 0 && gain[i, 1] != 0 && all(iszero, bias[i, :])
            out[i, :] = sort(fr[i, :] ./ gain[i, 1])
            @info "ctrl_range: actuator '$(names[i])' has no control range; its force range $(fmt_value(fr[i, :])) ÷ gain " *
                  "$(fmt_value(gain[i, 1])) is shown (MuJoCo clamps its force: a larger command is not applied)"
        end
    end
    out
end

"""
    state_labels(m) -> Vector{String}

Names of the state variables `[q (per DoF); q̇; actuator activations]`, the order used by
[`linearize`](@ref). One rule, the same as the app's (F212): a hinge or slide is its joint's name
(`"Shoulder"`), a ball joint `name_rx/_ry/_rz`, a free joint `name_x … _rz`; a speed is the
position's name with `"_dot"` (`"Shoulder_dot"`); an actuator's activation is `"<joint>_act"` for
an actuator on a joint, else `"<actuator>_act"` (`"Motor_act"`; a second activation of the same
actuator `_act2`).
"""
function state_labels(m::Model)
    jn, jt = joint_names(m), joint_types(m)
    q = String[]
    for (n, t) in zip(jn, jt)
        n = isempty(n) ? "joint$(length(q)+1)" : n
        t === :free ? append!(q, n .* ["_x", "_y", "_z", "_rx", "_ry", "_rz"]) :
        t === :ball ? append!(q, n .* ["_rx", "_ry", "_rz"]) : push!(q, n)
    end
    a = fill("", m.na)
    nu = m.nu
    adr = model_array(m, :actuator_actadr, nu)
    num = model_array(m, :actuator_actnum, nu)
    trn = model_array(m, :actuator_trntype, nu)
    tid = model_array(m, :actuator_trnid, 2nu)
    an = actuator_names(m)
    owner = zeros(Int, m.na)
    for i in 1:nu
        adr[i] < 0 && continue
        # mjTRN_JOINT = 0, mjTRN_JOINTINPARENT = 1
        target = trn[i] in (0, 1) ? jn[tid[2i-1]+1] : ""
        base = !isempty(target) ? target : !isempty(an[i]) ? an[i] : "actuator$i"
        for k in 1:max(num[i], 0)
            j = adr[i] + k
            j <= m.na || continue
            a[j] = k == 1 ? "$(base)_act" : "$(base)_act$k"
            owner[j] = i
        end
    end
    # two actuators on one joint: their actuator names instead
    for j in eachindex(a)
        isempty(a[j]) && continue
        if count(==(a[j]), a) > 1
            dup = a[j]
            for k in eachindex(a)
                a[k] == dup && (a[k] = (isempty(an[owner[k]]) ? "actuator$(owner[k])" : an[owner[k]]) * "_act")
            end
        end
    end
    for j in eachindex(a)
        isempty(a[j]) && (a[j] = "act$j")
    end
    vcat(q, q .* "_dot", a)
end

function Base.show(io::IO, m::Model)
    print(io, "MuJoCo Model(")
    isempty(m.path) || print(io, basename(m.path), ": ")
    print(io, "nq=$(m.nq), nv=$(m.nv), nu=$(m.nu), na=$(m.na), sensors=$(m.nsensor), dt=$(m.timestep))")
end

# ---- Data ------------------------------------------------------------------------------

function data_array(d::Data, name::Symbol, n::Integer)
    p = rawfield(d.ptr, DATA_FIELDS, name)
    n == 0 ? Float64[] : copy(unsafe_wrap(Array, p, n))
end
function data_array!(d::Data, name::Symbol, v::AbstractVector)
    p = rawfield(d.ptr, DATA_FIELDS, name)
    for i in eachindex(v)
        unsafe_store!(p, Float64(v[i]), i)
    end
    v
end

"Simulation time (s)."
sim_time(d::Data) = rawfield(d.ptr, DATA_FIELDS, :time)
"Joint positions `qpos` (a copy)."
qpos(d::Data) = data_array(d, :qpos, d.model.nq)
"Joint velocities `qvel` (a copy)."
qvel(d::Data) = data_array(d, :qvel, d.model.nv)
"Actuator activations `act` (a copy)."
act(d::Data) = data_array(d, :act, d.model.na)
"Controls `ctrl` (a copy)."
ctrl(d::Data) = data_array(d, :ctrl, d.model.nu)
"Accelerations `qacc` (a copy; valid after `KinetusLab.step!` or `forward!`)."
qacc(d::Data) = data_array(d, :qacc, d.model.nv)
"All sensor values `sensordata` (a copy; valid after `KinetusLab.step!` or `forward!`)."
sensordata(d::Data) = data_array(d, :sensordata, d.model.nsensordata)

"""
    set_qpos!(d, v); set_qvel!(d, v); set_act!(d, v); set_ctrl!(d, u)

Overwrite the joint positions (`nq` values), velocities (`nv`), actuator activations (`na`) or
controls (`nu`) of `d`. A wrong length is a `DimensionMismatch`. Call [`forward!`](@ref) afterwards
to update the sensors and positions without advancing time; [`set_state!`](@ref) sets several at once.
"""
set_qpos!(d::Data, v) = (length(v) == d.model.nq || throw(DimensionMismatch("qpos needs $(d.model.nq) values")); data_array!(d, :qpos, v); d)
@doc (@doc set_qpos!) set_qvel!(d::Data, v) = (length(v) == d.model.nv || throw(DimensionMismatch("qvel needs $(d.model.nv) values")); data_array!(d, :qvel, v); d)
@doc (@doc set_qpos!) set_act!(d::Data, v) = (length(v) == d.model.na || throw(DimensionMismatch("act needs $(d.model.na) values")); data_array!(d, :act, v); d)
@doc (@doc set_qpos!) set_ctrl!(d::Data, v) = (length(v) == d.model.nu || throw(DimensionMismatch("ctrl needs $(d.model.nu) values")); data_array!(d, :ctrl, v); d)
set_time!(d::Data, t) = (setraw!(d.ptr, DATA_FIELDS, :time, t); d)

"""
    KinetusLab.sensor(d, name) -> Float64 or Vector{Float64}

Value of one sensor (a number for 1-D sensors such as `jointpos`). Not exported (the name clashes with other packages): write `KinetusLab.sensor` (or `KL.sensor` after `import KinetusLab as KL`).
"""
function sensor(d::Data, name::AbstractString)
    for (n, a, k) in sensor_layout(d.model)
        if n == name
            v = sensordata(d)[a+1:a+k]
            return k == 1 ? v[1] : v
        end
    end
    error("no sensor named '$name'; sensors: $(join(sensor_names(d.model), ", "))")
end

"""
    KinetusLab.reset!(d; keyframe = nothing)

Reset to the model's initial state (`qpos0`, zero velocity), or to keyframe number
`keyframe` (1-based) or keyframe name. Not exported (the name clashes with other packages): write `KinetusLab.reset!` (or `KL.reset!` after `import KinetusLab as KL`).
"""
function reset!(d::Data; keyframe = nothing)
    m = d.model
    if keyframe === nothing
        c_reset(m.ptr, d.ptr)
    else
        k = keyframe isa Integer ? keyframe - 1 : c_name2id(m.ptr, 24, String(keyframe))  # 24 = mjOBJ_KEY
        (0 <= k < m.nkey) || error("no keyframe $keyframe (the model has $(m.nkey))")
        c_reset_key(m.ptr, d.ptr, k)
    end
    d
end

"""
    set_state!(d; qpos, qvel, act, time)

Set any part of the state; the rest is left as it is. Call [`forward!`](@ref) afterwards if
you need sensors or accelerations for the new state.
"""
function set_state!(d::Data; qpos = nothing, qvel = nothing, act = nothing, time = nothing)
    qpos === nothing || set_qpos!(d, qpos)
    qvel === nothing || set_qvel!(d, qvel)
    act === nothing || set_act!(d, act)
    time === nothing || set_time!(d, time)
    d
end

"Compute everything for the current state without advancing time (`mj_forward`)."
forward!(d::Data) = (c_forward(d.model.ptr, d.ptr); d)

"""
    KinetusLab.step!(d, u = nothing) -> d

Advance one time step (`mj_step`), with controls `u` (length `nu`) if given.
Not exported (the name clashes with other packages): write `KinetusLab.step!` (or `KL.step!` after `import KinetusLab as KL`).
"""
function step!(d::Data, u = nothing)
    u === nothing || set_ctrl!(d, u)
    c_step(d.model.ptr, d.ptr)
    d
end

Base.show(io::IO, d::Data) = print(io, "MuJoCo Data(t=$(round(sim_time(d), sigdigits=6)), ", d.model, ")")
