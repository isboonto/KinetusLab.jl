# Plant: a MuJoCo model seen as a block with named inputs (actuators) and outputs (sensors,
# joint positions/velocities), the way a controller sees it.

"One scalar output: where to read it."
struct OutSignal
    name::String
    kind::Symbol      # :sensor (index into sensordata), :qpos, :qvel (index into qpos/qvel), :act
    index::Int        # 1-based
    dof::Int          # tangent-space index for :qpos (1-based), used by linearize
end

"""
    Plant(m::Model; inputs = actuator_names(m), outputs = sensor_names(m))
    Plant(path; kw...)

A MuJoCo model as a control block. `inputs` picks actuators (names or 1-based indices);
`outputs` picks what the controller measures:

* sensor names (multi-dimensional sensors give `name[1]`, `name[2]`, …),
* `"qpos:<joint>"` / `"qvel:<joint>"` for a joint's position or velocity,
* `:state` for the whole state `[qpos; qvel; act]` (for state feedback; needs `nq == nv`).

If the model has no sensors, the default outputs are the joint positions. Actuator-force
sensors (`actuatorfrc`, e.g. a KinetusLab Joint block's `t_applied`) come after all other sensors, so
output 1 is always a measured motion, never the force the actuator applied (that is also in
`res.ua` of [`simulate`](@ref)).
"""
struct Plant
    model::Model
    inputs::Vector{Int}
    input_names::Vector{String}
    outputs::Vector{OutSignal}
end

Plant(path::AbstractString; kw...) = Plant(load_model(path); kw...)

function Plant(m::Model; inputs = actuator_names(m), outputs = nothing)
    an = actuator_names(m)
    idx = map(collect(inputs)) do i
        i isa Integer && return Int(i)
        k = findfirst(==(String(i)), an)
        k === nothing && error("no actuator named '$i'; actuators: $(join(an, ", "))")
        k
    end
    all(1 .<= idx .<= m.nu) || error("actuator index out of range 1:$(m.nu)")
    if outputs === nothing
        outputs = m.nsensor > 0 ? default_sensor_outputs(m) : ["qpos:" * j for j in joint_names(m)]
    end
    Plant(m, idx, an[idx], out_signals(m, outputs))
end

# mjtSensor's mjSENS_ACTUATORFRC
const SENS_ACTUATORFRC = 15

"The sensors in model order, the actuator-force sensors last (WP40)."
function default_sensor_outputs(m::Model)
    n = sensor_names(m)
    frc = model_array(m, :sensor_type, m.nsensor) .== SENS_ACTUATORFRC
    vcat(n[.!frc], n[frc])
end

function out_signals(m::Model, outputs)
    if outputs === :state
        m.nq == m.nv || error(":state outputs need nq == nv (no free or ball joints); the model has nq=$(m.nq), nv=$(m.nv)")
        sn = state_labels(m)
        nq, nv = m.nq, m.nv
        return [i <= nq ? OutSignal(sn[i], :qpos, i, i) : i <= nq + nv ? OutSignal(sn[i], :qvel, i - nq, i - nq) :
                OutSignal(sn[i], :act, i - nq - nv, 0) for i in eachindex(sn)]
    end
    layout = sensor_layout(m)
    jn, jt = joint_names(m), joint_types(m)
    qadr = model_array(m, :jnt_qposadr, m.njnt)
    vadr = model_array(m, :jnt_dofadr, m.njnt)
    out = OutSignal[]
    for o in outputs
        s = String(o)
        if startswith(s, "qpos:") || startswith(s, "qvel:")
            j = findfirst(==(s[6:end]), jn)
            j === nothing && error("no joint named '$(s[6:end])'; joints: $(join(jn, ", "))")
            jt[j] in (:slide, :hinge) || error("'$s': only slide and hinge joints have a scalar position")
            push!(out, startswith(s, "qpos:") ? OutSignal(s, :qpos, qadr[j] + 1, vadr[j] + 1) : OutSignal(s, :qvel, vadr[j] + 1, vadr[j] + 1))
            continue
        end
        k = findfirst(x -> x[1] == s, layout)
        k === nothing && error("no sensor named '$s'; sensors: $(join(first.(layout), ", "))")
        _, a, dim = layout[k]
        for i in 1:dim
            push!(out, OutSignal(dim == 1 ? s : "$s[$i]", :sensor, a + i, 0))
        end
    end
    out
end

"Output names of a plant."
output_labels(p::Plant) = [o.name for o in p.outputs]

# mjtSensor values used for units (mujoco/mjmodel.h)
const SENSOR_UNITS = Dict(9 => (:joint, "rad", "m"), 10 => (:joint, "rad/s", "m/s"), 26 => "m", 2 => "m/s",
                          31 => "m/s", 3 => "rad/s", 32 => "rad/s", 1 => "m/s²", 4 => "N", 5 => "N·m")

"The unit of actuator `i` (1-based): V for one named …volt…, else N·m on a hinge, N on a slide (\"\" unknown)."
function actuator_unit(m::Model, i::Integer)
    occursin("volt", lowercase(actuator_names(m)[i])) && return "V"
    trn = model_array(m, :actuator_trntype, m.nu)
    trn[i] in (0, 1) || return ""
    j = model_array(m, :actuator_trnid, 2m.nu)[2i-1] + 1
    t = joint_types(m)[j]
    t === :hinge ? "N·m" : t === :slide ? "N" : ""
end

"""
    output_units(p::Plant) -> Vector{String}

The physical unit of each output, as the app gives it: from the joint type for joint positions and
velocities (m, rad, m/s, rad/s; also for `outputs = :state`), from the sensor type otherwise
(m, m/s, rad/s, m/s², N, N·m; an actuator-force sensor takes its actuator's unit). `""`: unknown.
"""
function output_units(p::Plant)
    m = p.model
    jt = joint_types(m)
    qadr = model_array(m, :jnt_qposadr, m.njnt) .+ 1
    vadr = model_array(m, :jnt_dofadr, m.njnt) .+ 1
    stype = model_array(m, :sensor_type, m.nsensor)
    sobjt = model_array(m, :sensor_objtype, m.nsensor)
    sobj = model_array(m, :sensor_objid, m.nsensor)
    sadr = model_array(m, :sensor_adr, m.nsensor)
    sdim = model_array(m, :sensor_dim, m.nsensor)
    rot(t, r, l) = t === :hinge ? r : t === :slide ? l : ""
    map(p.outputs) do o
        if o.kind === :qpos
            j = findfirst(==(o.index), qadr)
            j === nothing ? "" : rot(jt[j], "rad", "m")
        elseif o.kind === :qvel
            j = findfirst(==(o.index), vadr)
            j === nothing ? "" : rot(jt[j], "rad/s", "m/s")
        elseif o.kind === :sensor
            s = findfirst(k -> sadr[k] < o.index <= sadr[k] + sdim[k], eachindex(sadr))
            s === nothing && return ""
            if stype[s] == 15        # actuator force: the actuator's unit (a voltage is not a force)
                u = actuator_unit(m, sobj[s] + 1)
                return u == "V" ? "" : u
            end
            u = get(SENSOR_UNITS, Int(stype[s]), "")
            u isa Tuple || return u
            sobjt[s] == 3 || return ""   # mjOBJ_JOINT
            rot(jt[sobj[s] + 1], u[2], u[3])
        else
            ""
        end
    end
end

"""
    input_units(p::Plant) -> Vector{String}

The unit of each input (actuator): V for an actuator named …volt…, N·m on a hinge joint, N on a
slide joint, `""` otherwise.
"""
input_units(p::Plant) = [actuator_unit(p.model, i) for i in p.inputs]
"Input (actuator) names of a plant."
input_labels(p::Plant) = copy(p.input_names)

function Base.show(io::IO, p::Plant)
    print(io, "Plant(", p.model, "\n  inputs:  ", join(p.input_names, ", "), "\n  outputs: ", join(output_labels(p), ", "), ")")
end

"Read the plant outputs from `d` (after `KinetusLab.step!`/`forward!`)."
function read_outputs(p::Plant, d::Data)
    sd = any(o -> o.kind === :sensor, p.outputs) ? sensordata(d) : Float64[]
    q = any(o -> o.kind === :qpos, p.outputs) ? qpos(d) : Float64[]
    v = any(o -> o.kind === :qvel, p.outputs) ? qvel(d) : Float64[]
    a = any(o -> o.kind === :act, p.outputs) ? act(d) : Float64[]
    [o.kind === :sensor ? sd[o.index] : o.kind === :qpos ? q[o.index] : o.kind === :qvel ? v[o.index] : a[o.index] for o in p.outputs]
end

"Write plant inputs `u` into the controls of `d` (other actuators stay at zero)."
function write_inputs!(p::Plant, d::Data, u)
    length(u) == length(p.inputs) || throw(DimensionMismatch("the plant has $(length(p.inputs)) inputs, got $(length(u)) values"))
    c = zeros(d.model.nu)
    c[p.inputs] .= u
    set_ctrl!(d, c)
end
