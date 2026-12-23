# Changing physical parameters of a loaded model (parameter studies, robustness checks).

# key => (object type, what the name selects, unit/description)
const PARAM_KEYS = (
    :dof_damping => "viscous damping of a joint's DoFs (N·s/m or N·m·s/rad)",
    :dof_frictionloss => "Coulomb friction of a joint's DoFs (N or N·m)",
    :dof_armature => "rotor inertia added to a joint's DoFs (kg or kg·m²)",
    :jnt_stiffness => "spring stiffness of a joint (N/m or N·m/rad)",
    :actuator_gear => "gear of an actuator (a number: the first gear value, or all 6)",
    :actuator_forcerange => "force range of an actuator (f for ±f, or [lo, hi]; force-limits it)",
    :actuator_ctrlrange => "control range of an actuator (c for ±c, or [lo, hi]; control-limits it)",
    :actuator_gainprm => "gain parameters of an actuator (a number: the first one, or up to 10)",
    :actuator_biasprm => "bias parameters of an actuator (a number: the first one, or up to 10)",
    :jnt_range => "range of a joint ([lo, hi], rad or m; turns its limit on)",
    :body_mass => "mass of a body (kg); its inertia is scaled with it",
    :opt_gravity => "gravity vector (m/s², 3 values; no name)",
    :opt_timestep => "physics time step (s; no name)",
)
param_keys_text() = join(("  :$k — $d" for (k, d) in PARAM_KEYS), "\n")

function check_key(key::Symbol)
    any(p -> p.first === key, PARAM_KEYS) && return
    error("set_param!: unknown parameter :$key. Supported:\n" * param_keys_text())
end

# 0-based id of a named object (or a 1-based index)
function object_id(m::Model, objtype, what, name, n)
    if name isa Integer
        1 <= name <= n || error("set_param!: no $what number $name (the model has $n)")
        return Int(name) - 1
    end
    id = c_name2id(m.ptr, objtype, String(name))
    id >= 0 || error("set_param!: no $what named '$name'; $(what)s: " *
                     join(filter(!isempty, names_of(m, objtype, n)), ", "))
    Int(id)
end

store!(p::Ptr{Float64}, i::Integer, v) = unsafe_store!(p, Float64(v), i + 1)   # i is 0-based

"""
    set_param!(m::Model, key, name, value) -> m
    set_param!(m::Model, key, value) -> m          (options: :opt_gravity, :opt_timestep)

Change one physical parameter of a loaded model in place, e.g.

```julia
set_param!(m, :body_mass, "pole", 0.2)           # kg; the inertia is scaled with the mass
set_param!(m, :dof_damping, "theta", 0.01)       # all DoFs of that joint
set_param!(m, :jnt_stiffness, "x", 40.0)
set_param!(m, :actuator_gear, "force", 2.0)      # the first gear value (or a 6-vector)
set_param!(m, :actuator_forcerange, "force", 6)  # ±6 N (or [lo, hi])
set_param!(m, :jnt_range, "x", [-0.5, 0.5])      # m or rad; the limit is turned on
set_param!(m, :opt_gravity, [0, 0, -1.62])       # the Moon
```

Geometry (`geom_size`, `body_pos`) is not offered: MuJoCo computes the inertias from it when it
compiles, so changing it in a compiled model gives a wrong plant (change the MJCF, or a mask or
model parameter of a KinetusLab diagram, instead).

Every change is logged in `m.changes` (`"body_mass pole 0.1 → 0.2"`), which a run's `info` and the
CSV header of [`write_csv`](@ref) list as `changed:` lines.

`name` is the body / joint / actuator name (or its 1-based number). Unknown keys give an error that
lists the supported ones. MuJoCo's derived constants are recomputed (`mj_setConst`), so a following
[`linearize`](@ref) or [`simulate`](@ref) uses the new value. [`with_params`](@ref) changes a copy.
"""
function set_param! end

# write values v at 0-based positions i0, i0+1, … of a model array; returns the old values
function store_all!(m::Model, key::Symbol, i0::Integer, v)
    p = field_ptr(m, key)
    old = [unsafe_load(p, i0 + k) for k in eachindex(v)]
    foreach(k -> store!(p, i0 + k - 1, v[k]), eachindex(v))
    old
end
one_or_all(old, new) = length(old) == 1 ? (old[1], new[1]) : (old, new)

# a range given as r (±r) or [lo, hi]
function range_value(value, what)
    v = value isa Number ? [-abs(Float64(value)), abs(Float64(value))] : collect(Float64, value)
    length(v) == 2 && v[1] < v[2] || error("set_param!: a $what is r (for ±r) or [lo, hi] with lo < hi (got $value)")
    v
end

function set_param!(m::Model, key::Symbol, name, value)
    check_key(key)
    key in (:opt_gravity, :opt_timestep) && error("set_param!: :$key has no name: set_param!(m, :$key, value)")
    shown = name isa Integer ? string(name) : String(name)
    if key in (:dof_damping, :dof_frictionloss, :dof_armature)
        j = object_id(m, mjOBJ_JOINT, "joint", name, m.njnt)
        adr = Int(unsafe_load(field_ptr(m, :jnt_dofadr), j + 1))
        t = unsafe_load(field_ptr(m, :jnt_type), j + 1)
        nd = t == mjJNT_FREE ? 6 : t == mjJNT_BALL ? 3 : 1
        v = value isa Number ? fill(value, nd) : collect(value)
        length(v) == nd || error("set_param!: joint '$name' has $nd DoFs; give one value or $nd")
        old = store_all!(m, key, adr, v)
        o, n = one_or_all(old, v)
    elseif key === :jnt_stiffness
        j = object_id(m, mjOBJ_JOINT, "joint", name, m.njnt)
        o, n = store_all!(m, key, j, [value])[1], value
    elseif key === :jnt_range
        j = object_id(m, mjOBJ_JOINT, "joint", name, m.njnt)
        t = unsafe_load(field_ptr(m, :jnt_type), j + 1)
        t in (mjJNT_HINGE, mjJNT_SLIDE) || error("set_param!: :jnt_range is for hinge and slide joints")
        n = range_value(value, "joint range")
        o = store_all!(m, key, 2j, n)
        unsafe_store!(field_ptr(m, :jnt_limited), 0x01, j + 1)
    elseif key === :actuator_gear
        m.nu == Int(field(m, :nout)) ||
            error("set_param!: :actuator_gear needs one force output per actuator (this model has tendon/site transmissions)")
        a = object_id(m, mjOBJ_ACTUATOR, "actuator", name, m.nu)
        v = value isa Number ? [value] : collect(value)
        1 <= length(v) <= 6 || error("set_param!: a gear has 1 to 6 values")
        o, n = one_or_all(store_all!(m, key, 6a, v), v)
    elseif key in (:actuator_forcerange, :actuator_ctrlrange)
        a = object_id(m, mjOBJ_ACTUATOR, "actuator", name, m.nu)
        n = range_value(value, key === :actuator_forcerange ? "force range" : "control range")
        o = store_all!(m, key, 2a, n)
        flag = key === :actuator_forcerange ? :actuator_forcelimited : :actuator_ctrllimited
        unsafe_store!(field_ptr(m, flag), 0x01, a + 1)
    elseif key in (:actuator_gainprm, :actuator_biasprm)
        a = object_id(m, mjOBJ_ACTUATOR, "actuator", name, m.nu)
        v = value isa Number ? [value] : collect(value)
        1 <= length(v) <= 10 || error("set_param!: :$key has 1 to 10 values")
        o, n = one_or_all(store_all!(m, key, 10a, v), v)
    elseif key === :body_mass
        b = object_id(m, mjOBJ_BODY, "body", name, m.nbody)
        b == 0 && error("set_param!: the world body has no mass")
        value > 0 || error("set_param!: a mass must be positive (got $value)")
        pm = field_ptr(m, :body_mass)
        old = unsafe_load(pm, b + 1)
        s = old > 0 ? value / old : 1.0
        pi_ = field_ptr(m, :body_inertia)
        foreach(k -> store!(pi_, 3b + k - 1, s * unsafe_load(pi_, 3b + k)), 1:3)
        store!(pm, b, value)
        o, n = old, value
    end
    log_change!(m, "$key $shown $(fmt_value(o)) → $(fmt_value(n))")
    set_const!(m)
end

function set_param!(m::Model, key::Symbol, value)
    check_key(key)
    if key === :opt_timestep
        value > 0 || error("set_param!: the time step must be positive")
        set_option!(m, :timestep, Float64(value))
    elseif key === :opt_gravity
        g = collect(Float64, value)
        length(g) == 3 || error("set_param!: gravity has 3 values")
        off0 = MODEL_FIELDS[:opt][1]
        off, _, _ = OPTION_FIELDS[:gravity]
        old = unsafe_load(Ptr{NTuple{3, Float64}}(m.ptr + off0 + off))
        unsafe_store!(Ptr{NTuple{3, Float64}}(m.ptr + off0 + off), (g[1], g[2], g[3]))
        log_change!(m, "opt_gravity $(fmt_value(collect(old))) → $(fmt_value(g))")
    else
        error("set_param!: :$key needs a name: set_param!(m, :$key, name, value)")
    end
    set_const!(m)
end

# recompute the derived constants (subtree masses, actuator_acc0, ...) at qpos0
function set_const!(m::Model)
    d = Data(m)
    c_set_const(m.ptr, d.ptr)
    m
end

"""
    copy(m::Model) -> Model

An independent copy of a compiled model (`mj_copyModel`).
"""
function Base.copy(m::Model)
    p = c_copy_model(m.ptr)
    p == C_NULL && error("mj_copyModel failed")
    m2 = Model(p, m.path, m.sha1, m.xml, copy(m.changes), m.origin)
    # what a controller file's make(p, Ts; k = 20) has set in it (set_mechanism!)
    for dict in (MECH_APPLIED, PARAM_NOTES)
        haskey(dict, m) && (dict[m2] = deepcopy(dict[m]))
    end
    m2
end

"""
    with_params(m::Model; key = value or name => value or [name => value, …], …) -> Model
    with_params(p::Plant; …) -> Plant

A copy of the model with some parameters changed (the original is left as it is), e.g.

```julia
m2 = with_params(m; body_mass = "pole" => 0.2, dof_damping = ["x" => 0.5, "theta" => 0.01],
                 opt_gravity = [0, 0, -1.62])
for k in (0.5, 1.0, 2.0)
    r = simulate(with_params(p; body_mass = "pole" => 0.1k), ctl; T = 5)
end
```

The keys are those of [`set_param!`](@ref). A `Plant` keeps its inputs and outputs. The copy's
`changes` log lists what was changed, so its runs say so in their `info` and CSV header.
"""
function with_params(m::Model; kw...)
    m2 = copy(m)
    for (key, v) in kw
        check_key(key)
        if key in (:opt_gravity, :opt_timestep)
            set_param!(m2, key, v)
        else
            for pr in (v isa Pair ? [v] : v)
                pr isa Pair || error("with_params: give $key = name => value (or a vector of them)")
                set_param!(m2, key, pr.first, pr.second)
            end
        end
    end
    m2
end
with_params(p::Plant; kw...) = Plant(with_params(p.model; kw...), p.inputs, p.input_names, p.outputs)
