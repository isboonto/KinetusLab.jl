# Controller files written by KinetusLab that take the diagram's model parameters as keywords,
# `make(p, Ts; k = 20)`: the helpers they call. The file holds each field that follows a parameter as
# a Julia expression; for the mechanism it holds the lines of the model's MJCF that follow them, and
# `set_mechanism!` rebuilds the plant's compiled model from the changed MJCF.

# The parameter values for this call: the file's values, with the keywords given (names checked).
function model_params(defaults::NamedTuple, given)
    for k in keys(given)
        haskey(defaults, k) || error("make: the model has no parameter '$k'; its parameters: $(join(keys(defaults), ", "))")
        v = given[k]
        v isa Real && isfinite(v) || error("make: model parameter $k must be a finite number (got $(repr(v)))")
    end
    NamedTuple{keys(defaults)}(Tuple(Float64(haskey(given, k) ? given[k] : defaults[k]) for k in keys(defaults)))
end

# A value as KinetusLab writes it in a change note ("k 8 → 20").
fmt_param(x::Real) = isinteger(x) && abs(x) < 1e15 ? string(Int(x)) : repr(Float64(x))

# The change notes of this call, in the app's words.
param_changes(defaults::NamedTuple, P::NamedTuple) =
    ["$k $(fmt_param(defaults[k])) → $(fmt_param(P[k]))" for k in keys(defaults) if P[k] != defaults[k]]

# Fields the file cannot recompute (a masked subsystem's field, an MPC design, a rotation angle):
# changing a parameter they follow is an error that names them and the way that works (lab_design).
function params_fixed(defaults::NamedTuple, P::NamedTuple, name::AbstractString, fixed)
    for (what, ps) in fixed
        changed = [p for p in ps if P[p] != defaults[p]]
        isempty(changed) && continue
        kw = join(["$p = $(fmt_param(P[p]))" for p in changed], ", ")
        error("make: $(join(changed, ", ")) also set$(length(changed) == 1 ? "s" : "") $what, which this controller file " *
              "cannot recompute: use lab_design(\"$name\"; $kw), which builds the model and its controller again in KinetusLab")
    end
    nothing
end

# what set_mechanism! has applied to a model, per controller (model name): the mechanism field values,
# and the change notes it added
const MECH_APPLIED = WeakKeyDict{Model, Dict{String, Vector{Float64}}}()
const PARAM_NOTES = WeakKeyDict{Model, Dict{String, Vector{String}}}()

# a line of the MJCF with its numbers for these field values (as written when they are the file's)
function mech_line(l, vals, vals0)
    vals == vals0 && return l.old
    io = IOBuffer()
    for (k, (b, slopes)) in enumerate(l.nums)
        print(io, l.parts[k])
        x = b + sum((s * (vals[f] - vals0[f]) for (f, s) in slopes); init = 0.0)
        print(io, isempty(slopes) ? b : x)
    end
    print(io, l.parts[end])
    String(take!(io))
end

# the model's MJCF text, compiled next to the model's file so meshes it names are found
function compile_mjcf(m::Model, xml::AbstractString)
    dir = isempty(m.path) ? tempdir() : dirname(m.path)
    path = joinpath(isdir(dir) ? dir : tempdir(), ".kinetuslab_params_$(getpid())_$(rand(UInt32)).xml")
    try
        write(path, xml)
        q, msg = c_loadxml(path)
        q == C_NULL && error("make: MuJoCo could not compile the model with these parameters:\n$msg")
        Model(q, "", "", String(xml))
    finally
        rm(path; force = true)
    end
end

# Take into `m` every number that differs between the compiled models `was` and `now` (8 bytes at a
# time: the options and statistics, then the arrays); true when `m` held values of its own (set_param!),
# so MuJoCo's derived constants must be computed again.
function merge_model!(m::Model, was::Model, now::Model)
    o1, o2 = MODEL_FIELDS[:opt][1], MODEL_FIELDS[:buffer][1]
    buf(x) = Ptr{UInt64}(rawfield(x.ptr, MODEL_FIELDS, :buffer))
    own = false
    for (f, n) in ((x -> Ptr{UInt64}(x.ptr + o1), (o2 - o1) ÷ 8), (buf, Int(rawfield(m.ptr, MODEL_FIELDS, :nbuffer)) ÷ 8))
        GC.@preserve m was now begin
            pm, pw, pn = f(m), f(was), f(now)
            for i in 1:n
                w, x, v = unsafe_load(pw, i), unsafe_load(pn, i), unsafe_load(pm, i)
                own |= v != w
                w == x || unsafe_store!(pm, x, i)
            end
        end
    end
    own
end

"""
    set_mechanism!(p, name, lines, vals, vals0, changes)

Used by controller files that KinetusLab writes (`make(p, Ts; k = 20)`): set the mechanism fields
that follow the model parameters to `vals` (`vals0`: their values in the file). The lines of the
model's MJCF that hold them are rewritten and the MJCF is compiled again; the values that changed are
copied into `p.model`, which keeps everything set in Julia (`set_param!`, `set_option!`). `changes` ("k 8 → 20") go into
`p.model.changes`, replacing those of an earlier call. The result equals the model that KinetusLab
builds with those parameter values, to round-off.
"""
function set_mechanism!(p::Plant, name::AbstractString, lines, vals, vals0, changes)
    m = p.model
    applied = get!(() -> Dict{String, Vector{Float64}}(), MECH_APPLIED, m)
    v0 = collect(Float64, vals0)
    cur = get(applied, name, v0)
    new = collect(Float64, vals)
    if !isempty(lines) && new != cur
        isempty(m.xml) && error("make: the plant's model has no MJCF text: build it with Plant(load_model(\"$name.xml\"))")
        xml = m.xml
        for l in lines
            old = mech_line(l, cur, v0)
            n = length(findall(old, xml))
            n == 1 || error("make: the plant's model is not \"$name\" as KinetusLab wrote it (a line of its MJCF was found $n times): " *
                            "build the plant from $name.xml")
            xml = replace(xml, old => mech_line(l, new, v0))
        end
        was, now = compile_mjcf(m, m.xml), compile_mjcf(m, xml)
        for k in (:nq, :nv, :nu, :na, :nbody, :njnt, :ngeom, :nsensor, :nsensordata, :nbuffer)
            Int(rawfield(now.ptr, MODEL_FIELDS, k)) == Int(rawfield(m.ptr, MODEL_FIELDS, k)) ||
                error("make: the model parameters changed the structure of the mechanism ($k): use lab_design(\"$name\"; …)")
        end
        # only the values the parameters change: what set_param! or set_option! set in Julia stays
        merge_model!(m, was, now) && set_const!(m)
        m.xml = xml
        m.sha1 = bytes2hex(SHA.sha1(xml))
        applied[name] = new
    end
    notes = get!(() -> Dict{String, Vector{String}}(), PARAM_NOTES, m)
    before = get(notes, name, String[])
    filter!(c -> !(c in before), m.changes)
    append!(m.changes, changes)
    notes[name] = collect(String, changes)
    m
end

"""
    tf_canon(num, den) -> (a, c, d)

The controllable canonical form of `num(s)/den(s)` (coefficients from the highest power) that
KinetusLab's Transfer Fcn blocks use with [`tf_rk4!`](@ref): `x' = [x2, …, xn, u - a·x]`,
`y = c·x + d·u`.
"""
function tf_canon(num, den)
    den = collect(Float64, den)
    num = collect(Float64, num)
    i = findfirst(!=(0), den)
    i === nothing && error("a transfer function's denominator is zero")
    den = den[i:end]
    j = findfirst(!=(0), num)
    num = j === nothing ? Float64[] : num[j:end]
    length(num) > length(den) && error("improper transfer function (numerator degree > denominator degree)")
    n = length(den) - 1
    a = den ./ den[1]
    b = zeros(n + 1)
    for (k, v) in enumerate(num)
        b[n + 1 - length(num) + k] = v / den[1]
    end
    d = b[1]
    [a[n + 2 - i] for i in 1:n], [b[n + 2 - i] - a[n + 2 - i] * d for i in 1:n], d
end
