# Finding and loading mujoco.dll, and the raw C calls we use.
#
# The struct layouts in layout.jl are for MuJoCo 4.1.0 exactly, so the library is checked
# with mj_version() when it is loaded.

const LIB = Ref{Ptr{Cvoid}}(C_NULL)
const LIB_PATH = Ref{String}("")

# function pointers, filled by load_library!
for f in (:mj_loadXML, :mj_deleteModel, :mj_makeData, :mj_deleteData, :mj_resetData, :mj_resetDataKeyframe,
          :mj_step, :mj_forward, :mj_name2id, :mj_id2name, :mj_version, :mj_versionString, :mjd_transitionFD,
          :mj_setConst, :mj_copyModel, :mj_saveLastXML, :mj_integratePos, :mj_fullM)
    @eval const $(Symbol(:p_, f)) = Ref{Ptr{Cvoid}}(C_NULL)
end

libname() = Sys.iswindows() ? "mujoco.dll" : Sys.isapple() ? "libmujoco.dylib" : "libmujoco.so"

"""
    library_candidates() -> Vector{String}

Where KinetusLab looks for the MuJoCo 4.1 library, in order:

1. `ENV["MUJOCO_LIB"]` (the library file itself),
2. `ENV["MUJOCO_DIR"]` (a MuJoCo release folder: `bin/` or `lib/` inside it),
3. `lib/` inside this package (a folder written by KinetusLab's *Export as Julia code* carries its own copy),
4. the MuJoCo release vendored by the Rust edition next to this package
   (`../mujoco_lab_rs/third_party/mujoco-4.1.0`),
5. an installed KinetusLab (for this user `%LOCALAPPDATA%\\Programs\\KinetusLab`, or `%ProgramFiles%\\KinetusLab`),
6. the system library search path.
"""
function library_candidates()
    c = String[]
    haskey(ENV, "MUJOCO_LIB") && push!(c, ENV["MUJOCO_LIB"])
    if haskey(ENV, "MUJOCO_DIR")
        push!(c, joinpath(ENV["MUJOCO_DIR"], "bin", libname()), joinpath(ENV["MUJOCO_DIR"], "lib", libname()))
    end
    push!(c, normpath(joinpath(@__DIR__, "..", "lib", libname())))
    root = normpath(joinpath(@__DIR__, "..", ".."))
    push!(c, joinpath(root, "mujoco_lab_rs", "third_party", "mujoco-4.1.0", "bin", libname()))
    if Sys.iswindows()
        la = get(ENV, "LOCALAPPDATA", "")
        isempty(la) || push!(c, joinpath(la, "Programs", "KinetusLab", libname()))
        for pf in (get(ENV, "ProgramFiles", raw"C:\Program Files"), get(ENV, "ProgramW6432", ""))
            isempty(pf) || push!(c, joinpath(pf, "KinetusLab", libname()))
        end
    end
    push!(c, libname())
    unique(c)
end

"""
    load_library!(path = nothing)

Load the MuJoCo library (by default the first of [`library_candidates`](@ref) that exists).
Called automatically the first time MuJoCo is needed; call it yourself to use another copy.
"""
function load_library!(path::Union{Nothing,AbstractString} = nothing)
    tried = path === nothing ? library_candidates() : [String(path)]
    h = C_NULL
    used = ""
    for p in tried
        (isabspath(p) && !isfile(p)) && continue
        h = Libdl.dlopen(p, Libdl.RTLD_NOW; throw_error = false)
        h === nothing && (h = C_NULL)
        if h != C_NULL
            used = p
            break
        end
    end
    h == C_NULL && error("""MuJoCo 4.1 library not found. Tried:
        $(join(tried, "\n    "))
    Set ENV["MUJOCO_DIR"] to a MuJoCo 4.1.0 release folder (https://github.com/google-deepmind/mujoco/releases)
    or ENV["MUJOCO_LIB"] to the library file, then call KinetusLab.load_library!().""")
    for f in (:mj_loadXML, :mj_deleteModel, :mj_makeData, :mj_deleteData, :mj_resetData, :mj_resetDataKeyframe,
              :mj_step, :mj_forward, :mj_name2id, :mj_id2name, :mj_version, :mj_versionString, :mjd_transitionFD,
              :mj_setConst, :mj_copyModel, :mj_saveLastXML, :mj_integratePos, :mj_fullM)
        getfield(@__MODULE__, Symbol(:p_, f))[] = Libdl.dlsym(h, f)
    end
    v = ccall(p_mj_version[], Cint, ())
    if v != MJ_VERSION_HEADER
        Libdl.dlclose(h)
        error("$used is MuJoCo $(fmt_version(v)), but KinetusLab is built for MuJoCo $(fmt_version(MJ_VERSION_HEADER)) " *
              "(struct layouts differ between versions).")
    end
    LIB[] = h
    LIB_PATH[] = used
    used
end

fmt_version(v) = "$(v ÷ 1_000_000).$((v ÷ 1000) % 1000).$(v % 1000)"

ensure_lib() = (LIB[] == C_NULL && load_library!(); nothing)

"""
    mujoco_version() -> VersionNumber

Version of the loaded MuJoCo library, e.g. `v"4.1.0"`.
"""
function mujoco_version()
    ensure_lib()
    VersionNumber(unsafe_string(ccall(p_mj_versionString[], Cstring, ())))
end

"Path of the loaded MuJoCo library."
library_path() = (ensure_lib(); LIB_PATH[])

# ---- thin wrappers around the C functions -------------------------------------------------

function c_loadxml(file::AbstractString)
    ensure_lib()
    err = zeros(UInt8, 1000)
    m = ccall(p_mj_loadXML[], Ptr{Cvoid}, (Cstring, Ptr{Cvoid}, Ptr{UInt8}, Cint), file, C_NULL, err, length(err))
    msg = unsafe_string(pointer(err))
    m, msg
end

c_delete_model(m) = ccall(p_mj_deleteModel[], Cvoid, (Ptr{Cvoid},), m)
c_make_data(m) = ccall(p_mj_makeData[], Ptr{Cvoid}, (Ptr{Cvoid},), m)
c_delete_data(d) = ccall(p_mj_deleteData[], Cvoid, (Ptr{Cvoid},), d)
c_reset(m, d) = ccall(p_mj_resetData[], Cvoid, (Ptr{Cvoid}, Ptr{Cvoid}), m, d)
c_reset_key(m, d, k) = ccall(p_mj_resetDataKeyframe[], Cvoid, (Ptr{Cvoid}, Ptr{Cvoid}, Cint), m, d, k)
c_step(m, d) = ccall(p_mj_step[], Cvoid, (Ptr{Cvoid}, Ptr{Cvoid}), m, d)
c_forward(m, d) = ccall(p_mj_forward[], Cvoid, (Ptr{Cvoid}, Ptr{Cvoid}), m, d)
c_name2id(m, t, name) = ccall(p_mj_name2id[], Cint, (Ptr{Cvoid}, Cint, Cstring), m, t, name)
function c_id2name(m, t, id)
    p = ccall(p_mj_id2name[], Cstring, (Ptr{Cvoid}, Cint, Cint), m, t, id)
    p == C_NULL ? "" : unsafe_string(p)
end
# q ← q ⊕ v·h on the configuration manifold; the inertia matrix M (symmetric, so row-major = column-major)
c_integrate_pos(m, q, v, h) = ccall(p_mj_integratePos[], Cvoid, (Ptr{Cvoid}, Ptr{Float64}, Ptr{Float64}, Float64), m, q, v, h)
c_full_m(m, d, M) = ccall(p_mj_fullM[], Cvoid, (Ptr{Cvoid}, Ptr{Cvoid}, Ptr{Float64}), m, d, M)
c_set_const(m, d) = ccall(p_mj_setConst[], Cvoid, (Ptr{Cvoid}, Ptr{Cvoid}), m, d)
c_copy_model(m) = ccall(p_mj_copyModel[], Ptr{Cvoid}, (Ptr{Cvoid}, Ptr{Cvoid}), C_NULL, m)
# copy into an existing model of the same sizes (set_mechanism!)
c_copy_model_into(dst, src) = ccall(p_mj_copyModel[], Ptr{Cvoid}, (Ptr{Cvoid}, Ptr{Cvoid}), dst, src)
function c_save_last_xml(file::AbstractString, m)
    err = zeros(UInt8, 1000)
    ok = ccall(p_mj_saveLastXML[], Cint, (Cstring, Ptr{Cvoid}, Ptr{UInt8}, Cint), file, m, err, length(err))
    ok, unsafe_string(pointer(err))
end
c_transition_fd(m, d, eps, centered, A, B, C, D) =
    ccall(p_mjd_transitionFD[], Cvoid, (Ptr{Cvoid}, Ptr{Cvoid}, Float64, UInt8, Ptr{Float64}, Ptr{Float64}, Ptr{Float64}, Ptr{Float64}),
          m, d, eps, centered ? 0x01 : 0x00, A, B, C, D)

# mjtObj values used for names
const mjOBJ_BODY = 1
const mjOBJ_JOINT = 3
const mjOBJ_ACTUATOR = 19
const mjOBJ_SENSOR = 20
# mjtJoint
const mjJNT_FREE = 0
const mjJNT_BALL = 1
const mjJNT_SLIDE = 2
const mjJNT_HINGE = 3

const mjDSBL_FRICTIONLOSS = 1 << 2
const mjDSBL_LIMIT = 1 << 3
const mjDSBL_CLAMPCTRL = 1 << 8
const mjDSBL_EULERDAMP = 1 << 15
const mjDYN_FILTER = 2        # mjtDyn: first-order filter, Euler
const mjDYN_FILTEREXACT = 3   # mjtDyn: first-order filter, exact
