# Linearisation by MuJoCo's finite differences (mjd_transitionFD).

"""
    LinearModel

Linearisation of a [`Plant`](@ref) about an operating point, from [`linearize`](@ref).

* `A, B, C, D`: continuous-time model `ẋ = A x + B u`, `y = C x + D u` (deviations from the
  operating point), from MuJoCo's finite differences of the nonlinear dynamics;
* `Ad, Bd`: its zero-order-hold discretisation over one physics time step `dt`;
* `x_op, u_op, y_op`: the operating point; `qacc_norm`: ‖q̈‖ there (≈ 0 at an equilibrium);
* `state_names`, `input_names`, `output_names`;
* `info`: more about where it came from; for a whole KinetusLab diagram ([`lab_linearize`](@ref)):
  `"operating_point"` (`"at_rest"`, `"settled"` or `"moving"`), `"settle_time"`, `"active_limits"`
  (limits the operating point sits on: the loop is open there in the linear model), `"saturations"`,
  `"output_units"`, `"changes"` and `"text"` (the app's sentence about the operating point).

With ControlSystemsBase loaded, `ss(lin)` gives a `StateSpace` (and `ss(lin; discrete = true)`
the discrete one).
"""
struct LinearModel
    A::Matrix{Float64}
    B::Matrix{Float64}
    C::Matrix{Float64}
    D::Matrix{Float64}
    Ad::Matrix{Float64}
    Bd::Matrix{Float64}
    dt::Float64
    x_op::Vector{Float64}
    u_op::Vector{Float64}
    y_op::Vector{Float64}
    qacc_norm::Float64
    state_names::Vector{String}
    input_names::Vector{String}
    output_names::Vector{String}
    info::Dict{String, Any}
end
LinearModel(A, B, C, D, Ad, Bd, dt, x_op, u_op, y_op, qacc_norm, sn, inn, on) =
    LinearModel(A, B, C, D, Ad, Bd, dt, x_op, u_op, y_op, qacc_norm, sn, inn, on, Dict{String, Any}())

"""
    state_labels(lin::LinearModel), input_labels(lin), output_labels(lin) -> Vector{String}

The names of a linear model's states, inputs and outputs, in the order of A, B, C and D's rows and
columns: the same as `lin.state_names`, `lin.input_names` and `lin.output_names`.
"""
state_labels(lin::LinearModel) = copy(lin.state_names)
input_labels(lin::LinearModel) = copy(lin.input_names)
output_labels(lin::LinearModel) = copy(lin.output_names)

"""
    linearize(p::Plant; qpos = nothing, qvel = nothing, act = nothing, keyframe = nothing,
              u = zeros, eps = 1e-6, centered = true) -> LinearModel

Linearise the nonlinear MuJoCo model about the given state and inputs `u` (default: the
model's `qpos0` at rest with zero input). The state is `x = [δq (per DoF); q̇; act]`.
Check `lin.qacc_norm`: if it is not ≈ 0 the point is not an equilibrium.

A closed mechanism (a linkage: loops held by equality constraints) has fewer degrees of freedom
than joints. Its state holds the independent joints only (the driven joints first; see
`lin.state_names`), the others follow them, and A, B come from the exact constrained dynamics.
"""
function linearize(p::Plant; qpos = nothing, qvel = nothing, act = nothing, keyframe = nothing,
                   u = zeros(length(p.inputs)), eps::Real = 1e-6, centered::Bool = true)
    m = p.model
    d = Data(m)
    reset!(d; keyframe)
    set_state!(d; qpos, qvel, act)
    u = u isa Number ? [Float64(u)] : collect(Float64, u)
    write_inputs!(p, d, u)
    forward!(d)
    y_op = read_outputs(p, d)
    qacc_norm = sqrt(sum(abs2, KinetusLab.qacc(d); init = 0.0))
    x_op = vcat(KinetusLab.qpos(d), KinetusLab.qvel(d), KinetusLab.act(d))
    nv, na, nu, ns = m.nv, m.na, m.nu, m.nsensordata
    nx = 2nv + na
    # MuJoCo writes row-major matrices: fill the transposes and flip
    At = zeros(nx, nx); Bt = zeros(nu, nx); Ct = zeros(nx, ns); Dt = zeros(nu, ns)
    # Differentiate one explicit Euler step (implicit damping off), whatever the model's own
    # integrator, with first-order activations integrated by Euler too (filterexact → filter) and
    # no actearly: its velocity/activation rows are then exactly  v⁺ = v + h·q̈(x,u),
    # act⁺ = act + h·ȧct(x,u),  so the continuous-time Jacobians follow without discretisation
    # error. (filterexact adds e^(−h/τ) terms and actearly a direct u → q̈ path of size O(h);
    # MuJoCo's finite differences also refuse RK4, which would abort the process.)
    # The app (Rust) does the same on a model copy; here the settings are restored afterwards.
    integ = Int(field(m, :opt_integrator)); flags = Int(field(m, :opt_disableflags)); jac = Int(field(m, :opt_jacobian))
    closed = nothing
    # the temporary settings are not changes of the model: its log is restored with them
    nlog = length(m.changes)
    pdyn = field_ptr(m, :actuator_dyntype); pearly = field_ptr(m, :actuator_actearly)
    dyn0 = [unsafe_load(pdyn, i) for i in 1:nu]; early0 = [unsafe_load(pearly, i) for i in 1:nu]
    set_option!(m, :integrator, :euler)
    # Coulomb friction and joint limits are left out of the linear model (as MATLAB's linearize
    # leaves out Coulomb friction), the same as the app
    set_option!(m, :disableflags, flags | mjDSBL_EULERDAMP | mjDSBL_FRICTIONLOSS | mjDSBL_LIMIT)
    for i in 1:nu
        dyn0[i] == mjDYN_FILTEREXACT && unsafe_store!(pdyn, Int32(mjDYN_FILTER), i)
        unsafe_store!(pearly, 0x00, i)
    end
    try
        if is_closed(m)
            set_option!(m, :jacobian, mjJAC_DENSE)
            closed = linearize_closed(p, d, u, eps)
        else
            c_transition_fd(m.ptr, d.ptr, eps, centered, At, nu > 0 ? Bt : C_NULL, ns > 0 ? Ct : C_NULL, (ns > 0 && nu > 0) ? Dt : C_NULL)
        end
    finally
        set_option!(m, :jacobian, jac)
        set_option!(m, :integrator, integ)
        set_option!(m, :disableflags, flags)
        resize!(m.changes, nlog)
        for i in 1:nu
            unsafe_store!(pdyn, dyn0[i], i)
            unsafe_store!(pearly, early0[i], i)
        end
    end
    parts = nonsmooth_parts(m)
    isempty(parts) || @info "$(uppercasefirst(join(parts, ", ", " and "))) $(parts == ["Coulomb friction"] ? "is" : "are") not in the linear model."
    if closed !== nothing
        A, B, C, D, kept, y_op, qacc_norm = closed
        Ad, Bd = zoh(A, B, m.timestep)
        return LinearModel(A, B, C, D, Ad, Bd, m.timestep, x_op, u, y_op, qacc_norm, state_labels(m)[kept], input_labels(p), output_labels(p))
    end
    Ae = Matrix(At'); Be = Matrix(Bt')[:, p.inputs]; Cs = Matrix(Ct'); Ds = Matrix(Dt')
    h = m.timestep
    A = zeros(nx, nx); B = zeros(nx, length(p.inputs))
    A[1:nv, nv+1:2nv] = Matrix(I, nv, nv)                  # δq̇ = v
    A[nv+1:end, :] = Ae[nv+1:end, :] ./ h                  # q̈ and ȧct rows
    A[nv+1:end, nv+1:end] -= Matrix(I, nv + na, nv + na) ./ h
    B[nv+1:end, :] = Be[nv+1:end, :] ./ h
    Ad, Bd = zoh(A, B, h)
    ny = length(p.outputs)
    C = zeros(ny, nx); D = zeros(ny, length(p.inputs))
    for (i, o) in enumerate(p.outputs)
        if o.kind === :sensor
            C[i, :] = Cs[o.index, :]
            D[i, :] = Ds[o.index, p.inputs]
        elseif o.kind === :qpos
            C[i, o.dof] = 1.0
        elseif o.kind === :qvel
            C[i, nv+o.index] = 1.0
        else
            C[i, 2nv+o.index] = 1.0
        end
    end
    LinearModel(A, B, C, D, Ad, Bd, h, x_op, u, y_op, qacc_norm, state_labels(m), input_labels(p), output_labels(p))
end

"The non-smooth parts of a model that [`linearize`](@ref) leaves out: Coulomb friction (`frictionloss`), joint limits, actuator force limits."
function nonsmooth_parts(m::Model)
    v = String[]
    nt = Int(field(m, :ntendon))     # a closed mechanism's loop joint carries these on a fixed tendon
    any(>(0), vcat(model_array(m, :dof_frictionloss, m.nv), model_array(m, :tendon_frictionloss, nt))) && push!(v, "Coulomb friction")
    any(!=(0), vcat(model_array(m, :jnt_limited, m.njnt), model_array(m, :tendon_limited, nt))) && push!(v, "joint limits")
    any(!=(0), model_array(m, :actuator_forcelimited, m.nu)) && push!(v, "actuator force limits")
    v
end

"Zero-order-hold discretisation via the exponential of the augmented matrix `[A B; 0 0]·dt`."
function zoh(A, B, dt)
    nx, nu = size(B)
    M = zeros(nx + nu, nx + nu)
    M[1:nx, 1:nx] = A
    M[1:nx, nx+1:end] = B
    E = exp(M .* dt)
    E[1:nx, 1:nx], E[1:nx, nx+1:end]
end

function Base.show(io::IO, lin::LinearModel)
    print(io, "LinearModel($(size(lin.A, 1)) states, $(size(lin.B, 2)) inputs, $(size(lin.C, 1)) outputs; ",
          "‖q̈‖ = $(round(lin.qacc_norm, sigdigits=3)) at the operating point")
    # the same scale as the app's check: an acceleration that is not round-off of the model's own size
    scale = max(1.0, maximum(abs, lin.A; init = 0.0))
    lin.qacc_norm > 1e-6 * scale &&
        print(io, ": NOT an equilibrium, so A and B describe the motion only near this instant")
    haskey(lin.info, "model") && print(io, "; the whole diagram '", lin.info["model"], "'")
    print(io, ")")
end
