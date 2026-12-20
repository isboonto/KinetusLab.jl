# Closed mechanisms (a four-bar linkage, a slider-crank): joints tied together by MuJoCo equality
# constraints φ(q) = 0. The linear model uses the independent joints only, with the exact constrained
# dynamics (the app does the same, mujoco_lab_rs/src/closed.rs):
#
#   J = ∂φ/∂q,  q̇ = T q̇ᵢ,  T = [I; −J_d⁺ J_i],  (TᵀM T) q̈ᵢ = Tᵀ(τ − M Ṫ q̇ᵢ)
#
# M the inertia matrix, τ MuJoCo's unconstrained generalised force.

const mjJAC_DENSE = 0
const mjTRN_JOINT = 0

"Whether the model has loops closed by equality constraints."
is_closed(m::Model) = Int(field(m, :neq)) > 0

# φ(q) and J (rows: the active equality constraints); the model must be set to dense Jacobians
function loop_residual(d::Data)
    m = d.model
    c_forward(m.ptr, d.ptr)
    ne, nv = Int(rawfield(d.ptr, DATA_FIELDS, :ne)), m.nv
    (ne == 0 || nv == 0) && return zeros(0), zeros(0, nv)
    data_array(d, :efc_pos, ne), permutedims(reshape(data_array(d, :efc_J, ne * nv), nv, ne))
end

loop_pinv(A) = pinv(A; rtol = 1e-9)

function move_joints!(d::Data, dq, h = 1.0)
    q = qpos(d)
    c_integrate_pos(d.model.ptr, q, dq, h)
    set_qpos!(d, q)
end

# move the joints `free` until the loops close (Newton, steps of at most 0.3); returns max |φ|
function close_loops!(d::Data, free)
    φ, J = loop_residual(d)
    e = maximum(abs, φ; init = 0.0)
    best, q = e, qpos(d)
    for _ in 1:200
        (best < 1e-14 || isempty(free)) && break
        s = -loop_pinv(J[:, free]) * φ
        big = maximum(abs, s; init = 0.0)
        (isfinite(big) && big >= 1e-16) || break
        g = min(0.3 / big, 1.0)
        dq = zeros(d.model.nv)
        dq[free] = g .* s
        move_joints!(d, dq)
        φ, J = loop_residual(d)
        e = maximum(abs, φ; init = 0.0)
        if e < best
            best, q = e, qpos(d)
        elseif g == 1.0 && best < 1e-7
            break
        end
    end
    set_qpos!(d, q)
    c_forward(d.model.ptr, d.ptr)
    best
end

# the independent and dependent DoFs at the (closed) configuration of `d`: the driven joints, then
# those nearest the World, stay independent as long as the choice is well conditioned
function independent_joints(d::Data)
    m = d.model
    _, J = loop_residual(d)
    trn, tid = model_array(m, :actuator_trntype, m.nu), model_array(m, :actuator_trnid, 2m.nu)
    vadr = model_array(m, :jnt_dofadr, m.njnt)
    driven = [vadr[tid[2i-1]+1] + 1 for i in 1:m.nu if trn[i] == mjTRN_JOINT]
    left, dep = collect(1:m.nv), Int[]
    nrm(c) = sqrt(sum(abs2, view(J, :, c)))
    scale = maximum(nrm, left; init = 0.0)
    while !isempty(left)
        big = maximum(nrm, left)
        big > 1e-7 * scale || break
        good = filter(c -> nrm(c) > 0.1 * big, left)
        free = filter(!in(driven), good)
        c = maximum(isempty(free) ? good : free)
        u = J[:, c] ./ nrm(c)
        for k in left
            J[:, k] .-= u .* sum(u .* J[:, k])
        end
        filter!(!=(c), left)
        push!(dep, c)
    end
    left, sort!(dep)
end

# the linear model of a closed mechanism at the state of `d` (its model already has the
# linearisation settings): (A, B, C, D, kept states, y_op, ‖q̈‖)
function linearize_closed(p::Plant, d::Data, u, eps)
    m = p.model
    nv, na, nu = m.nv, m.na, length(p.inputs)
    close_loops!(d, 1:nv)
    ind, dep = independent_joints(d)
    ni = length(ind)
    q0 = qpos(d)
    function tangent(dd)
        _, J = loop_residual(dd)
        T = zeros(nv, ni)
        T[ind, :] = Matrix(I, ni, ni)
        T[dep, :] = -loop_pinv(J[:, dep]) * J[:, ind]
        T
    end
    d2 = Data(m)
    function f(x, u)
        v = x[ni+1:2ni]
        dq = zeros(nv); dq[ind] = x[1:ni]
        set_qpos!(d, q0)
        move_joints!(d, dq)
        close_loops!(d, dep)
        T = tangent(d)
        set_qvel!(d, T * v)
        na > 0 && set_act!(d, x[2ni+1:end])
        write_inputs!(p, d, u)
        forward!(d)
        y = read_outputs(p, d)
        τ = data_array(d, :qfrc_smooth, nv)
        M = zeros(nv, nv)
        c_full_m(m.ptr, d.ptr, M)
        Tv = zeros(nv)
        if any(!iszero, v)
            e = 1e-6 / max(1.0, maximum(abs, qvel(d)))
            at(h) = (set_qpos!(d2, qpos(d)); move_joints!(d2, qvel(d), h); tangent(d2) * v)
            Tv = (at(e) - at(-e)) / 2e
        end
        a = T * ((T' * M * T) \ (T' * (τ - M * Tv))) + Tv
        vcat(v, a[ind], data_array(d, :act_dot, na)), y, sqrt(sum(abs2, a))
    end
    x0 = vcat(zeros(ni), qvel(d)[ind], act(d))
    _, y_op, qn = f(x0, u)
    n, ny, e = length(x0), length(p.outputs), max(Float64(eps), 1e-7)
    A, B, C, D = zeros(n, n), zeros(n, nu), zeros(ny, n), zeros(ny, nu)
    for j in 1:n
        xp, xm = copy(x0), copy(x0)
        xp[j] += e; xm[j] -= e
        (fp, yp, _), (fm, ym, _) = f(xp, u), f(xm, u)
        A[:, j] = (fp - fm) / 2e
        C[:, j] = (yp - ym) / 2e
    end
    for j in 1:nu
        up, um = copy(u), copy(u)
        up[j] += e; um[j] -= e
        (fp, yp, _), (fm, ym, _) = f(x0, up), f(x0, um)
        B[:, j] = (fp - fm) / 2e
        D[:, j] = (yp - ym) / 2e
    end
    A, B, C, D, vcat(ind, nv .+ ind, 2nv .+ (1:na)), y_op, qn
end
