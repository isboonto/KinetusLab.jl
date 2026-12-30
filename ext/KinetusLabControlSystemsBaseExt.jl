# Loaded automatically when both KinetusLab and ControlSystemsBase (or ControlSystems) are loaded.
module KinetusLabControlSystemsBaseExt

using KinetusLab
using ControlSystemsBase
using LinearAlgebra: eigvals
import ControlSystemsBase: ss, tf

"""
    ss(lin::LinearModel; discrete = false)

The linearised MuJoCo plant as a ControlSystems `StateSpace`: continuous by default, or the
zero-order-hold discretisation over the physics time step with `discrete = true`.
"""
ss(lin::KinetusLab.LinearModel; discrete::Bool = false) =
    discrete ? ss(lin.Ad, lin.Bd, lin.C, lin.D, lin.dt) : ss(lin.A, lin.B, lin.C, lin.D)

# ---- WP46 (F254): tf(lin) without the finite-difference residue ----
# A linearisation by finite differences leaves coefficients of ~1e-14 where the exact model has 0:
# `tf(ss(lin))` then has a zero at ~1e14-1e16 rad/s (a phase of +270°, PM = 414°, axes to 1e21)
# and s ≈ 0 pole-zero pairs that `minreal` does not cancel. The app's rule (`clean_num`): a numerator
# coefficient is noise when it is small (1e-7 at the high-order end, 1e-10 further on) beside the
# largest one and also beside the denominator's of the same power. The denominator is rebuilt from the
# eigenvalues of A (its leading 1 is small beside a stiff model's other coefficients, but no noise),
# those within rounding of 0 set to 0. Then the zeros that sit on poles are cancelled (relative
# tolerance 1e-4, as the app's `minreal`).

# coefficients, highest power first
function clean_num(num::AbstractVector{<:Real}, den)
    c = Float64.(collect(num))
    m = maximum(abs, c; init = 0.0)
    m == 0 && return [0.0]
    env = poly_from_roots([-max(abs(p), 1.0) for p in poly_roots(den)])     # den without cancellation
    k = length(env) - length(c)
    e(i) = 1 <= i + k <= length(env) ? env[i+k] : 1.0
    r = maximum(abs(c[i]) / e(i) for i in eachindex(c))
    noise(i, tol) = abs(c[i]) < tol * m && (abs(c[i]) / e(i) < tol * r || abs(c[i]) < 1e-4 * tol * e(i))
    first = something(findfirst(i -> !noise(i, 1e-7), eachindex(c)), length(c))
    [noise(i, 1e-10) ? 0.0 : c[i] for i in first:length(c)]
end

# the characteristic polynomial from the poles; those within rounding of 0 are 0
function char_poly(poles)
    tol = 10 * sqrt(eps() * maximum(abs, poles; init = 1.0))
    poly_from_roots([abs(p) < tol ? zero(p) : p for p in poles])
end

function poly_roots(c)
    n = length(c) - 1
    n <= 0 && return ComplexF64[]
    A = zeros(n, n)
    A[1, :] = -c[2:end] ./ c[1]
    for i in 2:n
        A[i, i-1] = 1.0
    end
    ComplexF64.(eigvals(A))
end

function poly_from_roots(r)
    c = ComplexF64[1.0]
    for x in r
        c = [c; 0.0] .- x .* [0.0; c]
    end
    real.(c)
end

function minreal_poly(num, den; tol = 1e-4)
    all(iszero, num) && return [0.0], den
    zs, ps = poly_roots(num), poly_roots(den)
    keep = ComplexF64[]
    for z in zs
        if !isempty(ps)
            d, i = findmin(p -> abs(z - p), ps)
            if d <= tol * max(1.0, abs(ps[i]))
                deleteat!(ps, i)
                continue
            end
        end
        push!(keep, z)
    end
    # nothing cancelled: keep the coefficients (rebuilding from the roots loses digits)
    length(keep) == length(zs) && return num, den
    num[1] .* poly_from_roots(keep), den[1] .* poly_from_roots(ps)
end

"""
    tf(lin::LinearModel; discrete = false)

The linearised plant as a ControlSystems transfer function (MATLAB `tf(linsys)` and `minreal`),
cleaned of the finite-difference residue as the app's pages are: numerator coefficients that are
rounding noise are dropped, the denominator is the characteristic polynomial of A, then zeros that
sit on poles are cancelled (relative tolerance 1e-4). Use
`tf(lin)`, not `tf(ss(lin))`: the latter keeps terms like −2·10⁻¹⁴ s³, a zero near 10¹⁴ rad/s that
makes `margin` report PM = 414°. `discrete = true` gives the ZOH model over the physics step, made from
the cleaned continuous one. At a small step all slow poles of G(z) lie near z = 1 and its coefficients
lose digits: `ss(lin; discrete = true)` is the more accurate one for calculations.
"""
function tf(lin::KinetusLab.LinearModel; discrete::Bool = false)
    if discrete
        # (zeros and poles are compared in s: in z different ones lie closer than any useful tolerance)
        Gc = tf(lin)
        Gd = [tf(c2d(ss(Gc[i, j]), lin.dt, :zoh)).matrix[1] for i in 1:size(Gc, 1), j in 1:size(Gc, 2)]
        return tf([numvec(g) for g in Gd], [denvec(g) for g in Gd], lin.dt)
    end
    G = tf(ss(lin))
    ny, nu = size(G)
    nums = [Float64[] for _ in 1:ny, _ in 1:nu]
    dens = [Float64[] for _ in 1:ny, _ in 1:nu]
    den = char_poly(eigvals(lin.A))
    for i in 1:ny, j in 1:nu
        g = G.matrix[i, j]
        num = numvec(g) ./ denvec(g)[1]
        nums[i, j], dens[i, j] = minreal_poly(clean_num(num, den), den)
    end
    tf(nums, dens)
end

# the same concepts under ControlSystemsBase's names, so `poles(lin)` etc. work with both loaded
ControlSystemsBase.poles(lin::KinetusLab.LinearModel) = eigvals(lin.A)
ControlSystemsBase.state_names(lin::KinetusLab.LinearModel) = copy(lin.state_names)
ControlSystemsBase.input_names(lin::KinetusLab.LinearModel) = copy(lin.input_names)
ControlSystemsBase.output_names(lin::KinetusLab.LinearModel) = copy(lin.output_names)

"""
    DiscreteController(K, Ts; r = 0, output = 1:ControlSystemsBase.ninputs(K), method = :tustin)

Run a ControlSystems controller `K` (a `StateSpace` or transfer function from the error
`e = r - y[output]` to `u`) inside `simulate` with sample time `Ts`. A continuous `K` is
discretised with `c2d(K, Ts, method)`; a discrete one must already have sample time `Ts`.
"""
function KinetusLab.DiscreteController(K::LTISystem, Ts::Real; r = 0.0, output = 1:ControlSystemsBase.ninputs(K), method = :tustin)
    Kss = ss(K)
    if iscontinuous(Kss)
        Kd = c2d(Kss, Ts, method)
    else
        isapprox(Kss.Ts, Ts; rtol = 1e-9) || error("the controller's sample time $(Kss.Ts) differs from Ts = $Ts")
        Kd = Kss
    end
    KinetusLab.DiscreteController(Kd.A, Kd.B, Kd.C, Kd.D; r, output, Ts = Float64(Ts))
end

end
