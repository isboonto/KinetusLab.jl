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
# and s ≈ 0 pole-zero pairs that `minreal` does not cancel. The app's rule (`clean_num`): drop the
# coefficients below 1e-7·max at the high-order end, set those below 1e-9·max at the low end to
# 0, then cancel the zeros that sit on poles (relative tolerance 1e-4, as the app's `minreal`).

# coefficients, highest power first
function clean_poly(c::AbstractVector{<:Real})
    c = Float64.(collect(c))
    m = maximum(abs, c; init = 0.0)
    m == 0 && return [0.0]
    c = c[findfirst(x -> abs(x) >= 1e-7 * m, c):end]
    for k in length(c):-1:2
        abs(c[k]) < 1e-9 * m || break
        c[k] = 0.0
    end
    c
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
cleaned of the finite-difference residue as the app's pages are: numerator and denominator
coefficients below 1e-7·max at the high-order end are dropped and those below 1e-9·max at the
low end set to 0, then zeros that sit on poles are cancelled (relative tolerance 1e-4). Use
`tf(lin)`, not `tf(ss(lin))`: the latter keeps terms like −2·10⁻¹⁴ s³, a zero near 10¹⁴ rad/s that
makes `margin` report PM = 414°. `discrete = true` gives the ZOH model over the physics step.
"""
function tf(lin::KinetusLab.LinearModel; discrete::Bool = false)
    G = tf(ss(lin; discrete))
    ny, nu = size(G)
    nums = [Float64[] for _ in 1:ny, _ in 1:nu]
    dens = [Float64[] for _ in 1:ny, _ in 1:nu]
    for i in 1:ny, j in 1:nu
        g = G.matrix[i, j]
        nums[i, j], dens[i, j] = minreal_poly(clean_poly(numvec(g)), clean_poly(denvec(g)))
    end
    discrete ? tf(nums, dens, lin.dt) : tf(nums, dens)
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
