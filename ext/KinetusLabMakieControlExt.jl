# Loaded automatically when KinetusLab, ControlSystemsBase and Makie (GLMakie / CairoMakie) are all
# loaded. ControlSystems' plot names, drawn with Makie in the app's units and LaTeX labels:
#   bodeplot(G), marginplot(G), nyquistplot(L), rlocusplot(L), pzmap(G), stepplot(G), impulseplot(G)
# Each returns the Makie `Figure` (add to it, or `save("fig.pdf", fig)` with CairoMakie).
# The numbers come from ControlSystemsBase (bode, margin, nyquist, rlocus, step); Makie only draws.
# (ControlSystemsBase's own Makie versions stay available as `CSMakie.bodeplot` etc.)
module KinetusLabMakieControlExt

using KinetusLab
using ControlSystemsBase
using ControlSystemsBase: LTISystem, DelayLtiSystem
using Makie
using LinearAlgebra: eigvals, I

const COLORS = Makie.wong_colors()
const STYLES = [:solid, :dash, :dot, :dashdot]
color_of(k) = COLORS[mod1(k, length(COLORS))]
style_of(k) = STYLES[mod1(k, length(STYLES))]

function __init__()
    # F186: `?bodeplot` shows these methods' docstrings first (Julia lists the docstrings of a
    # function module by module, in load order: ControlSystemsBase's Plots recipes came first)
    mods = Base.Docs.modules
    k = findfirst(==(@__MODULE__), mods)
    if k !== nothing && k > 1
        deleteat!(mods, k)
        pushfirst!(mods, @__MODULE__)
    end
end

const Sys = Union{LTISystem, KinetusLab.LinearModel}
lti(s::LTISystem) = s
lti(s::KinetusLab.LinearModel) = ss(s)

# each system to draw, with the object it came from (a LinearModel keeps its signal names, F187)
struct Entry
    sys::LTISystem
    src::Any
end
entries(s::Sys) = [Entry(lti(s), s)]
entries(v::AbstractVector) = [Entry(lti(s), s) for s in v]

named(e::Entry) = e.src isa KinetusLab.LinearModel
in_names(e::Entry) = named(e) ? e.src.input_names : ControlSystemsBase.input_names(e.sys)
out_names(e::Entry) = named(e) ? e.src.output_names : ControlSystemsBase.output_names(e.sys)
issiso_(s) = ControlSystemsBase.ninputs(s) == 1 && ControlSystemsBase.noutputs(s) == 1
ionames(e::Entry, i, j) = issiso_(e.sys) && !named(e) ? "" : " ($(in_names(e)[j]) → $(out_names(e)[i]))"

# a delay system without its delays (every e^{-sτ} = 1): its poles and zeros set the frequency grid
function delay_free(s::DelayLtiSystem)
    n = length(s.Tau)
    n == 0 ? s.P.P : lft(s.P.P, ss(Matrix{Float64}(I, n, n)))
end
delay_free(s) = s

"""
    wgrid(systems; n = 1000)

Log-spaced frequencies [rad/s] two decades either side of the poles and zeros (1000 points, so a
resonance peak is placed to within 0.5 %), plus, for every pole with ζ < 0.05, 40 points across
ωn(1 ± 3ζ) and the peak frequency itself (F188: a lightly damped peak is drawn to its full height).
A root more than 10⁶× the median root magnitude away (finite-difference residue, such as a zero at
10¹⁴ rad/s) does not stretch the grid (F254). With a delay τ the grid ends at 10/τ or one decade
past the delay-free gain crossovers, whichever is larger (F255).
"""
function wgrid(ss_::Vector; n = 1000)
    w1, w2 = Inf, 0.0
    extra = Float64[]
    for s0 in ss_
        s = delay_free(s0)
        np = length(poles(s))
        sp = [isdiscrete(s) ? log(complex(p)) / s.Ts : complex(p) for p in vcat(poles(s), tzeros(s))]
        mags = sort([abs(x) for x in sp if 1e-9 < abs(x) < Inf])
        med = isempty(mags) ? 1.0 : mags[cld(length(mags), 2)]
        m = Float64[]
        for (k, x) in enumerate(sp)
            a = abs(x)
            1e-9 < a < Inf && 1e-6 * med <= a <= 1e6 * med || continue
            p = x
            push!(m, a)
            # a lightly damped pole (not a zero): fill its resonance
            if k <= np && abs(imag(p)) > 1e-9
                ζ = -real(p) / a
                if ζ < 0.05
                    z = max(abs(ζ), 1e-4)
                    append!(extra, range(a * (1 - 3z), a * (1 + 3z); length = 40))
                    ζ > 0 && push!(extra, a * sqrt(max(1 - 2ζ^2, 0.0)))
                end
            end
        end
        lo, hi = isempty(m) ? (1.0, 1.0) : extrema(m)
        a1, a2 = 10.0^(floor(log10(lo)) - 2), 10.0^(ceil(log10(hi)) + 2)
        τs = s0 isa DelayLtiSystem ? filter(>(0), s0.Tau) : Float64[]
        if !isempty(τs)
            wc = gain_crossovers(s, a1, a2)
            a2 = max(10 / minimum(τs), 10 * (isempty(wc) ? hi : maximum(wc)))
        end
        w1, w2 = min(w1, a1), max(w2, a2)
    end
    isfinite(w1) || ((w1, w2) = (1e-2, 1e2))
    hi_lim = any(isdiscrete, ss_) ? minimum(s -> isdiscrete(s) ? π / s.Ts : Inf, ss_) : Inf
    w2 = min(w2, hi_lim)
    w = exp10.(range(log10(w1), log10(w2); length = n))
    sort!(unique!(vcat(w, filter(x -> w1 <= x <= w2, extra))))
end

# the frequencies [rad/s] where some channel's |G| crosses 1, on a coarse grid
function gain_crossovers(s, a1, a2)
    w = exp10.(range(log10(a1), log10(a2); length = 400))
    mag = bode(s, w)[1]
    out = Float64[]
    for i in axes(mag, 1), j in axes(mag, 2), k in 1:length(w)-1
        (mag[i, j, k] - 1) * (mag[i, j, k+1] - 1) <= 0 && push!(out, w[k+1])
    end
    out
end

# F255: phase ticks on multiples of 45°, 90° or 180° when that gives at most 9, else on multiples of
# 90° (360°, 450°, 900°, 1800° …) giving at most 8 (a delay's phase runs to thousands of degrees)
function phase_ticks(lo, hi)
    nt(st) = round(Int, ceil(hi / st - 1e-9) - floor(lo / st + 1e-9)) + 1
    tk(st) = collect(floor(lo / st + 1e-9) * st:st:ceil(hi / st - 1e-9) * st)
    for st in (45.0, 90.0, 180.0)
        nt(st) <= 9 && return tk(st)
    end
    q = (hi - lo) / 7 / 90
    e = 10.0^floor(log10(q))
    f = q / e
    st = 90 * e * (f <= 1 ? 1 : f <= 2 ? 2 : f <= 4 ? 4 : f <= 5 ? 5 : 10)
    while nt(st) > 8
        st *= 2
    end
    tk(st)
end

# F255: integer-decade labels (10⁻², 10⁰, …, every k decades for at most 8 labels) with minor ticks
# at 2…9 × 10ᵏ, or at the unlabelled decades; `nothing` (Makie's ticks) below two decades
function decade_ticks(w1, w2)
    a, b = ceil(Int, log10(w1) - 1e-9), floor(Int, log10(w2) + 1e-9)
    b - a >= 1 || return nothing
    k = max(1, ceil(Int, (b - a + 1) / 8))
    major = [d for d in a:b if mod(d, k) == 0]
    labels = [Makie.LaTeXString("\$10^{$d}\$") for d in major]
    lo, hi = floor(Int, log10(w1)), ceil(Int, log10(w2))
    minor = k == 1 ? [m * 10.0^d for d in lo:hi for m in 2:9] : exp10.(setdiff(lo:hi, major))
    (exp10.(major), labels), minor
end

const LBL_W = L"\omega\;\mathrm{[rad/s]}"
const LBL_MAG = L"|G(j\omega)|\;\mathrm{[dB]}"
const LBL_PHASE = L"\angle G(j\omega)\;[{}^{\circ}]"
const LBL_MAG_L = L"|L(j\omega)|\;\mathrm{[dB]}"
const LBL_PHASE_L = L"\angle L(j\omega)\;[{}^{\circ}]"

# F184: the phase starts at −90°·k for k integrators (ControlSystems' `adjust_phase_start`, MATLAB's
# bode): 1/s³ is drawn at −270°, not +90°
function adjust_phase_start!(ph, s)
    r = delay_free(s)
    ControlSystemsBase.isrational(r) || return ph
    k = ControlSystemsBase.integrator_excess(r)
    k == 0 && return ph
    for i in axes(ph, 1), j in axes(ph, 2)
        nineties = round(Int, ph[i, j, 1] / 90)
        ph[i, j, :] .+= ((90 * (-k - nineties)) ÷ 360) * 360
    end
    ph
end

# linear interpolation of v(w) at x on a log ω axis
function interp_log(w, v, x)
    k = searchsortedlast(w, x)
    k <= 0 && return v[1]
    k >= length(w) && return v[end]
    a = (log(x) - log(w[k])) / (log(w[k+1]) - log(w[k]))
    v[k] + a * (v[k+1] - v[k])
end

# the odd multiple of 180° nearest φ
nearest_odd180(φ) = 360 * round((φ + 180) / 360) - 180

function bode_figure(sys_, w; labels, margins::Bool, title)
    el = entries(sys_)
    sl = [e.sys for e in el]
    w = w === nothing ? wgrid(sl) : collect(float.(w))
    fig = Figure()
    axm = Axis(fig[1, 1]; xscale = log10, ylabel = margins ? LBL_MAG_L : LBL_MAG, xticklabelsvisible = false, title = title)
    axp = Axis(fig[2, 1]; xscale = log10, ylabel = margins ? LBL_PHASE_L : LBL_PHASE, xlabel = LBL_W)
    linkxaxes!(axm, axp)
    dt = decade_ticks(extrema(w)...)
    if dt !== nothing
        for ax in (axm, axp)
            ax.xticks = dt[1]
            ax.xminorticks = dt[2]
            ax.xminorticksvisible = true
        end
    end
    k = 0
    phases = Float64[]
    phase_of = nothing
    for (q, e) in enumerate(el)
        mag, ph, _ = bode(e.sys, w)
        adjust_phase_start!(ph, e.sys)
        phase_of = vec(ph[1, 1, :])
        for i in axes(mag, 1), j in axes(mag, 2)
            k += 1
            lab = (labels === nothing ? (length(el) > 1 ? "G$q" : "G") : labels[q]) * ionames(e, i, j)
            lines!(axm, w, 20 .* log10.(mag[i, j, :]); color = color_of(k), linestyle = style_of(k), label = lab)
            lines!(axp, w, ph[i, j, :]; color = color_of(k), linestyle = style_of(k), label = lab)
            append!(phases, filter(isfinite, ph[i, j, :]))
        end
    end
    k > 1 && axislegend(axm; position = :lb)
    if margins
        length(sl) == 1 && issiso_(sl[1]) || error("marginplot: one SISO loop gain L(s)")
        s = sl[1]
        m = margin(s)
        wgm, gm, wpm, pm = m.wgm[1], m.gm[1], m.wpm[1], m.pm[1]
        gmdb = 20 * log10(gm)
        # F254: a pole or zero far above the crossover is usually finite-difference residue
        if isfinite(wpm) && wpm > 0 && !isdiscrete(s)
            r = delay_free(s)
            far = filter(x -> isfinite(abs(x)) && abs(x) > 1e6 * wpm, vcat(poles(r), tzeros(r)))
            isempty(far) || @warn "marginplot: L(s) has a pole or zero at $(round(maximum(abs, far); sigdigits = 3)) rad/s, more than 10⁶ × ωgc = $(round(wpm; sigdigits = 3)) rad/s; the margins may be wrong. A linearised plant: use tf(lin), not tf(ss(lin))."
        end
        # F184: a GM above 200 dB, or at π/Ts from a zero at z = −1 (Tustin), is MATLAB's Inf
        tustin_zero = isdiscrete(s) && isfinite(wgm) && isapprox(wgm, π / s.Ts; rtol = 1e-3) &&
                      any(z -> abs(z + 1) < 1e-6, tzeros(s))
        gm_inf = !isfinite(gm) || !isfinite(wgm) || gmdb > 200 || tustin_zero
        hlines!(axm, [0.0]; color = :gray, linestyle = :dot, linewidth = 1)
        refs = Float64[]
        # F184: the −180° reference is the odd multiple of 180° nearest the curve, at ωpc and at ωgc
        if !gm_inf
            r = nearest_odd180(interp_log(w, phase_of, wgm))
            push!(refs, r)
            vlines!(axm, [wgm]; color = :gray, linewidth = 0.75)
            vlines!(axp, [wgm]; color = :gray, linewidth = 0.75)
            lines!(axm, [wgm, wgm], [-gmdb, 0.0]; color = color_of(2), linewidth = 2.5)
        end
        if isfinite(wpm) && isfinite(pm)
            r = nearest_odd180(interp_log(w, phase_of, wpm) - pm)
            push!(refs, r)
            vlines!(axm, [wpm]; color = :gray, linewidth = 0.75)
            vlines!(axp, [wpm]; color = :gray, linewidth = 0.75)
            lines!(axp, [wpm, wpm], [r, r + pm]; color = color_of(2), linewidth = 2.5)
        end
        isempty(refs) && push!(refs, nearest_odd180(phase_of[end]))
        unique!(refs)
        hlines!(axp, refs; color = :gray, linestyle = :dot, linewidth = 1)
        append!(phases, refs)
        f(x) = isfinite(x) ? string(round(x; sigdigits = 3)) : "∞"
        gmtext = gm_inf ? "GM = ∞" : "GM = $(f(gmdb)) dB (at $(f(wgm)) rad/s)"
        axm.title = (title == "" ? "" : title * "   ") * "$gmtext,  PM = $(f(pm))° (at $(f(wpm)) rad/s)"
    end
    # phase ticks on multiples of 45° or 90°, as MATLAB's bode, over the curves and the references
    if !isempty(phases)
        axp.yticks = phase_ticks(extrema(phases)...)
    end
    fig
end

const BodeArg = Union{Sys, AbstractVector{<:Sys}}

"""
    bodeplot(G[, w]; labels = nothing, title = "") -> Figure

**KinetusLab's Makie method** (with GLMakie or CairoMakie loaded). Bode diagram (MATLAB `bode`):
|G(jω)| in dB and ∠G(jω) in degrees against ω [rad/s] on a log axis. `G` is a ControlSystems
system (a delay `G*delay(τ)` too), a KinetusLab `LinearModel` (its input and output names label
the curves), or a vector of them (overlaid). The phase starts at −90°·k for k integrators, as
MATLAB draws it. `w` [rad/s] overrides the default grid, which is two decades either side of the
poles and zeros, refined around lightly damped poles (ζ < 0.05).

This method replaces ControlSystemsBase's Plots recipe while KinetusLab and Makie are loaded
(`using Plots` alone, without Makie, gives the Plots version).

Keywords: `labels` (one per system), `title`. Not supported: the Plots recipe's `hz`, `balance`,
`adjust_phase_start` (always on), `plotphase`.
"""
ControlSystemsBase.bodeplot(G::BodeArg, w = nothing; labels = nothing, title = "") = bode_figure(G, w; labels, margins = false, title)

"""
    marginplot(L[, w]; title = "") -> Figure

**KinetusLab's Makie method.** Bode diagram of the loop gain L(s) (|L(jω)|, ∠L(jω)) with the gain
and phase margins marked and written in the title (MATLAB `margin(L)`). The −180° reference is
drawn at the odd multiple of 180° next to the curve (an open-loop unstable loop's phase may sit
near +180°), and the PM bar rises from it. A GM above 200 dB (or from a Tustin zero at ω = π/Ts)
is printed as ∞. `L` may carry a delay.

This method replaces ControlSystemsBase's Plots recipe while KinetusLab and Makie are loaded
(`using Plots` alone, without Makie, gives the Plots version).

Keywords: `title`. Not supported: the Plots recipe's `hz`, `balance`, `adjust_phase_start`.
"""
ControlSystemsBase.marginplot(L::Sys, w = nothing; title = "") = bode_figure(L, w; labels = nothing, margins = true, title)

# F183: equal axis scales only when the data are roughly square; else the plot fills the figure
function fit_aspect!(ax, xs, ys)
    x = filter(isfinite, xs)
    y = filter(isfinite, ys)
    (isempty(x) || isempty(y)) && return
    xs_, ys_ = max(-(reverse(extrema(x))...), 1e-9), max(-(reverse(extrema(y))...), 1e-9)
    1 / 3 <= xs_ / ys_ <= 3 && (ax.aspect = DataAspect())
end

# the bottom corner farther from the origin (the legend stays clear of the interesting part)
legend_corner(xs) = (x = filter(isfinite, xs); isempty(x) ? :rb : (0.0 - minimum(x) > maximum(x) - 0.0 ? :lb : :rb))

ticks_() = Makie.WilkinsonTicks(5; k_min = 3, k_max = 6)

"""
    nyquistplot(L[, w]; title = "", rmax = 10) -> Figure

**KinetusLab's Makie method.** Nyquist diagram of L(jω) for ω ≥ 0 (solid) and its mirror ω ≤ 0
(dashed), with the critical point −1 marked; parts with |L| > `rmax` are cut so the region around
−1 stays readable. `L` may carry a delay. Equal axis scales are used only when the curve is
roughly as wide as it is tall.

This method replaces ControlSystemsBase's Plots recipe while KinetusLab and Makie are loaded
(`using Plots` alone, without Makie, gives the Plots version).

Keywords: `title`, `rmax`. Not supported: the Plots recipe's `unit_circle`, `hz`, `balance`.
"""
function ControlSystemsBase.nyquistplot(L::Sys, w = nothing; title = "", rmax = 10.0)
    e = entries(L)[1]
    s = e.sys
    w = w === nothing ? wgrid([s]) : collect(float.(w))
    re, im, _ = nyquist(s, w)
    fig = Figure()
    ax = Axis(fig[1, 1]; xlabel = L"\mathrm{Re}\,L(j\omega)", ylabel = L"\mathrm{Im}\,L(j\omega)", title,
              xticks = ticks_(), yticks = ticks_())
    k = 0
    X, Y = Float64[-1.0, 0.0], Float64[0.0]
    for i in axes(re, 1), j in axes(re, 2)
        k += 1
        x, y = re[i, j, :], im[i, j, :]
        cut = @. sqrt(x^2 + y^2) > rmax
        x, y = ifelse.(cut, NaN, x), ifelse.(cut, NaN, y)
        lines!(ax, x, y; color = color_of(k), label = "ω > 0" * ionames(e, i, j))
        lines!(ax, x, -y; color = color_of(k), linestyle = :dash, label = "ω < 0")
        append!(X, x); append!(Y, y); append!(Y, -y)
    end
    hlines!(ax, [0.0]; color = :gray, linewidth = 0.5)
    vlines!(ax, [0.0]; color = :gray, linewidth = 0.5)
    scatter!(ax, [-1.0], [0.0]; marker = :cross, markersize = 14, color = :red, label = "−1")
    fit_aspect!(ax, X, Y)
    axislegend(ax; position = legend_corner(X))
    fig
end

"""
    rlocusplot(L[, K]; title = "") -> Figure

**KinetusLab's Makie method.** Root locus of 1 + K·L(s) = 0 for K ≥ 0 (MATLAB `rlocus`): one
colour per branch, × open-loop poles, ○ zeros. Equal axis scales are used only when the locus is
roughly as wide as it is tall.

This method replaces ControlSystemsBase's Plots recipe while KinetusLab and Makie are loaded
(`using Plots` alone, without Makie, gives the Plots version).

Keywords: `title`. `K` is a vector of gains or the largest gain.
"""
function ControlSystemsBase.rlocusplot(L::Sys, K = nothing; title = "")
    s = lti(L)
    res = K === nothing ? rlocus(s) : rlocus(s, K)
    R = res.roots
    fig = Figure()
    ax = Axis(fig[1, 1]; xlabel = L"\mathrm{Re}\,s", ylabel = L"\mathrm{Im}\,s", title,
              xticks = ticks_(), yticks = ticks_())
    for c in axes(R, 2)
        lines!(ax, real.(R[:, c]), imag.(R[:, c]); color = color_of(c), linestyle = style_of(c))
    end
    hlines!(ax, [0.0]; color = :gray, linewidth = 0.5)
    vlines!(ax, [0.0]; color = :gray, linewidth = 0.5)
    p, z = poles(s), tzeros(s)
    scatter!(ax, real.(p), imag.(p); marker = :xcross, markersize = 12, color = :black, label = "open-loop poles")
    isempty(z) || scatter!(ax, real.(z), imag.(z); marker = :circle, markersize = 12, color = :transparent,
                           strokecolor = :black, strokewidth = 1.5, label = "zeros")
    X, Y = vcat(vec(real.(R)), real.(p), real.(z), 0.0), vcat(vec(imag.(R)), imag.(p), imag.(z))
    fit_aspect!(ax, X, Y)
    axislegend(ax; position = legend_corner(X))
    fig
end

"""
    pzmap(G; title = "") -> Figure

**KinetusLab's Makie method.** Poles (×) and zeros (○) of G (MATLAB `pzmap`); the unit circle for a
discrete system. Equal axis scales only when the points are roughly as wide as they are tall.

This method replaces ControlSystemsBase's Plots recipe while KinetusLab and Makie are loaded
(`using Plots` alone, without Makie, gives the Plots version).

Keywords: `title`.
"""
# (ControlSystemsBase has its own pzmap(::LTISystem) for Plots: these are more specific)
ControlSystemsBase.pzmap(G::ControlSystemsBase.TransferFunction; title = "") = pz_figure(G; title)
ControlSystemsBase.pzmap(G::ControlSystemsBase.AbstractStateSpace; title = "") = pz_figure(G; title)
ControlSystemsBase.pzmap(G::KinetusLab.LinearModel; title = "") = pz_figure(G; title)

# WP43 (F281): the Plots-only plots have no Makie version here: a clear error, not Plots' recipe
for f in (:nicholsplot, :sigmaplot)
    isdefined(ControlSystemsBase, f) || continue
    @eval function ControlSystemsBase.$f(::Union{Sys, AbstractVector{<:Sys}}, args...; kwargs...)
        throw(ArgumentError(string($(string(f)), " is not available in KinetusLab's Makie figures; use bodeplot / marginplot")))
    end
end

function pz_figure(G; title = "")
    s = lti(G)
    fig = Figure()
    ax = Axis(fig[1, 1]; xlabel = isdiscrete(s) ? L"\mathrm{Re}\,z" : L"\mathrm{Re}\,s",
              ylabel = isdiscrete(s) ? L"\mathrm{Im}\,z" : L"\mathrm{Im}\,s", title, xticks = ticks_(), yticks = ticks_())
    hlines!(ax, [0.0]; color = :gray, linewidth = 0.5)
    vlines!(ax, [0.0]; color = :gray, linewidth = 0.5)
    p, z = poles(s), tzeros(s)
    X, Y = vcat(real.(p), real.(z), 0.0), vcat(imag.(p), imag.(z), 0.0)
    if isdiscrete(s)
        θ = range(0, 2π; length = 361)
        lines!(ax, cos.(θ), sin.(θ); color = :gray, linestyle = :dot)
        append!(X, [-1.0, 1.0]); append!(Y, [-1.0, 1.0])
    end
    scatter!(ax, real.(p), imag.(p); marker = :xcross, markersize = 12, color = color_of(1), label = "poles")
    isempty(z) || scatter!(ax, real.(z), imag.(z); marker = :circle, markersize = 12, color = :transparent,
                           strokecolor = color_of(2), strokewidth = 1.5, label = "zeros")
    fit_aspect!(ax, X, Y)
    axislegend(ax; position = legend_corner(X))
    fig
end

function time_figure(kind, G, T; title, labels)
    el = entries(G)
    for e in el
        e.sys isa DelayLtiSystem &&
            throw(ArgumentError("$(kind)plot: this system has a time delay, and its time response needs an ODE " *
                                "solver package. Approximate the delay first: $(kind)plot(pade(G, 3)) (a 3rd-order Padé), " *
                                "or simulate the delay in the app."))
    end
    fig = Figure()
    e1 = el[1]
    s1 = e1.sys
    ny = ControlSystemsBase.noutputs(s1)
    ylab(i) = ny == 1 ? (named(e1) ? out_names(e1)[1] : L"y") : "y$(i) $(out_names(e1)[i])"
    axs = [Axis(fig[i, 1]; ylabel = ylab(i), xlabel = i == ny ? L"t\;\mathrm{[s]}" : "",
                xticklabelsvisible = i == ny, title = i == 1 ? title : "")
           for i in 1:ny]
    k = 0
    tmax = 0.0
    for (q, e) in enumerate(el)
        s = e.sys
        r = T === nothing ? step(s) : step(s, T)
        y = kind === :step ? r.y : impulse_on(s, r.t)
        tmax = max(tmax, r.t[end])
        for j in axes(y, 3)
            k += 1
            for i in 1:min(ny, size(y, 1))
                lab = (labels === nothing ? (length(el) > 1 ? "G$q" : "G") : labels[q]) *
                      (size(y, 3) > 1 || named(e) ? " (from $(in_names(e)[j]))" : "")
                if isdiscrete(s)
                    # F182: y[k] is held over [kTs, (k+1)Ts), as MATLAB draws it
                    stairs!(axs[i], r.t, y[i, :, j]; step = :post, color = color_of(k), linestyle = style_of(k), label = lab)
                else
                    lines!(axs[i], r.t, y[i, :, j]; color = color_of(k), linestyle = style_of(k), label = lab)
                end
            end
        end
    end
    for ax in axs
        xlims!(ax, 0, tmax)
    end
    length(axs) > 1 && linkxaxes!(axs...)
    k > 1 && axislegend(axs[1]; position = :rb)
    fig
end

# The impulse response on the step response's time grid, exactly: y(t) = C e^{At} B for a continuous
# system (a Dirac in D is not drawn), y_0 = D, y_k = C A^{k-1} B for a discrete one. (ControlSystemsBase's
# `impulse` of a continuous system needs an ODE solver package.)
function impulse_on(s, t)
    sys = ss(s)
    A, B, C, D = sys.A, sys.B, sys.C, sys.D
    ny, nu, N = size(C, 1), size(B, 2), length(t)
    y = zeros(ny, N, nu)
    if isdiscrete(sys)
        y[:, 1, :] = D
        X = Matrix{Float64}(B)
        for k in 2:N
            y[:, k, :] = C * X
            X = A * X
        end
    else
        dt = N > 1 ? t[2] - t[1] : 0.0
        Ad = exp(A * dt)
        X = Matrix{Float64}(B)
        for k in 1:N
            y[:, k, :] = C * X
            X = Ad * X
        end
    end
    y
end

"""
    stepplot(G[, T]; labels = nothing, title = "") -> Figure

**KinetusLab's Makie method.** Step response of G over `T` seconds (MATLAB `step(G, T)`); one panel
per output. A discrete system is drawn as stairs, y[k] held over [kTs, (k+1)Ts). A `LinearModel`
keeps its signal names. A system with a delay gives an error that suggests `pade(G, 3)`.
"""
KinetusLab.stepplot(G::Union{Sys, AbstractVector{<:Sys}}, T = nothing; title = "", labels = nothing) = time_figure(:step, G, T; title, labels)

"""
    impulseplot(G[, T]; labels = nothing, title = "") -> Figure

**KinetusLab's Makie method.** Impulse response of G over `T` seconds (MATLAB `impulse(G, T)`),
computed exactly on the step response's time grid; a discrete system is drawn as stairs.
"""
KinetusLab.impulseplot(G::Union{Sys, AbstractVector{<:Sys}}, T = nothing; title = "", labels = nothing) = time_figure(:impulse, G, T; title, labels)

end
