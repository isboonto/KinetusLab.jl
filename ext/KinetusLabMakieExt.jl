# Loaded automatically when KinetusLab and Makie (GLMakie for windows, CairoMakie for PDF/SVG) are
# both loaded. Sets the LaTeX (Computer Modern) theme, and draws MuJoCo runs:
#   plot(res)                       outputs above, inputs below, t [s] from 0
#   plot([res1, res2]; labels)      overlaid runs: one colour per run, one line style per signal,
#                                   one panel per unit (units from simulate)
#   paper_theme(columns = 1)        theme_latexfonts() sized for a journal column
module KinetusLabMakieExt

using KinetusLab
using KinetusLab: SimResult, Lab
using Makie

# Okabe–Ito / Wong colours (colour-blind safe) and line styles that still differ in black and white
const COLORS = Makie.wong_colors()
const STYLES = [:solid, :dash, :dot, :dashdot]
color_of(k) = COLORS[mod1(k, length(COLORS))]
style_of(k) = STYLES[mod1(k, length(STYLES))]

function __init__()
    # the user's requirement: every figure in LaTeX fonts, matching the app's equations
    Makie.set_theme!(Makie.theme_latexfonts())
end

# `plot!(lab, t, v)` sends a signal to the app's Julia page (KinetusLab exports it as `lab_plot!`:
# exporting `plot!` would clash with Makie's)
Makie.plot!(l::Lab, t::AbstractVector, v::AbstractVector; kw...) = KinetusLab.lab_plot!(l, t, v; kw...)

function KinetusLab.paper_theme(; columns::Integer = 1, aspect::Real = 0.62, fontsize::Real = 9)
    columns in (1, 2) || error("paper_theme: columns must be 1 or 2")
    # Makie sizes are in units; CairoMakie writes a PDF/SVG at 0.75 pt per unit
    w_pt = columns == 1 ? 252.0 : 515.52        # 3.5 in, 7.16 in
    u = 1 / 0.75
    merge(Theme(size = (w_pt * u, w_pt * aspect * u), fontsize = fontsize * u, figure_padding = 4 * u,
                Axis = (xgridvisible = false, ygridvisible = false, spinewidth = 0.75, xtickwidth = 0.75,
                        ytickwidth = 0.75, titlesize = fontsize * u),
                Lines = (linewidth = 1.25 * u,),
                Legend = (framevisible = false, padding = (2, 2, 2, 2), labelsize = fontsize * u)),
          Makie.theme_latexfonts())
end

# a label in LaTeX by default (KinetusLab.texlabel): a LaTeXString when it has math, else plain text
tex(s::Makie.LaTeXString) = s
tex(s) = (t = KinetusLab.texlabel(String(s)); occursin('$', t) ? Makie.LaTeXString(t) : t)

# the text for a signal name: from `labels = Dict("Shoulder_q" => L"q_1")`, else the name in LaTeX
text_for(names, n) = get(names, n, tex(n))

# "θ [rad]" for one named series with a unit, else the panel's own name; a LaTeX label keeps its
# math and gets the unit as upright text
function ylabel_for(names, units, fallback, texd)
    length(names) == 1 || return fallback
    n = names[1]
    u = get(units, n, "")
    lab = text_for(texd, n)
    lab isa Makie.LaTeXString || return tex(isempty(u) ? String(lab) : "$lab [$u]")
    isempty(u) ? lab : Makie.LaTeXString(String(lab) * " [$u]")
end

Makie.plot(r::SimResult; kwargs...) = Makie.plot([r]; kwargs...)

"""
    plot(res::SimResult; kwargs...) -> Figure
    plot([res1, res2, …]; labels = ["run 1", …], kwargs...) -> Figure

A MuJoCo run against t [s] from 0: one panel per unit, outputs first (an output with a reference
in its own top panel), then the inputs. The units come from the run (`simulate` records them:
m, rad, m/s, rad/s, N, N·m, …), so x [m] and θ [rad] get two panels. One run: one colour per
signal. Several runs: one colour per run, one line style per signal (solid, dashed, dotted,
dash-dot), the same for every run. References are black and dashed.

Keywords: `outputs`, `inputs` (names to show; default all; `inputs = String[]` hides the inputs),
`units = Dict("theta" => "rad")` (overrides the run's units; `""` for none), `refs = ["theta" => r]`
(dashed references, one value per sample of the first run, drawn in their output's panel), `labels`
(the runs' names, a vector; or a `Dict` from signal names to the text shown on the axes and in the
legend, e.g. `Dict("Shoulder_q" => L"q_1")`), `names` (that `Dict`, when `labels` names the runs),
`legend = :inside` (top right of each panel), `:outside` (one legend for the figure, right of the
panels), `:top` (above each panel, in a row) or `false`, `title`.
"""
function Makie.plot(runs::AbstractVector{<:SimResult}; labels = nothing, names = Dict{String,Any}(),
                    outputs = nothing, inputs = nothing, units = Dict{String,String}(), refs = Pair[],
                    legend = :inside, title = "")
    isempty(runs) && error("plot: no runs")
    legend in (:inside, :outside, :top, false) || error("plot: legend must be :inside, :outside, :top or false")
    texd = labels isa AbstractDict ? merge(Dict{String,Any}(names), labels) : Dict{String,Any}(names)
    labels = labels isa AbstractVector ? labels : ["run $k" for k in eachindex(runs)]
    r1 = runs[1]
    outs = outputs === nothing ? r1.output_names : collect(String.(outputs))
    ins = inputs === nothing ? r1.input_names : collect(String.(inputs))
    many = length(runs) > 1
    # each signal's unit: the `units` keyword, else the run's own (simulate records them)
    unit = Dict{String,String}()
    for (names_, key) in ((r1.output_names, "output_units"), (r1.input_names, "input_units"))
        us = get(r1.info, key, String[])
        for (k, n) in enumerate(names_)
            k <= length(us) && (unit[n] = us[k])
        end
    end
    merge!(unit, Dict{String,String}(String(k) => String(v) for (k, v) in units))
    refnames = [String(first(p)) for p in refs]
    # panels: one per unit; an output with a reference gets its own panel, on top
    panels = Any[]
    for (sigs, which, fallback) in ((outs, :y, "outputs y"), (ins, :u, "inputs u"))
        groups = Pair{Tuple{Bool,String},Vector{String}}[]
        for n in sigs
            g = (!(which === :y && n in refnames), get(unit, n, ""))
            i = findfirst(x -> first(x) == g, groups)
            i === nothing ? push!(groups, g => [n]) : push!(last(groups[i]), n)
        end
        sort!(groups; by = x -> first(x)[1])   # stable: the controlled output first
        for ((_, u), ns) in groups
            push!(panels, (ns, which, isempty(u) ? fallback : "$fallback [$u]"))
        end
    end
    # one colour per series name (one run), or per run (several)
    allnames = vcat(outs, ins)
    fig = Figure()
    tmax = maximum(r -> r.t[end], runs)
    axes = Axis[]
    shared = Pair{Any,Any}[]   # label => line element, for legend = :outside
    for (p, (sigs, which, fallback)) in enumerate(panels)
        last_ = p == length(panels)
        ax = Axis(fig[p, 1]; ylabel = tex(ylabel_for(sigs, unit, fallback, texd)), xlabel = last_ ? tex("t [s]") : "",
                  xticklabelsvisible = last_, title = p == 1 ? tex(title) : "")
        push!(axes, ax)
        nleg = 0
        for (k, r) in enumerate(runs), (j, n) in enumerate(sigs)
            i = findfirst(==(n), which === :y ? r.output_names : r.input_names)
            i === nothing && error("plot: run $k has no $(which === :y ? "output" : "input") '$n' " *
                                   "(it has: $(join(which === :y ? r.output_names : r.input_names, ", ")))")
            v = which === :y ? r.y[:, i] : r.u[:, i]
            si = findfirst(==(n), allnames)
            c, st = many ? (color_of(k), style_of(si)) : (color_of(si), :solid)
            nt = text_for(texd, n)
            lab = many ? (length(sigs) > 1 || length(panels) > 1 ? (nt isa Makie.LaTeXString ?
                                               Makie.LaTeXString("$(labels[k]) · " * String(nt)) : "$(labels[k]) · $nt") :
                          labels[k]) : nt
            lines!(ax, r.t, v; color = c, linestyle = st, label = lab)
            push!(shared, lab => LineElement(color = c, linestyle = st))
            nleg += 1
        end
        if which === :y
            for (n, v) in refs
                n = String(n)
                # in its output's panel (the first output panel when the name is not an output)
                (n in sigs || (p == 1 && !(n in outs))) || continue
                length(v) == length(r1.t) || error("plot: reference '$n' has $(length(v)) values for $(length(r1.t)) samples")
                lab = "$n (reference)"
                lines!(ax, r1.t, v; color = :black, linestyle = :dash, linewidth = 1, label = lab)
                push!(shared, lab => LineElement(color = :black, linestyle = :dash, linewidth = 1))
                nleg += 1
            end
        end
        xlims!(ax, 0, tmax)
        if legend === :inside
            (nleg > 1 && nleg <= 8) && axislegend(ax; position = :rt)
        elseif legend === :top && nleg >= 1
            Legend(fig[p, 1, Top()], ax; orientation = :horizontal, framevisible = false, tellwidth = false,
                   padding = (0, 0, 2, 2))
        end
    end
    # one legend for the whole figure, each entry once
    if legend === :outside && !isempty(shared)
        seen = Set{String}()
        keep = filter(x -> !(string(first(x)) in seen) && (push!(seen, string(first(x))); true), shared)
        Legend(fig[1:length(panels), 2], last.(keep), first.(keep); framevisible = false)
    end
    length(axes) > 1 && linkxaxes!(axes...)
    fig
end

end
