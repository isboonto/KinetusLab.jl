# LaTeX labels for figures: titles, axis labels and legends are LaTeX by default (the same rule as
# KinetusLab's exported figures and generated scripts, plotfig.rs `tex_label`).

const TEX_GREEK = ("alpha", "beta", "gamma", "delta", "epsilon", "zeta", "eta", "theta", "iota", "kappa", "lambda",
                   "mu", "nu", "xi", "pi", "rho", "sigma", "tau", "upsilon", "phi", "chi", "psi", "omega", "varphi",
                   "Gamma", "Delta", "Theta", "Lambda", "Xi", "Pi", "Sigma", "Phi", "Psi", "Omega")
const TEX_TAGS = ("ref", "des", "max", "min", "d", "dot", "ss", "0")

# a variable: one letter (x, F, θ) or a Greek name, then digits (x1, q12)
function tex_var(w::AbstractString)
    m = match(r"^(\D+)(\d*)$", w)
    m === nothing && return nothing
    head, digits = m.captures
    sym = length(head) == 1 && isletter(head[1]) ? String(head) : head in TEX_GREEK ? "\\" * head : nothing
    sym === nothing && return nothing
    isempty(digits) ? sym : "$(sym)_{$(digits)}"
end

# a subscript tag after a word: upper case or digits (MPC, 2), a known tag (ref, max), or, as the
# last part only, a short lower-case word (Error_tube: 2 to 4 letters); a longer word (position,
# steering) or an inner one (Off_path_MPC) stays a word
tex_tag(s, last) = !isempty(s) && (all(c -> isuppercase(c) || isdigit(c), s) || s in TEX_TAGS ||
                                   (last && 2 <= length(s) <= 4 && all(c -> 'a' <= c <= 'z', s)))

function tex_word(w::AbstractString)
    segs = filter(!isempty, split(w, '_'))
    isempty(segs) && return String(w)
    base, rest = segs[1], segs[2:end]
    v = tex_var(base)
    if v !== nothing
        isempty(rest) && return "\$$v\$"
        sym, sub = occursin("_{", v) ? (split(v, "_{")[1], [rstrip(split(v, "_{")[2], '}')]) : (v, String[])
        sub = vcat(String.(sub), [all(isdigit, r) ? String(r) : "\\mathrm{$r}" for r in rest])
        return "\$$(sym)_{$(join(sub, ","))}\$"
    end
    ntag = 0
    for (k, r) in enumerate(reverse(rest))
        tex_tag(r, k == 1) || break
        ntag += 1
    end
    mid, tags = rest[1:end-ntag], rest[end-ntag+1:end]
    out = String(base)
    for m in mid
        mv = tex_var(m)
        out *= " " * (mv === nothing ? m : "\$$mv\$")
    end
    isempty(tags) || (out *= "\$_{\\mathrm{$(join(tags, ","))}}\$")
    out
end

"""
    texlabel(s) -> String

A plain label as LaTeX, the text outside `\$…\$` upright: `"Error_MPC [m]"` → `"Error\$_{\\mathrm{MPC}}\$ [m]"`,
`"y_tube"` → `"\$y_{\\mathrm{tube}}\$"`, `"theta1"` → `"\$\\theta_{1}\$"`, `"t [s]"` → `"\$t\$ [s]"`,
`"Lane_position"` → `"Lane position"`. A label with `\$` in it is returned as it is. KinetusLab's figures
(`plot(res)`, the generated scripts, the Scopes' exports) use it for every title, axis label and legend;
in Makie, `LaTeXString(texlabel(s))` draws it (plain text needs no LaTeXString).
"""
function texlabel(s::AbstractString)
    (isempty(s) || occursin('$', s)) && return String(s)
    m = match(r"^(.*)( \[[^\]]*\])$", s)
    name, unit = m === nothing ? (s, "") : (m.captures[1], m.captures[2])
    join(tex_word.(split(name, ' ')), " ") * unit
end
