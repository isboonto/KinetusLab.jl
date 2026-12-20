# Build the KinetusLab.jl manual: docs/KinetusLab.jl-manual.html (one self-contained file) and,
# with Microsoft Edge installed, docs/KinetusLab.jl-manual.pdf.
#
#   julia --project=examples docs/make.jl            (from the package folder; MUJOCO_LIB as usual)
#   julia --project=examples docs/make.jl --no-pdf
#
# The chapters are docs/src/NN_*.md. Every code block in them is run while the manual is built, so an
# example that no longer works stops the build:
#   ```julia          run and shown
#   ```julia-out      run and shown, followed by what it printed and the value of its last line
#   ```julia-norun    shown only (it needs the KinetusLab app, a window, …)
#   ```text           shown only
#   ```eq             a centred equation (plain Unicode)
# Inside a run block, a line ending in `#hide` runs but is not shown (checks such as
# `@assert … #hide`), and `#figure name Caption text` saves the block's `fig` as a figure.
# A chapter that contains the line `{{REFERENCE}}` gets the function reference, built from the
# docstrings of every exported name (grouped as in REFERENCE below: a missing export stops the build),
# and of the documented names that are not exported (QUALIFIED), shown as `KinetusLab.name`.

using KinetusLab, LinearAlgebra, Markdown, Logging, Base64, Printf, REPL
import ControlSystemsBase, CairoMakie
CairoMakie.activate!()

const DOCS = @__DIR__
const PKG = normpath(joinpath(DOCS, ".."))
const OUT = joinpath(DOCS, "KinetusLab.jl-manual.html")
const PDF = joinpath(DOCS, "KinetusLab.jl-manual.pdf")
const FIGS = joinpath(DOCS, "figures")      # the figures as PNG too (for slides and handouts)
mkpath(FIGS)

# ------------------------------------------------------------------------------------------------
# the function reference: section title => names (a vector = one entry for several names)
const REFERENCE = [
    "Models" => [:load_model, :load_model_string, :save_model, :Model, :joint_names, :joint_types,
                 :actuator_names, :sensor_names, :body_names, :sensor_layout, :ctrl_range, :state_labels,
                 :integrator, :set_timestep!, :set_option!],
    "Model parameters" => [:set_param!, :with_params],
    "Plants" => [:Plant, :input_labels, :output_labels, :input_units, :output_units, :read_outputs, :write_inputs!],
    "Simulation" => [:simulate, :SimResult, :step_input, :write_csv],
    "Linear models" => [:linearize, :LinearModel],
    "Controllers" => [:PID, :StateFeedback, :DiscreteController, :Decentralized, :BlockController,
                      :sample_time, :reset_controller!, :probes, :reference_signals, :tf_rk4!],
    "References from the app" => [:reference, :references, :set_reference!],
    "Signals and identification" => [:multisine, :prbs, :chirp, :period, :excited_freqs,
                                     :instantaneous_frequency, :crest_factor, :frf, :FRF],
    "Plots" => [:stepplot, :impulseplot, :paper_theme, :texlabel],
    "The KinetusLab app" => [:connect_lab, :Lab, :lab_model, :lab_models, :lab_models_dir, :lab_design,
                             :lab_linearize, :lab_controller, :load_controller, :lab_exe, :show_model!, :show!, :animate!, :frame!,
                             :lab_plot!, :status!, :lab_timing, :set_sample_time!, :viewer],
    "MuJoCo data (low level)" => [:Data, :reset!, :step!, :forward!, :set_state!,
                                  [:set_qpos!, :set_qvel!, :set_act!, :set_ctrl!],
                                  :sim_time, :qpos, :qvel, :act, :ctrl, :qacc, :sensordata, :sensor,
                                  :field, :field_ptr, :fieldnames_mj],
    "The MuJoCo library" => [:load_library!, :mujoco_version, :library_path],
]

# documented, but not exported since 1.0 (U2): generic names that clash with other packages
const QUALIFIED = Set([:Model, :Data, :step!, :reset!, :field, :sensor])
refname(n::Symbol) = n in QUALIFIED ? "KinetusLab.$n" : string(n)

# `KinetusLab.step!` and `step!` link to the same entry
anchor(n) = "ref-" * replace(replace(string(n), r"^KinetusLab\." => ""), "!" => "_bang")

function check_reference()
    listed = Set{Symbol}()
    for (_, ns) in REFERENCE, n in ns
        n isa Symbol ? push!(listed, n) : union!(listed, n)
    end
    exported = Set(filter(n -> n !== :KinetusLab, names(KinetusLab)))
    leaked = intersect(exported, QUALIFIED)
    isempty(leaked) || error("exported again, but listed as not exported (QUALIFIED): ", join(sort(collect(leaked)), ", "))
    exported = union(exported, QUALIFIED)
    missing_ = setdiff(exported, listed)
    isempty(missing_) || error("exported but not in the manual's reference: ", join(sort(collect(missing_)), ", "))
    extra = setdiff(listed, exported)
    isempty(extra) || error("in the reference but not exported: ", join(sort(collect(extra)), ", "))
end

docmd(n::Symbol) = Docs.doc(Docs.Binding(KinetusLab, n))
function reference_html()
    io = IOBuffer()
    for (k, (title, ns)) in enumerate(REFERENCE)
        print(io, "<h2 id=\"refsec-$k\">", esc(title), "</h2>\n")
        for n in ns
            group = n isa Symbol ? [n] : n
            txt = string(docmd(group[1]))
            startswith(txt, "No documentation") && error("$(group[1]) has no docstring")
            print(io, "<div class=\"docentry\">")
            for g in group
                print(io, "<span id=\"", anchor(g), "\"></span>")
            end
            print(io, "<h3 class=\"docname\">", join(("<code>" * esc(refname(g)) * "</code>" for g in group), ", "), "</h3>\n")
            # the audit numbers in the docstrings ("(F195)") mean nothing to a reader of the manual
            h = replace(markdown_html(docmd(group[1])), r" ?\(F\d+(, F\d+)*\)" => "")
            print(io, h, "</div>\n")
        end
    end
    String(take!(io))
end

# ------------------------------------------------------------------------------------------------
# HTML helpers

esc(s) = replace(string(s), "&" => "&amp;", "<" => "&lt;", ">" => "&gt;", "\"" => "&quot;")

# docstrings and text: Julia's Markdown to HTML; code blocks in it are highlighted; [`f`](@ref) → link
function markdown_html(md)
    h = Markdown.html(md)
    h = replace(h, r"<a href=\"@ref\"><code>([^<]+)</code></a>" => s -> begin
        name = match(r"<code>([^<]+)</code>", s)[1]
        "<a href=\"#$(anchor(unescape(name)))\"><code>$name</code></a>"
    end)
    h = replace(h, r"<pre><code class=\"language-julia\">(.*?)</code></pre>"s =>
                s -> "<pre class=\"code\"><code>" * highlight(unescape(match(r"<code[^>]*>(.*)</code>"s, s)[1])) * "</code></pre>")
    replace(h, r"<pre><code>(.*?)</code></pre>"s => s -> "<pre class=\"code\"><code>" *
                highlight(unescape(match(r"<code[^>]*>(.*)</code>"s, s)[1])) * "</code></pre>")
end
unescape(s) = replace(replace(s, r"&#(\d+);" => m -> string(Char(parse(Int, m[3:end-1])))),
                      "&lt;" => "<", "&gt;" => ">", "&quot;" => "\"", "&amp;" => "&")

const KEYWORDS = Set(split("function end if else elseif for while in return using import begin let do struct mutable const true false nothing try catch finally module macro quote break continue global local abstract type"))
# a small Julia highlighter: comments, strings, keywords, numbers
function highlight(code::AbstractString)
    io = IOBuffer()
    s = collect(code)
    i = 1
    n = length(s)
    word = Char[]
    flush_word() = (w = String(word); empty!(word);
        print(io, w in KEYWORDS ? "<span class=\"kw\">$w</span>" :
                  occursin(r"^[0-9][0-9_.eE+-]*$", w) ? "<span class=\"nb\">$w</span>" : esc(w)))
    while i <= n
        c = s[i]
        if c == '#'
            flush_word(); j = something(findnext(==('\n'), s, i), n + 1)
            print(io, "<span class=\"com\">", esc(String(s[i:j-1])), "</span>"); i = j
        elseif c == '"'
            flush_word()
            triple = i + 2 <= n && s[i+1] == '"' && s[i+2] == '"'
            j = i + (triple ? 3 : 1)
            while j <= n
                if s[j] == '\\'
                    j += 2; continue
                end
                if triple ? (j + 2 <= n && s[j] == '"' && s[j+1] == '"' && s[j+2] == '"') : s[j] == '"'
                    j += triple ? 3 : 1; break
                end
                j += 1
            end
            print(io, "<span class=\"str\">", esc(String(s[i:min(j-1, n)])), "</span>"); i = j
        elseif isletter(c) || isdigit(c) || c == '_' || c == '!' && !isempty(word) || c == '.' && !isempty(word) && all(isdigit, word)
            push!(word, c); i += 1
        else
            flush_word(); print(io, esc(string(c))); i += 1
        end
    end
    flush_word()
    String(take!(io))
end

inline(s) = begin   # headings: `code`, **bold**
    h = esc(s)
    h = replace(h, r"`([^`]+)`" => s"<code>\1</code>")
    replace(h, r"\*\*([^*]+)\*\*" => s"<strong>\1</strong>")
end

slug(s) = lowercase(replace(replace(s, r"`|\*" => ""), r"[^A-Za-z0-9]+" => "-")) |> x -> strip(x, '-')

# ------------------------------------------------------------------------------------------------
# running the examples

struct Block
    lang::String
    lines::Vector{String}
    line::Int
end

function capture(f)
    path, io = mktemp()
    val = nothing
    try
        logger = ConsoleLogger(io, Logging.Warn; meta_formatter = (level, _mod, _group, _id, _file, _line) ->
            (level >= Logging.Error ? :red : :yellow, string(level == Logging.Warn ? "Warning" : string(level)), ""))
        redirect_stdout(io) do
            redirect_stderr(io) do
                val = with_logger(f, logger)
            end
        end
    finally
        close(io)
    end
    out = read(path, String)
    rm(path; force = true)
    val, out
end

function run_block(mod::Module, b::Block, chapter)
    code = join(b.lines, "\n")
    src = replace(code, r"#figure .*" => "")
    val, out = try
        capture(() -> Base.include_string(mod, src, "$(chapter):$(b.line)"))
    catch e
        e isa LoadError && (e = e.error)
        error("example in $(chapter), line $(b.line), failed:\n$code\n\n", sprint(showerror, e))
    end
    if occursin("ERROR", out) || occursin(r"Error:", out)
        error("example in $(chapter), line $(b.line) printed an error:\n$out")
    end
    val, out
end

shown(lines) = filter(l -> !endswith(rstrip(l), "#hide") && !startswith(lstrip(l), "#figure "), lines)

function figure_html(mod, b::Block, chapter, nfig)
    for l in b.lines
        m = match(r"^\s*#figure\s+(\S+)\s+(.*)$", l)
        m === nothing && continue
        fig = Base.invokelatest(getproperty, mod, :fig)
        png = joinpath(FIGS, m[1] * ".png")
        CairoMakie.save(png, fig; px_per_unit = 2)
        nfig[] += 1
        data = base64encode(read(png))
        return "<figure><img src=\"data:image/png;base64,$data\" alt=\"$(esc(m[2]))\">" *
               "<figcaption><strong>Figure $(nfig[]).</strong> $(inline(m[2]))</figcaption></figure>\n"
    end
    ""
end

function value_text(val, code)
    (val === nothing || endswith(rstrip(code), ";")) && return ""
    sprint(show, MIME"text/plain"(), val; context = (:limit => true, :displaysize => (20, 100)))
end

# ------------------------------------------------------------------------------------------------
# one chapter: markdown with fenced blocks → HTML

function chapter_html(path, number, toc, nfig)
    lines = readlines(path)
    name = basename(path)
    mod = Module(Symbol("Chapter", number))
    Core.eval(mod, :(using KinetusLab, LinearAlgebra))
    io = IOBuffer()
    text = String[]
    sec = [0, 0]
    function flush_text()
        isempty(text) && return
        print(io, markdown_html(Markdown.parse(join(text, "\n"))))
        empty!(text)
    end
    cd(PKG) do
        i = 1
        while i <= length(lines)
            l = lines[i]
            m = match(r"^(#{1,3}) (.*)$", l)
            if m !== nothing
                flush_text()
                level = length(m[1])
                title = m[2]
                if level == 1
                    id = "ch$number"
                    num = title == "Function reference" || number == 0 ? "" : "$number "
                    print(io, "<h1 id=\"$id\">", num == "" ? "" : "<span class=\"num\">$number</span> ", inline(title), "</h1>\n")
                    push!(toc, (1, id, (num == "" ? "" : num) * title))
                elseif level == 2
                    sec[1] += 1; sec[2] = 0
                    id = "s$number-$(sec[1])"
                    print(io, "<h2 id=\"$id\"><span class=\"num\">$number.$(sec[1])</span> ", inline(title), "</h2>\n")
                    push!(toc, (2, id, "$number.$(sec[1]) $title"))
                else
                    sec[2] += 1
                    print(io, "<h3 id=\"s$number-$(sec[1])-$(sec[2])\">", inline(title), "</h3>\n")
                end
                i += 1
            elseif strip(l) == "{{REFERENCE}}"
                flush_text()
                check_reference()
                print(io, reference_html())
                for (k, (title, _)) in enumerate(REFERENCE)
                    push!(toc, (2, "refsec-$k", title))
                end
                i += 1
            elseif startswith(l, "```")
                flush_text()
                lang = strip(l[4:end])
                j = i + 1
                body = String[]
                while j <= length(lines) && !startswith(lines[j], "```")
                    push!(body, lines[j]); j += 1
                end
                j > length(lines) && error("$name, line $i: code block not closed")
                b = Block(lang, body, i)
                if lang in ("julia", "julia-out")
                    val, out = run_block(mod, b, name)
                    isempty(shown(body)) || print(io, "<pre class=\"code\"><code>", highlight(join(shown(body), "\n")), "</code></pre>\n")
                    if lang == "julia-out"
                        txt = rstrip(out * value_text(val, join(shown(body), "\n")))
                        isempty(txt) || print(io, "<pre class=\"output\"><code>", esc(txt), "</code></pre>\n")
                    end
                    print(io, figure_html(mod, b, name, nfig))
                elseif lang == "julia-norun"
                    print(io, "<pre class=\"code norun\"><code>", highlight(join(body, "\n")), "</code></pre>\n")
                elseif lang == "eq"
                    print(io, "<div class=\"eq\">", join((inline(x) for x in body), "<br>"), "</div>\n")
                else
                    print(io, "<pre class=\"text\"><code>", esc(join(body, "\n")), "</code></pre>\n")
                end
                i = j + 1
            else
                push!(text, l); i += 1
            end
        end
        flush_text()
    end
    String(take!(io))
end

# ------------------------------------------------------------------------------------------------

const CSS = raw"""
:root { --ink: #1d2330; --muted: #5b6475; --rule: #d8dde6; --accent: #1F5FC4; --code-bg: #f5f7fa;
        --out-bg: #fbfbf6; --kw: #8a2bbf; --str: #1f7a3a; --com: #6b7280; --num: #b45309; }
* { box-sizing: border-box; }
body { margin: 0; color: var(--ink); font: 16px/1.6 "Segoe UI", system-ui, sans-serif; }
nav#toc { position: fixed; top: 0; left: 0; bottom: 0; width: 290px; overflow-y: auto; padding: 18px 16px 40px;
          background: #f3f6fb; border-right: 1px solid var(--rule); font-size: 14px; }
nav#toc .title { font-weight: 700; font-size: 18px; color: var(--accent); margin-bottom: 4px; }
nav#toc .sub { color: var(--muted); font-size: 12.5px; margin-bottom: 14px; }
nav#toc a { display: block; color: var(--ink); text-decoration: none; padding: 2px 4px; border-radius: 4px; }
nav#toc a:hover { background: #e2e9f5; }
nav#toc a.l1 { font-weight: 600; margin-top: 8px; }
nav#toc a.l2 { padding-left: 18px; color: var(--muted); font-size: 13px; }
main { margin-left: 290px; padding: 24px 48px 80px; max-width: 1060px; }
h1 { font-size: 30px; color: var(--accent); border-bottom: 2px solid var(--accent); padding-bottom: 6px; margin-top: 56px; }
h1 .num, h2 .num { color: var(--muted); font-weight: 600; margin-right: 6px; }
h2 { font-size: 22px; margin-top: 36px; border-bottom: 1px solid var(--rule); padding-bottom: 3px; }
h3 { font-size: 18px; margin-top: 26px; }
h3.docname { font-size: 17px; margin: 0 0 6px; color: var(--accent); }
.docentry { border-left: 3px solid var(--accent); padding: 4px 0 2px 14px; margin: 18px 0 26px; }
code { font-family: Consolas, "Cascadia Mono", monospace; font-size: 0.92em; background: var(--code-bg);
       padding: 1px 4px; border-radius: 3px; }
pre { padding: 10px 14px; border-radius: 6px; overflow-x: auto; line-height: 1.45; font-size: 14px; }
pre code { background: none; padding: 0; font-size: 1em; }
pre.code { background: var(--code-bg); border: 1px solid var(--rule); }
pre.code.norun { border-style: dashed; }
pre.output { background: var(--out-bg); border: 1px solid #e6e2c8; border-left: 4px solid #c9b458; margin-top: -6px; }
pre.text { background: #fff; border: 1px solid var(--rule); }
.kw { color: var(--kw); font-weight: 600; } .str { color: var(--str); } .com { color: var(--com); }
.nb { color: var(--num); }
.eq { text-align: center; font: italic 18px/1.7 "Cambria Math", Cambria, "Times New Roman", serif; margin: 14px 0; }
.eq code { font-style: normal; }
table { border-collapse: collapse; margin: 14px 0; font-size: 14.5px; }
th, td { border: 1px solid var(--rule); padding: 5px 9px; vertical-align: top; text-align: left; }
th { background: #eef2f8; }
figure { margin: 18px 0; text-align: center; }
figure img { max-width: 100%; border: 1px solid var(--rule); border-radius: 4px; }
figcaption { color: var(--muted); font-size: 14px; margin-top: 6px; }
.admonition { border-left: 4px solid var(--accent); background: #f2f6fd; padding: 8px 14px; margin: 14px 0; border-radius: 4px; }
.admonition.warning { border-color: #d97706; background: #fdf6ec; }
.admonition.tip { border-color: #15803d; background: #effaf2; }
.admonition-title { font-weight: 700; margin: 0 0 4px; }
.cover { margin-top: 30px; }
.cover .big { font-size: 40px; font-weight: 700; color: var(--accent); }
.cover .meta { color: var(--muted); }
@media print {
  nav#toc { display: none; }
  main { margin: 0; padding: 0; max-width: none; }
  body { font-size: 10.5pt; }
  h1 { break-before: page; margin-top: 0; }
  h1#ch0 { break-before: avoid; }
  figure, .admonition, tr { break-inside: avoid; }
  h2, h3 { break-after: avoid; }
  pre { font-size: 8.8pt; white-space: pre-wrap; }
  .printtoc { break-before: page; }
  .printtoc a { color: var(--ink); text-decoration: none; }
  a { color: var(--accent); text-decoration: none; }
  @page { size: A4; margin: 16mm 15mm 16mm 15mm; }
}
@media screen { .printtoc { display: none; } }
@media screen and (max-width: 900px) {
  nav#toc { position: static; width: auto; max-height: 40vh; border-right: none; border-bottom: 1px solid var(--rule); }
  main { margin-left: 0; padding: 16px 18px 60px; }
}
.printtoc .l1 { font-weight: 600; margin-top: 6px; } .printtoc .l2 { padding-left: 18px; font-size: 10pt; }
"""

function build(; pdf = true)
    files = sort(filter(f -> occursin(r"^\d\d_.*\.md$", f), readdir(joinpath(DOCS, "src"))))
    toc = Tuple{Int, String, String}[]
    nfig = Ref(0)
    body = IOBuffer()
    for (k, f) in enumerate(files)
        number = parse(Int, f[1:2])
        t0 = time()
        print(body, chapter_html(joinpath(DOCS, "src", f), number, toc, nfig))
        @printf("  %-34s %5.1f s\n", f, time() - t0)
    end
    ver = pkgversion(KinetusLab)
    date = Libc.strftime("%Y-%m-%d", time())
    navs = join(("<a class=\"l$l\" href=\"#$id\">$(inline(t))</a>" for (l, id, t) in toc if l <= 2), "\n")
    printtoc = join(("<div class=\"l$l\"><a href=\"#$id\">$(inline(t))</a></div>" for (l, id, t) in toc if l == 1 ||
                     (l == 2 && !startswith(id, "refsec"))), "\n")
    html = """
    <!DOCTYPE html>
    <html lang="en"><head><meta charset="utf-8">
    <meta name="viewport" content="width=device-width, initial-scale=1">
    <title>KinetusLab.jl manual</title>
    <style>$CSS</style></head>
    <body>
    <nav id="toc"><div class="title">KinetusLab.jl</div><div class="sub">Manual · version $ver · MuJoCo $(mujoco_version())</div>
    $navs
    </nav>
    <main>
    <div class="cover"><div class="big">KinetusLab.jl manual</div>
    <div class="meta">Julia package version $ver · MuJoCo $(mujoco_version()) · Julia $(VERSION) · built $date</div>
    <div class="meta">by Sudchai Boonto · text and examples CC BY 4.0, code MIT</div></div>
    <div class="printtoc"><h2>Contents</h2>$printtoc</div>
    $(String(take!(body)))
    </main></body></html>
    """
    write(OUT, html)
    println("wrote ", OUT, " (", round(filesize(OUT) / 1e6; digits = 1), " MB, ", nfig[], " figures)")
    pdf && make_pdf()
end

function make_pdf()
    edge = filter(isfile, [joinpath(get(ENV, "ProgramFiles(x86)", ""), "Microsoft", "Edge", "Application", "msedge.exe"),
                           joinpath(get(ENV, "ProgramFiles", ""), "Microsoft", "Edge", "Application", "msedge.exe")])
    if isempty(edge)
        @warn "Microsoft Edge not found: no PDF (open the HTML file and print it to PDF instead)"
        return
    end
    profile = mktempdir()   # a profile of its own, so the user's Edge is not touched
    url = "file:///" * replace(OUT, "\\" => "/")
    run(`$(edge[1]) --headless=new --disable-gpu --no-pdf-header-footer --user-data-dir=$profile --print-to-pdf=$PDF $url`)
    isfile(PDF) ? println("wrote ", PDF, " (", round(filesize(PDF) / 1e6; digits = 1), " MB)") : @warn "Edge wrote no PDF"
end

build(; pdf = !("--no-pdf" in ARGS))
