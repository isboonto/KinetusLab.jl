# Saving a run as CSV, with a commented header that says how it was made.

csv_name(s) = occursin(r"[,\"\n]", s) ? "\"" * replace(s, "\"" => "\"\"") * "\"" : s
# shortest round-trip digits, Inf/NaN as the app writes them (one format on both sides)
fmt_num(x) = fmt_value(x)

# whether the applied force differs from the command anywhere (then it gets its own columns)
applied_differs(r::SimResult) = !isempty(r.ua) && size(r.ua) == size(r.u) &&
    any(k -> abs(r.ua[k] - r.u[k]) > 1e-9 * max(1.0, abs(r.u[k])), eachindex(r.u))

# the "# …" lines (without "# ")
function csv_header(r::SimResult)
    i = r.info
    ver = try string(pkgversion(@__MODULE__)) catch; "?" end
    l1 = "KinetusLab.jl $ver (MuJoCo $(try mujoco_version() catch; "?" end))"
    if !isempty(i)
        sha = get(i, "sha1", "")
        l1 *= " · model $(get(i, "model", "?"))" * (isempty(sha) ? "" : " (sha1 $sha)") *
              " · h = $(fmt_num(get(i, "h", NaN))) s · Ts = $(fmt_num(get(i, "Ts", NaN))) s" *
              " · integrator $(get(i, "integrator", "?")) · record every step · $(get(i, "date", ""))"
    end
    lines = [l1]
    # F193: what makes the run reproducible, beyond the file
    for c in get(i, "changes", String[])
        push!(lines, "changed: " * c)
    end
    haskey(i, "net change") && push!(lines, "net change: " * i["net change"])
    haskey(i, "origin") && push!(lines, "model saved from: " * i["origin"])
    haskey(i, "controller") && push!(lines, "controller: " * i["controller"] *
                                            (haskey(i, "disturbance") ? " · input disturbance: " * i["disturbance"] : ""))
    haskey(i, "note") && push!(lines, "note: " * replace(i["note"], '\n' => ' '))
    extra = String[]
    haskey(i, "noise") && push!(extra, "noise σ = " * join(fmt_num.(i["noise"]), " "))
    haskey(i, "rng") && push!(extra, "rng: " * i["rng"])
    get(i, "output_disturbance", false) === true && push!(extra, "output disturbance added to the measured outputs")
    haskey(i, "delay") && push!(extra, "controller delay $(i["delay"]) call(s)")
    isempty(extra) || push!(lines, join(extra, " · "))
    haskey(i, "qpos0") && push!(lines, "initial state: qpos = $(fmt_value(i["qpos0"])) · qvel = $(fmt_value(i["qvel0"]))")
    push!(lines, "columns: t [s], the outputs y (true values), the inputs u (the commands, after ctrlrange)" *
                 (applied_differs(r) ? ", the forces applied (… applied: after forcerange)" : "") *
                 (isempty(r.ym) ? "" : ", the measured outputs (… measured)"))
    lines
end

"""
    write_csv(res::SimResult, path; meta = true) -> path
    write_csv(path, res::SimResult; meta = true) -> path

Both argument orders work (the second is the order of `CSV.write(path, table)` and `writedlm`). Save a run as comma-separated values: one row per sample with the columns `t`, the outputs, the
inputs, the applied forces (when a force limit made them differ from the commands: "… (applied)")
and (when the run had noise) the measured outputs, numbers with the shortest digits that read back
exactly. With `meta = true` the file starts with `#` lines saying how it was made (package and
MuJoCo version, model with the SHA-1 of the MJCF it was loaded from, h, Ts, integrator, date in
UTC; then a `changed:` line per parameter change, the note, noise and its seed, delay, the
initial state and a `columns:` line), in the same format as the app's Export CSV. Read it back
with `readdlm(path, ','; header = true, comments = true)` (`using DelimitedFiles`), pandas
`read_csv(path, comment = '#')` or MATLAB `readtable(path, 'CommentStyle', '#')`.
"""
function write_csv end

# the decimals that write h exactly (0.001 → 3, 0.0005 → 4); nothing for an unknown h
function time_digits(h)
    h isa Real && isfinite(h) && h > 0 || return nothing
    for d in 0:12
        isapprox(round(h; digits = d), h; rtol = 1e-12) && return d
    end
    nothing
end

function write_csv(r::SimResult, path::AbstractString; meta::Bool = true)
    app = applied_differs(r)
    names = vcat("t", r.output_names, r.input_names, app ? r.input_names .* " (applied)" : String[],
                 isempty(r.ym) ? String[] : r.output_names .* " (measured)")
    # F278: times as k·h, written with h's digits ("0.009", not "0.009000000000000001")
    d = time_digits(get(r.info, "h", NaN))
    tfmt(t) = d === nothing ? fmt_num(t) : (tr = round(t; digits = d); abs(tr - t) <= 1e-6 * exp10(-d) * 10 ? fmt_num(tr) : fmt_num(t))
    open(path, "w") do io
        meta && foreach(l -> println(io, "# ", l), csv_header(r))
        println(io, join(csv_name.(names), ','))
        for k in eachindex(r.t)
            print(io, tfmt(r.t[k]))
            for v in r.y[k, :]; print(io, ',', fmt_num(v)); end
            for v in r.u[k, :]; print(io, ',', fmt_num(v)); end
            app && for v in r.ua[k, :]; print(io, ',', fmt_num(v)); end
            isempty(r.ym) || for v in r.ym[k, :]; print(io, ',', fmt_num(v)); end
            println(io)
        end
    end
    path
end

# the order of CSV.write(path, table) and writedlm(path, x); the same file
write_csv(path::AbstractString, r::SimResult; meta::Bool = true) = write_csv(r, path; meta)
