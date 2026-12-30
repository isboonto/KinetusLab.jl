# Frequency response from a simulated (or measured) run: the ratio of the output's and the input's
# Fourier coefficients, over whole periods of a periodic excitation (multisine, PRBS) or over one
# record of a transient one (chirp).

"""
    FRF

Result of [`frf`](@ref): `f` (Hz), `G` (complex gain at `f`), `mag_db`, `phase_deg` (unwrapped),
and the `input` / `output` names. The property `r.w` is `2π f` (rad/s), for ControlSystemsBase's
`bode(sys, r.w)`. `method` is `:periodic` (`periods`
whole periods in `window`) or `:record` (one record, `window`, rectangular; `periods` = 0).
"""
struct FRF
    f::Vector{Float64}
    G::Vector{ComplexF64}
    input::String
    output::String
    periods::Int
    window::Tuple{Float64, Float64}
    method::Symbol
end
FRF(f, G, input, output, periods, window) = FRF(f, G, input, output, periods, window, :periodic)

function Base.getproperty(r::FRF, s::Symbol)
    s === :mag_db && return 20 .* log10.(abs.(getfield(r, :G)))
    s === :phase_deg && return unwrap_deg(rad2deg.(angle.(getfield(r, :G))))
    s === :w && return 2π .* getfield(r, :f)
    getfield(r, s)
end
Base.propertynames(::FRF) = (:f, :G, :mag_db, :phase_deg, :w, :input, :output, :periods, :window, :method)
function Base.show(io::IO, r::FRF)
    # both units: H.f is in Hz, bode(G, w) and the app take ω in rad/s
    lo, hi = minimum(r.f), maximum(r.f)
    print(io, "FRF($(r.output) / $(r.input), $(length(r.f)) frequencies $(round(lo, sigdigits = 3))…",
          "$(round(hi, sigdigits = 3)) Hz (ω = $(round(2π * lo, sigdigits = 3))…$(round(2π * hi, sigdigits = 3)) rad/s), ")
    if r.method === :record
        print(io, "one record t = $(round(r.window[1], sigdigits = 6))…$(round(r.window[2], sigdigits = 6)) s, rectangular window, ",
              "resolution $(round(1 / (r.window[2] - r.window[1]), sigdigits = 3)) Hz)")
    else
        print(io, "$(r.periods) period(s) in t = $(round(r.window[1], sigdigits = 6))…$(round(r.window[2], sigdigits = 6)) s)")
    end
    n = count(isnan, r.G)
    n > 0 && print(io, "; $n not excited (NaN)")
end

function unwrap_deg(p)
    # (a frequency that was not excited is NaN: the next one follows the last that was)
    q, before = copy(p), NaN
    for k in eachindex(q)
        isfinite(q[k]) || continue
        isfinite(before) && (q[k] -= 360 * round((q[k] - before) / 360))
        before = q[k]
    end
    q
end

column(r::SimResult, x::Integer, which) = which === :y ? r.y[:, x] : r.u[:, x]
function column(r::SimResult, x::AbstractString, which)
    names = which === :y ? r.output_names : r.input_names
    k = findfirst(==(x), names)
    k === nothing && error("frf: no $(which === :y ? "output" : "input") named '$x'; they are: $(join(names, ", "))")
    column(r, k, which)
end
colname(r::SimResult, x::Integer, which) = (which === :y ? r.output_names : r.input_names)[x]
colname(r::SimResult, x::AbstractString, which) = String(x)

# F279: the force the actuator applied (after its force limit), not the command
function applied_column(r::SimResult, x)
    isempty(r.ua) && error("frf: this run has no applied forces (res.ua is empty: the model's actuators have " *
                           "states of their own); use the commanded input")
    k = x isa Integer ? x : findfirst(==(String(x)), r.input_names)
    k === nothing && error("frf: no input named '$x'; they are: $(join(r.input_names, ", "))")
    r.ua[:, k]
end

is_periodic(::Excitation) = false
is_periodic(::Multisine) = true
is_periodic(::PRBS) = true

"""
    frf(res::SimResult; input = 1, output = 1, freqs, method = …, period = …, periods = nothing,
        settle = …, measured = false, applied = false) -> FRF
    frf(res::SimResult; w, …) -> FRF

Frequency response `G(f) = Y(f)/U(f)` from a run. **Units:** `freqs` is in **Hz** (cycles per
second), and so is the result's `G.f`; `G.w` gives the same frequencies in **rad/s** (`2π f`), the
unit of ControlSystemsBase (`bode(sys, G.w)`) and of the app. To give rad/s instead, pass
`w = …` (a vector in rad/s) in place of `freqs`: `frf(r; w = [1.0, 2.0])` is
`frf(r; freqs = [1.0, 2.0] ./ 2π)`. `freqs = 2π .* (…)` would be wrong: `freqs` is always Hz. `input`/`output` are a name or a number;
`measured = true` uses the noisy outputs `res.ym`; `applied = true` (or `input = :applied`, the
first input) divides by the force the actuator applied (`res.ua`, after its force limit) instead
of the command, so a clipped command does not bend the response. Warnings say when the result is
not the plant's response: frequencies where the output barely moves (below 1e-3 of the band's
median: stuck, e.g. Coulomb friction), an input that does not repeat with the period (the
periodic method then leaks) or does not excite a frequency, and a chirp whose sweep runs past the
end of the run (its unexcited bins are `NaN`). Two methods:

- `method = :periodic` (the default for a [`multisine`](@ref) or a [`prbs`](@ref)): both signals
  are Fourier-analysed at `freqs` (Hz) over a whole number of periods, so there is no leakage.
  `freqs` can be the excitation itself (its [`excited_freqs`](@ref) and [`period`](@ref) are
  used). The first `settle` seconds (default one period) are left out so the transient has died
  away; `periods` takes only the last that many periods.
- `method = :record` (the default for a [`chirp`](@ref), which is not periodic): one DFT ratio over
  the whole run after `settle` (default 0: the run must start at rest), with a rectangular window
  over the record. The chirp is zero after its sweep, so the rest of the record is its zero
  padding; let the output ring down before the run ends (a warning says when it has not). The
  frequencies are the DFT bins k/T_record inside the chirp's band [f0, f1], or `freqs` if it is a
  vector.

A signal that is neither periodic nor a chirp gives an `ArgumentError`.

```julia
u = multisine((1:40) .* 0.05; amplitude = 0.2)
r = simulate(p, u; T = 4 * period(u))
G = frf(r; freqs = u)                      # G.f, G.mag_db, G.phase_deg

c = chirp(; f0 = 0.1, f1 = 5, T = 20)
r = simulate(p, c; T = 30)                 # the sweep, then 10 s of ring-down
G = frf(r; freqs = c)                      # one record, the bins between 0.1 and 5 Hz
```
"""
function frf(res::SimResult; input = 1, output = 1, freqs = nothing, w = nothing,
             method::Union{Symbol, Nothing} = nothing,
             period::Union{Real, Nothing} = nothing, periods::Union{Integer, Nothing} = nothing,
             settle::Union{Real, Nothing} = nothing, measured::Bool = false, applied::Bool = false)
    if w !== nothing
        freqs === nothing || throw(ArgumentError("frf: give freqs (Hz) or w (rad/s), not both"))
        w isa Union{Real, AbstractVector{<:Real}} ||
            throw(ArgumentError("frf: w must be a number or a vector of frequencies in rad/s (an excitation goes in freqs)"))
        freqs = collect(Float64, w isa Real ? [w] : w) ./ 2π
    end
    freqs === nothing && throw(ArgumentError("frf: give the frequencies: freqs = the excitation or a vector in Hz, " *
                                             "or w = a vector in rad/s"))
    input === :applied && (applied = true; input = 1)
    method === nothing && (method = freqs isa Excitation && !is_periodic(freqs) ? :record : :periodic)
    method in (:periodic, :record) || throw(ArgumentError("frf: method must be :periodic or :record, not :$method"))
    if method === :periodic && freqs isa Excitation && !is_periodic(freqs)
        throw(ArgumentError("frf: a $(nameof(typeof(freqs))) is not periodic, so it has no whole periods to " *
                            "analyse. Use method = :record (the default for a chirp), or excite with " *
                            "multisine(…) or prbs(…)."))
    end
    method === :record && freqs isa Excitation && !(freqs isa Chirp) && !is_periodic(freqs) &&
        throw(ArgumentError("frf: no frequency band is known for a $(nameof(typeof(freqs))): pass freqs = a vector [Hz]"))
    t = res.t
    length(t) >= 3 || error("frf: the run is too short")
    dt = (t[end] - t[1]) / (length(t) - 1)
    y = column(res, output, :y)
    if measured
        isempty(res.ym) && error("frf: this run has no measured outputs (simulate without noise or output_disturbance)")
        k = output isa Integer ? output : findfirst(==(output), res.output_names)
        y = res.ym[:, k]
    end
    u = applied ? applied_column(res, input) : column(res, input, :u)
    if haskey(res.info, "coulomb friction")
        @warn "frf: the model has Coulomb friction (frictionloss up to $(res.info["coulomb friction"])): the response " *
              "depends on the amplitude, and where the force stays below the friction the output sticks (friction?) " *
              "or creeps. Compare with a run without it: with_params(m; dof_frictionloss = \"<joint>\" => 0)."
    end
    iname = colname(res, input, :u) * (applied ? " (applied)" : "")
    method === :record && return frf_record(iname, colname(res, output, :y), freqs, t, dt, y, u,
                                            settle === nothing ? 0.0 : Float64(settle))
    if freqs isa Excitation
        period === nothing && (period = KinetusLab.period(freqs))
        freqs = excited_freqs(freqs)
    end
    f = collect(Float64, freqs)
    P = period === nothing ? common_period(f) : Float64(period)
    np = round(Int, P / dt)
    isapprox(np * dt, P; rtol = 1e-6) || error("frf: the period $P s is not a whole number of samples (dt = $dt s)")
    settle = settle === nothing ? P : Float64(settle)
    avail = floor(Int, (t[end] - t[1] - settle) / P + 1e-9)
    avail >= 1 || error("frf: the run has no whole period after the settle time $settle s " *
                        "(T = $(t[end] - t[1]) s, period $P s): simulate for at least $(settle + P) s")
    n = periods === nothing ? avail : Int(periods)
    1 <= n <= avail || error("frf: asked for $n periods; the run has $avail after the settle time")
    N = n * np
    i1 = length(t) - N                   # samples i1 … end-1 cover [t_end - nP, t_end): n whole periods
    idx = i1:(length(t) - 1)
    # F279: the periodic method needs an input that repeats with P (over the window and the period
    # before it, when the run has one)
    lo = max(1, i1 - np)
    tol = 1e-6 * max(maximum(abs, u[lo:end]), 1e-300)
    if any(i -> abs(u[i+np] - u[i]) > tol, lo:(length(t) - 1 - np))
        @warn "frf: the input does not repeat with the period $P s, so the periodic method leaks. Excite with " *
              "multisine(…) or prbs(…) (pass it as freqs), or use a chirp with method = :record."
    end
    Y, U = dft(f, t, idx, y), dft(f, t, idx, u)
    G = frf_checks(f, Y, U, u[idx])
    FRF(f, G, iname, colname(res, output, :y), n, (t[idx[1]], t[end]), :periodic)
end

dft(f, t, idx, x) = map(fk -> sum(x[idx] .* cis.(-2π * fk .* t[idx])), f)

# F279: Y/U, with warnings for frequencies the input does not excite (NaN) and for a stuck output
function frf_checks(f, Y, U, u)
    G = Y ./ U
    scale = length(u) * max(maximum(abs, u .- sum(u) / length(u)), 1e-300)
    quiet = abs.(U) .< 1e-6 * scale
    if any(quiet)
        G[quiet] .= NaN
        @warn "frf: the input does not excite $(count(quiet)) of the $(length(f)) frequencies " *
              "($(fmt_band(f[quiet]))): G is NaN there. Excite them (multisine, prbs, chirp)."
    end
    ok = .!isnan.(G)
    if count(ok) >= 3
        a = abs.(Y[ok])
        med = sort(a)[(length(a) + 1) ÷ 2]
        stuck = falses(length(f))
        stuck[ok] .= a .< 1e-3 * med
        any(stuck) && @warn "frf: at $(count(stuck)) of the $(length(f)) frequencies ($(fmt_band(f[stuck]))) the output " *
                            "barely moves (below 1e-3 of the band's median): stuck (friction?). Those points are " *
                            "not the plant's linear response; excite harder, or with frf(…; applied = true) " *
                            "when a force limit clips the command."
    end
    G
end
fmt_band(f) = isempty(f) ? "" : "$(round(minimum(f), sigdigits = 3))…$(round(maximum(f), sigdigits = 3)) Hz"

# F189: one record, rectangular window, the DFT bins inside the chirp's band (or the given freqs)
function frf_record(iname, oname, freqs, t, dt, y, u, settle)
    i0 = findfirst(>=(t[1] + settle - dt / 2), t)
    idx = i0:length(t)
    N = length(idx)
    N >= 8 || error("frf: the record after the settle time $settle s is too short")
    Trec = N * dt
    unexcited = nothing
    if freqs isa Chirp
        f0, f1 = minmax(freqs.f0, freqs.f1)
        f = [k / Trec for k in ceil(Int, f0 * Trec - 1e-9):floor(Int, f1 * Trec + 1e-9)]
        isempty(f) && error("frf: the record ($Trec s) is too short to resolve the band $f0…$f1 Hz")
        if freqs.T > t[end] - t[1] + dt / 2
            # F279 (DY L1): the bins the sweep never reached are NaN, not numbers
            fr = instantaneous_frequency(freqs, t[end] - t[1])
            unexcited = freqs.f1 >= freqs.f0 ? f .> fr : f .< fr
            @warn "frf: the chirp's sweep ($(freqs.T) s) runs past the end of the run ($(t[end] - t[1]) s): the band " *
                  "$(freqs.f1 >= freqs.f0 ? "above" : "below") $(round(fr, sigdigits = 3)) Hz is not excited; " *
                  "its $(count(unexcited)) bins are NaN"
        end
    elseif freqs isa Excitation
        f = excited_freqs(freqs)
    else
        f = collect(Float64, freqs)
    end
    ny = maximum(abs, y[idx])
    tail = idx[max(1, N - max(1, N ÷ 20)):end]
    if ny > 0 && maximum(abs, y[tail] .- y[idx[end]]) + abs(y[idx[end]] - y[idx[1]]) > 0.01 * ny
        @warn "frf: the output has not died away at the end of the record (it still moves in the last 5 %, or " *
              "ends away from where it started): the record method leaks. Simulate longer after the sweep."
    end
    if unexcited !== nothing
        keep = .!unexcited
        G = fill(complex(NaN, NaN), length(f))
        G[keep] = frf_checks(f[keep], dft(f[keep], t, idx, y), dft(f[keep], t, idx, u), u[idx])
    else
        G = frf_checks(f, dft(f, t, idx, y), dft(f, t, idx, u), u[idx])
    end
    FRF(f, G, iname, oname, 0, (t[idx[1]], t[end]), :record)
end
