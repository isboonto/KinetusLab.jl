# Excitation signals for identification: chirp, PRBS and multisine. Each is callable as `s(t)` and,
# as an open-loop controller, `s(t, y)`, so `simulate(p, prbs(10; Ts = 0.02); T = 30)` works.

abstract type Excitation end
(s::Excitation)(t, y) = s(t)
sample_time(::Excitation) = nothing

# ---- chirp -------------------------------------------------------------------------------

"""
    Chirp

A swept sine made by [`chirp`](@ref).
"""
struct Chirp <: Excitation
    f0::Float64
    f1::Float64
    T::Float64
    amplitude::Float64
    kind::Symbol
end

"""
    chirp(; f0, f1, T, amplitude = 1.0, kind = :log) -> Chirp

A sine sweep from `f0` to `f1` Hz over `T` seconds: `amplitude·sin(φ(t))`, zero after `T`.
`kind = :log` (exponential: equal time per decade, MATLAB's `'logarithmic'`) or `:lin`.
`instantaneous_frequency(c, t)` is `φ'(t)/2π`.
"""
function chirp(; f0::Real, f1::Real, T::Real, amplitude::Real = 1.0, kind::Symbol = :log)
    kind in (:log, :lin) || throw(ArgumentError("kind must be :log or :lin"))
    f0 > 0 && f1 > 0 && T > 0 || throw(ArgumentError("f0, f1 and T must be positive"))
    kind === :log && f0 == f1 && (kind = :lin)
    Chirp(f0, f1, T, amplitude, kind)
end

"Phase φ(t) of a chirp (rad)."
function phase(c::Chirp, t::Real)
    t = clamp(t, 0.0, c.T)
    if c.kind === :lin
        2π * (c.f0 * t + (c.f1 - c.f0) * t^2 / (2c.T))
    else
        k = c.f1 / c.f0
        2π * c.f0 * c.T / log(k) * (k^(t / c.T) - 1)
    end
end

"Instantaneous frequency (Hz) of a chirp at time `t`."
instantaneous_frequency(c::Chirp, t::Real) =
    c.kind === :lin ? c.f0 + (c.f1 - c.f0) * clamp(t, 0, c.T) / c.T : c.f0 * (c.f1 / c.f0)^(clamp(t, 0, c.T) / c.T)

(c::Chirp)(t::Real) = 0 <= t <= c.T ? c.amplitude * sin(phase(c, t)) : 0.0

Base.show(io::IO, c::Chirp) = print(io, "chirp($(c.f0) → $(c.f1) Hz over $(c.T) s, $(c.kind), amplitude $(c.amplitude))")

# ---- PRBS --------------------------------------------------------------------------------

# feedback taps of maximum-length Fibonacci LFSRs (Xilinx XAPP052), bits numbered 1..n
const LFSR_TAPS = Dict(2 => (2, 1), 3 => (3, 2), 4 => (4, 3), 5 => (5, 3), 6 => (6, 5), 7 => (7, 6),
                       8 => (8, 6, 5, 4), 9 => (9, 5), 10 => (10, 7), 11 => (11, 9), 12 => (12, 6, 4, 1),
                       13 => (13, 4, 3, 1), 14 => (14, 5, 3, 1), 15 => (15, 14), 16 => (16, 15, 13, 4),
                       17 => (17, 14), 18 => (18, 11), 19 => (19, 6, 2, 1), 20 => (20, 17))

"""
    PRBS

A pseudo-random binary sequence made by [`prbs`](@ref); `p.seq` is one period of ±1 values.
"""
struct PRBS <: Excitation
    seq::Vector{Int8}
    Ts::Float64
    amplitude::Float64
    offset::Float64
end

"""
    prbs(nbits; Ts, amplitude = 1.0, offset = 0.0, seed = 1) -> PRBS

A maximum-length pseudo-random binary sequence (`nbits` = 2…20): it switches between
`offset ± amplitude`, holding each bit for `Ts` seconds, and repeats every `(2^nbits - 1)·Ts`
seconds ([`period`](@ref)). One period has `2^(nbits-1)` high and `2^(nbits-1) - 1` low bits, and its
spectrum is flat up to about `0.4/Ts` Hz. `seed` picks the starting state (a shifted copy of the
same sequence). Choose `Ts` near the time step of interest, a few times the controller's.
"""
function prbs(nbits::Integer; Ts::Real, amplitude::Real = 1.0, offset::Real = 0.0, seed::Integer = 1)
    haskey(LFSR_TAPS, nbits) || throw(ArgumentError("prbs: nbits must be 2…20"))
    Ts > 0 || throw(ArgumentError("prbs: Ts must be positive"))
    n = nbits
    N = 2^n - 1
    st = mod(seed - 1, N) + 1                     # a non-zero n-bit state
    s = [Bool((st >> (k - 1)) & 1) for k in 1:n]
    taps = LFSR_TAPS[n]
    seq = Vector{Int8}(undef, N)
    for i in 1:N
        seq[i] = s[n] ? 1 : -1
        b = false
        for tp in taps
            b ⊻= s[tp]
        end
        s = [b; s[1:n-1]]
    end
    PRBS(seq, Ts, amplitude, offset)
end

function (p::PRBS)(t::Real)
    t < 0 && return p.offset
    k = mod(floor(Int, t / p.Ts + 1e-9), length(p.seq))
    p.offset + p.amplitude * p.seq[k+1]
end

Base.show(io::IO, p::PRBS) =
    print(io, "prbs($(round(Int, log2(length(p.seq) + 1))) bits, Ts = $(p.Ts) s, period $(period(p)) s, amplitude $(p.amplitude))")

# ---- multisine -----------------------------------------------------------------------------

"""
    Multisine

A sum of sines made by [`multisine`](@ref).
"""
struct Multisine <: Excitation
    freqs::Vector{Float64}
    amplitude::Vector{Float64}
    phases::Vector{Float64}
    offset::Float64
end

"""
    multisine(freqs; amplitude = 1.0, phases = :schroeder, offset = 0.0, rng) -> Multisine

`offset + Σₖ aₖ·cos(2π fₖ t + φₖ)` over the frequencies `freqs` (Hz). `amplitude` is each tone's
amplitude (a number or one per tone). `phases = :schroeder` (default) keeps the peak low:
φₖ = -πk(k-1)/K, crest factor (peak/rms) ≈ 1.7 for equal tones on a harmonic grid; `:random`
draws them from `rng`, or give a vector. Use frequencies that are multiples of one base frequency
`f₀` (e.g. `(1:20) .* 0.1`): the signal then repeats every `1/f₀` seconds ([`period`](@ref)), which
[`frf`](@ref) needs.
"""
function multisine(freqs; amplitude = 1.0, phases = :schroeder, offset::Real = 0.0, rng = Random.default_rng())
    f = collect(Float64, freqs)
    K = length(f)
    K >= 1 || throw(ArgumentError("multisine: give at least one frequency"))
    a = amplitude isa Number ? fill(Float64(amplitude), K) : collect(Float64, amplitude)
    length(a) == K || throw(DimensionMismatch("multisine: $(length(a)) amplitudes for $K frequencies"))
    φ = phases === :schroeder ? [-π * k * (k - 1) / K for k in 1:K] :
        phases === :random ? 2π .* rand(rng, K) :
        phases isa Symbol ? throw(ArgumentError("phases must be :schroeder, :random or a vector")) : collect(Float64, phases)
    length(φ) == K || throw(DimensionMismatch("multisine: $(length(φ)) phases for $K frequencies"))
    Multisine(f, a, φ, offset)
end

function (s::Multisine)(t::Real)
    v = s.offset
    @inbounds for k in eachindex(s.freqs)
        v += s.amplitude[k] * cos(2π * s.freqs[k] * t + s.phases[k])
    end
    v
end

Base.show(io::IO, s::Multisine) =
    print(io, "multisine($(length(s.freqs)) tones, $(minimum(s.freqs))…$(maximum(s.freqs)) Hz, period $(period(s)) s)")

# ---- periods and frequencies -----------------------------------------------------------------

"""
    period(signal) -> Float64

The time after which an excitation repeats: `(2^n - 1)·Ts` for a PRBS, `1/f₀` for a multisine on
the grid `f₀·k` (an error when its frequencies have no common base), the sweep time for a chirp.
"""
period(p::PRBS) = length(p.seq) * p.Ts
period(c::Chirp) = c.T
period(s::Multisine) = common_period(s.freqs)

"The common period 1/f₀ of frequencies that are integer multiples of one f₀ (relative tolerance 1e-9)."
function common_period(freqs)
    f = collect(Float64, freqs)
    all(>(0), f) || throw(ArgumentError("frequencies must be positive"))
    fmin = minimum(f)
    for d in 1:10_000                    # f₀ = fmin/d
        f0 = fmin / d
        all(x -> abs(x / f0 - round(x / f0)) < 1e-6, f) && return 1 / f0
    end
    throw(ArgumentError("the frequencies have no common base frequency (give `period` yourself)"))
end

"""
    excited_freqs(signal) -> Vector{Float64}

The frequencies (Hz) an excitation puts power at: a multisine's tones; for a PRBS the multiples of
`1/period` up to `0.4/Ts` (its spectrum falls off above).
"""
excited_freqs(s::Multisine) = copy(s.freqs)
excited_freqs(p::PRBS) = collect(1:floor(Int, 0.4 * length(p.seq))) ./ period(p)

"Crest factor `max|x - mean| / rms(x - mean)` of samples `x` (e.g. of a signal over one period)."
function crest_factor(x::AbstractVector)
    m = sum(x) / length(x)
    maximum(v -> abs(v - m), x) / sqrt(sum(v -> (v - m)^2, x) / length(x))
end
