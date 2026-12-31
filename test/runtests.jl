using KinetusLab
using LinearAlgebra
using Test
using Sockets
using Random
using ControlSystemsBase      # loads the extension; also checks that no exported names clash

const MODELS = joinpath(@__DIR__, "..", "models")
const SAMPLES = joinpath(dirname(dirname(library_path())), "model")

# analytical cart-pole (models/cartpole.xml): cart M, uniform pole m of length 2L about its end
function cartpole_AB(; M = 1.0, m = 0.1, L = 0.5, g = 9.81)
    I_ = m * (2L)^2 / 12
    Mm = [M+m m*L; m*L I_+m*L^2]
    A = [zeros(2, 2) I; Mm\[0 0; 0 m*g*L] zeros(2, 2)]
    B = [zeros(2); Mm \ [1.0, 0]]
    A, reshape(B, 4, 1)
end

# a user's controller type with inner signals (probes) for animate!
mutable struct ProbeCtl
    s::Float64
end
(c::ProbeCtl)(t, y) = (c.s = y[2] + 0.5y[1]; [0.0])
KinetusLab.probes(c::ProbeCtl) = (["s"], [c.s])

# Ackermann's formula for single-input pole placement
function place1(A, B, p)
    n = size(A, 1)
    Wc = reduce(hcat, [A^k * B for k in 0:n-1])
    c = real.(fromroots(p))
    phi = sum(c[k+1] * A^k for k in 0:n)
    [zeros(1, n - 1) 1.0] * (Wc \ phi)
end
function fromroots(r)                       # monic polynomial coefficients, lowest first
    c = ComplexF64[1.0]
    for z in r
        c = [0; c] .- z .* [c; 0]
    end
    c
end

# ---- Makie plots (WP23): only when GLMakie / CairoMakie are installed in the environment ----
const HAS_CAIRO = Base.find_package("CairoMakie") !== nothing
const HAS_GL = Base.find_package("GLMakie") !== nothing
if HAS_GL
    using GLMakie
end
if HAS_CAIRO
    using CairoMakie
end
if HAS_CAIRO || HAS_GL
    import Makie
end
# the readdlm line of docs/details.md (DelimitedFiles is in the examples environment, F199)
const HAS_DLM = Base.find_package("DelimitedFiles") !== nothing
HAS_DLM && using DelimitedFiles

# F190: one outer testset, so a failure in one part reports at the end and hides no other part
@testset "KinetusLab.jl" begin
if HAS_CAIRO || HAS_GL
    @testset "Makie plots" begin
        # the extension sets the LaTeX (Computer Modern) theme as Makie loads
        @test Makie.theme(:fonts)[:regular][] == Makie.theme_latexfonts()[:fonts][:regular][]
        # no exported name of KinetusLab or ControlSystemsBase clashes with Makie's
        @test isempty(setdiff(intersect(names(KinetusLab), names(Makie)), [:KinetusLab]))
        @test hasmethod(Makie.plot!, Tuple{KinetusLab.Lab, Vector{Float64}, Vector{Float64}})
        lines_of(ax) = [p for p in ax.scene.plots if p isa Makie.Lines]
        xy(p) = (Float64[q[1] for q in p[1][]], Float64[q[2] for q in p[1][]])
        s = tf("s")
        G = 1 / (s^2 + 2s + 20)
        # Bode: |G| in dB and phase on a log ω axis; the peak at ωr = √(20 − 2) = √18
        fig = bodeplot(G)
        @test fig isa Makie.Figure
        axm, axp = content(fig[1, 1]), content(fig[2, 1])
        @test axm.xscale[] == log10 && axp.xscale[] == log10
        @test occursin("dB", string(axm.ylabel[])) && occursin("circ", string(axp.ylabel[])) && occursin("rad/s", string(axp.xlabel[]))
        w, m = xy(lines_of(axm)[1])
        @test abs(w[argmax(m)] / sqrt(18) - 1) < 0.01
        @test maximum(m) ≈ 20log10(1 / (2sqrt(19))) atol = 0.01      # |G(jωr)| = 1/(2ζωn²√(1−ζ²))
        # margins in the title, the MATLAB margin() way
        C = 40 + 60 / s + 2s / (0.01s + 1)
        fig = marginplot(C * G)
        t = string(content(fig[1, 1]).title[])
        @test occursin("GM = ", t) && occursin("PM = ", t)
        pm = margin(C * G).pm[1]
        @test occursin("PM = $(round(pm; sigdigits = 3))°", t)
        # step: t [s], ends at the DC gain
        fig = stepplot(feedback(C * G, 1), 3)
        ax = content(fig[1, 1])
        @test occursin("[s]", string(ax.xlabel[]))
        @test xy(lines_of(ax)[1])[2][end] ≈ 1 atol = 0.02
        # impulse of 1/(s² + 2s + 20): e^{−t} sin(√19 t)/√19
        fig = impulseplot(G, 3)
        ti, yi = xy(lines_of(content(fig[1, 1]))[1])
        @test maximum(abs.(yi .- exp.(-ti) .* sin.(sqrt(19) .* ti) ./ sqrt(19))) < 1e-6
        @test stepplot(ss(linearize(Plant(joinpath(MODELS, "cartpole.xml"); outputs = :state)))[1, 1], 0.5) isa Makie.Figure
        # Nyquist marks −1; root locus and pole-zero map put the poles where they are
        fig = nyquistplot(C * G)
        @test any(p -> p isa Makie.Scatter && Float64(p[1][][1][1]) == -1.0, content(fig[1, 1]).scene.plots)
        fig = pzmap(G)
        sc = first(p for p in content(fig[1, 1]).scene.plots if p isa Makie.Scatter)
        @test sort(Float64[q[2] for q in sc[1][]]) ≈ [-sqrt(19), sqrt(19)] atol = 1e-5
        @test rlocusplot(G * (s + 3) / s) isa Makie.Figure
        # ---- WP31 ----
        # F182: a discrete step is held over [kTs, (k+1)Ts): the first segment is 0 on [0, 0.5)
        fig = stepplot(c2d(ss(1 / (s + 1)), 0.5), 3)
        st = first(q for q in content(fig[1, 1]).scene.plots if q isa Makie.Stairs)
        @test st.step[] === :post
        pts = st[1][]
        @test pts[1][2] == 0 && pts[2][1] ≈ 0.5 && pts[2][2] ≈ 1 - exp(-0.5)
        # F183: the root locus fills the figure (no equal-scale sliver), one colour per branch
        fig = rlocusplot(G * (s + 3) / s)
        Makie.update_state_before_display!(fig)
        ax = content(fig[1, 1])
        @test ax.scene.viewport[].widths[1] >= 0.4 * fig.scene.viewport[].widths[1]
        @test ax.aspect[] === nothing
        br = [q for q in ax.scene.plots if q isa Makie.Lines]
        @test length(unique(q.color[] for q in br[1:3])) == 3
        # F184: the margin reference follows the curve (an open-loop unstable loop near +180°), L labels
        Lu = 20 * (1 + 0.5 / s + 0.1s / (0.01s + 1)) / ((s - 1) * (s + 5))
        fig = marginplot(Lu)
        axp = content(fig[2, 1])
        wgm = margin(Lu).wgm[1]
        ph = first(q for q in axp.scene.plots if q isa Makie.Lines)
        wv, pv = xy(ph)
        φ = pv[argmin(abs.(log.(wv) .- log(wgm)))]
        refs = reduce(vcat, [q[1][] for q in axp.scene.plots if q isa Makie.HLines])
        @test all(r -> abs(r - φ) < 180, refs)
        @test occursin("L(j", string(content(fig[1, 1]).ylabel[])) && occursin("L(j", string(axp.ylabel[]))
        # the phase starts at −90°·k for k integrators: 1/s³ at −270°
        fig = bodeplot(1 / s^3)
        @test xy(lines_of(content(fig[2, 1]))[1])[2][1] ≈ -270
        # a GM from a Tustin zero at π/Ts is ∞, not 349 dB
        fig = marginplot(c2d(ss(C * G), 0.01, :tustin))
        @test startswith(string(content(fig[1, 1]).title[]), "GM = ∞")
        # F185: delays in the frequency plots; a clear error for the step
        @test bodeplot(G * delay(0.1)) isa Makie.Figure
        @test marginplot(C * G * delay(0.02)) isa Makie.Figure && nyquistplot(C * G * delay(0.02)) isa Makie.Figure
        # WP43 (F281): the Plots-only plots say so
        for f in (nicholsplot, sigmaplot)
            err = try f(C * G); nothing catch e; e end
            @test err isa ArgumentError && occursin("use bodeplot / marginplot", err.msg)
        end
        @test_throws ArgumentError stepplot(G * delay(0.1))
        # WP46 (F254, F255): far roots do not stretch the axes; readable delay phase axes; decades
        arm = with_params(load_model(joinpath(@__DIR__, "data", "arm_flat.xml")); dof_frictionloss = ["Shoulder" => 0.0, "Elbow" => 0.0])
        Ga = tf(ss(linearize(Plant(arm; outputs = :state)))[1, 1])     # keeps a zero at ~3e14 rad/s
        Ca = 60 + 30 / s + 8s / (0.01s + 1)
        fig = @test_logs (:warn, r"use tf\(lin\)") match_mode = :any marginplot(Ca * Ga)
        wa = xy(lines_of(content(fig[2, 1]))[1])[1]
        @test wa[1] >= 1e-3 && wa[end] <= 1e5
        fig = bodeplot(G * delay(0.1))
        Makie.update_state_before_display!(fig)
        @test length(content(fig[2, 1]).yaxis.tickvalues[]) <= 9
        L = (40 + 60 / s + 2s / (0.01s + 1)) * G
        fig = marginplot(L * delay(0.0005))
        Makie.update_state_before_display!(fig)
        xt = content(fig[2, 1]).xaxis.tickvalues[]
        @test length(xt) >= 3 && all(x -> isapprox(log10(x), round(log10(x)); atol = 1e-4), xt)
        @test length(content(fig[2, 1]).yaxis.tickvalues[]) <= 9
        # F186: our docstrings come first in ?bodeplot
        @test occursin("KinetusLab's Makie method", first(string(@doc bodeplot), 400))
        # F187: a LinearModel keeps its signal names
        lm = linearize(Plant(joinpath(MODELS, "msd.xml")))
        @test lines_of(content(bodeplot(lm)[1, 1]))[1].label[] == "G (F → x)"
        @test string(content(stepplot(lm, 2)[1, 1]).ylabel[]) == "x"
        # F188: a lightly damped peak is drawn to its full height
        Gz = 1 / (s^2 + 0.02s + 1)
        @test maximum(xy(lines_of(content(bodeplot(Gz)[1, 1]))[1])[2]) ≈ 20log10(1 / (0.02sqrt(1 - 1e-4))) atol = 0.01
        # MuJoCo runs: two runs overlaid, one colour per run, one line style per signal (F276)
        p = Plant(joinpath(MODELS, "cartpole.xml"); outputs = ["theta", "x"])
        ctl(kd) = PID(kp = -60.0, ki = -40.0, kd = kd, N = 50, r = 0.0, output = 1, Ts = 0.004, umin = -20, umax = 20)
        r1 = simulate(p, ctl(-8.0); T = 0.3, Ts = 0.004, qpos = [0.0, 0.1])
        r2 = simulate(p, ctl(-4.0); T = 0.3, Ts = 0.004, qpos = [0.0, 0.1])
        fig = plot([r1, r2]; labels = ["a", "b"], outputs = ["theta"], units = Dict("theta" => "rad", "force" => "N"))
        ay, au = content(fig[1, 1]), content(fig[2, 1])
        # labels in LaTeX by default (texlabel): theta is θ, t is math italic
        @test string(ay.ylabel[]) == raw"$\theta$ [rad]" && string(au.ylabel[]) == "force [N]" && string(au.xlabel[]) == raw"$t$ [s]"
        ly, lu = lines_of(ay), lines_of(au)
        @test length(ly) == 2 && length(lu) == 2
        @test ly[1].color[] == lu[1].color[] && ly[2].color[] == lu[2].color[] && ly[1].color[] != ly[2].color[]
        @test ly[1].linestyle[] == ly[2].linestyle[] && ly[1].linestyle[] != lu[1].linestyle[]
        # F276 / RS N3: units from simulate; x [m] and θ [rad] in two panels, the signals' styles differ
        @test r1.info["output_units"] == ["rad", "m"] && r1.info["input_units"] == ["N"]
        fig = plot([r1, r2]; labels = ["a", "b"], legend = :outside)
        ylabs = [string(content(fig[i, 1]).ylabel[]) for i in 1:3]
        @test ylabs == [raw"$\theta$ [rad]", raw"$x$ [m]", "force [N]"]
        lt, lx = lines_of(content(fig[1, 1])), lines_of(content(fig[2, 1]))
        @test lt[1].linestyle[] != lx[1].linestyle[] && lt[1].color[] == lx[1].color[] && lt[1].color[] != lt[2].color[]
        legs = filter(b -> b isa Makie.Legend, fig.content)
        @test length(legs) == 1   # one legend for the figure
        # :state outputs carry units from the joint types, so the panels split
        ps = Plant(joinpath(MODELS, "cartpole.xml"); outputs = :state)
        @test output_units(ps) == ["m", "rad", "m/s", "rad/s"] && input_units(ps) == ["N"]
        rs = simulate(ps, nothing; T = 0.1)
        @test length(filter(b -> b isa Makie.Axis, plot(rs).content)) == 5
        # a reference goes into its output's panel, the controlled output on top
        rr = plot(r1; outputs = ["x", "theta"], refs = ["theta" => zeros(length(r1.t))])
        @test string(content(rr[1, 1]).ylabel[]) == raw"$\theta$ [rad]" && length(lines_of(content(rr[1, 1]))) == 2
        @test ay.finallimits[].origin[1] ≈ 0 atol = 1e-6
        @test plot(r1) isa Makie.Figure
        @test_throws ErrorException plot(r1; outputs = ["nope"])
        # F204: the legend outside or on top, and TeX names for the signals
        fig = plot(r1; labels = Dict("theta" => L"\theta"), units = Dict("theta" => "rad"), outputs = ["theta"], legend = :outside)
        @test any(b -> b isa Makie.Legend, fig.content)
        @test content(fig[1, 1]).ylabel[] isa Makie.LaTeXString && occursin("rad", string(content(fig[1, 1]).ylabel[]))
        @test lines_of(content(fig[1, 1]))[1].label[] == L"\theta"
        @test plot([r1, r2]; labels = ["a", "b"], names = Dict("theta" => L"\theta"), legend = :top) isa Makie.Figure
        @test plot(r1; legend = false) isa Makie.Figure
        if HAS_CAIRO
            # one journal column: 252 pt wide in the PDF, fonts New Computer Modern
            CairoMakie.activate!()
            pdf = tempname() * ".pdf"
            Makie.with_theme(paper_theme(columns = 1)) do
                save(pdf, plot(r1; outputs = ["theta"]))
            end
            raw = String(read(pdf))
            # (Cairo compresses the PDF's page objects: the width is checked on the SVG, which CairoMakie
            # writes in px = 0.75 pt, the same scale as its PDF)
            @test Makie.current_default_theme()[:CairoMakie][:pt_per_unit][] == 0.75
            svg = tempname() * ".svg"
            Makie.with_theme(paper_theme(columns = 1)) do
                save(svg, plot(r1; outputs = ["theta"]))
            end
            mw = match(r"<svg[^>]* width=\"([\d.]+)", String(read(svg)))
            @test mw !== nothing
            @test isapprox(parse(Float64, mw[1]) * 0.75, 252; atol = 0.5)
            rm(svg; force = true)
            @test occursin("NewCM", raw)
            @test Makie.with_theme(() -> Makie.theme(:size)[], paper_theme(columns = 2))[1] * 0.75 ≈ 515.52 atol = 0.01
            rm(pdf; force = true)
        end
    end
end

@testset "KinetusLab" begin
    @testset "library" begin
        @test mujoco_version() == v"4.1.0"
        @test isfile(library_path())
    end

    @testset "model basics" begin
        m = load_model(joinpath(MODELS, "cartpole.xml"))
        @test (m.nq, m.nv, m.nu, m.na) == (2, 2, 1, 0)
        @test m.timestep ≈ 0.002
        @test joint_names(m) == ["x", "theta"]
        @test joint_types(m) == [:slide, :hinge]
        @test actuator_names(m) == ["force"]
        @test sensor_names(m) == ["x", "theta"]
        @test state_labels(m) == ["x", "theta", "x_dot", "theta_dot"]
        # F212: one state-name rule with the app (tests/theory.rs `state_names_one_rule` uses the same XML)
        motor = load_model_string("""<mujoco><worldbody><body name="rotor"><joint name="Motor" type="hinge" axis="0 0 1" damping="0.1"/>
            <geom type="cylinder" size="0.1 0.05" mass="1"/></body></worldbody>
            <actuator><general name="voltage" joint="Motor" dyntype="filter" dynprm="0.01" gainprm="1"/></actuator></mujoco>""")
        @test state_labels(motor) == ["Motor", "Motor_dot", "Motor_act"]
        @test linearize(Plant(motor)).state_names == ["Motor", "Motor_dot", "Motor_act"]
        arm = load_model_string("""<mujoco><worldbody><body name="l1"><joint name="Shoulder" type="hinge" axis="0 1 0"/>
            <geom type="capsule" fromto="0 0 0 0 0 -0.4" size="0.03"/><body name="l2" pos="0 0 -0.4"><joint name="Elbow" type="hinge" axis="0 1 0"/>
            <geom type="capsule" fromto="0 0 0 0 0 -0.4" size="0.03"/></body></body></worldbody>
            <actuator><motor name="Shoulder_t" joint="Shoulder"/><motor name="Elbow_t" joint="Elbow"/></actuator></mujoco>""")
        @test state_labels(arm) == ["Shoulder", "Elbow", "Shoulder_dot", "Elbow_dot"]
        two = load_model_string("""<mujoco><worldbody><body name="b"><freejoint name="root"/><geom type="sphere" size="0.1"/>
            <body name="c"><joint name="j" type="hinge"/><geom type="sphere" size="0.05" pos="0 0 -0.2"/></body></body></worldbody>
            <actuator><general name="a1" joint="j" dyntype="filter" dynprm="0.01"/><general name="a2" joint="j" dyntype="integrator"/>
            <general name="a3" joint="j"/></actuator></mujoco>""")
        @test state_labels(two) == ["root_x", "root_y", "root_z", "root_rx", "root_ry", "root_rz", "j",
                                    "root_x_dot", "root_y_dot", "root_z_dot", "root_rx_dot", "root_ry_dot", "root_rz_dot", "j_dot",
                                    "a1_act", "a2_act"]
        @test ctrl_range(m) == [-20.0 20.0]
        @test integrator(m) === :rk4

        d = KinetusLab.Data(m)
        set_state!(d; qpos = [0.0, 0.2])
        forward!(d)
        @test KinetusLab.sensor(d, "theta") ≈ 0.2
        KinetusLab.step!(d, [1.0])
        @test sim_time(d) ≈ 0.002
        @test ctrl(d) == [1.0]
        KinetusLab.reset!(d)
        @test qpos(d) == [0.0, 0.0] && sim_time(d) == 0.0

        @test_throws ErrorException load_model_string("<mujoco><worldbody><bogus/></worldbody></mujoco>")
        @test_throws DimensionMismatch set_qpos!(d, [1.0])
    end

    @testset "1.0 API: generic low-level names not exported (U2)" begin
        for n in (:Model, :Data, :step!, :reset!, :field, :sensor)
            @test !(n in names(KinetusLab))
            @test isdefined(KinetusLab, n)                 # reachable as KinetusLab.step! etc.
        end
        @test KinetusLab.Data === getfield(KinetusLab, :Data)
        for n in (:linearize, :load_controller, :Plant, :simulate, :animate!, :PID, :StateFeedback,
                  :DiscreteController, :frf, :FRF, :write_csv, :lab_model, :lab_design, :connect_lab)
            @test n in names(KinetusLab)
        end
        # a controller file written before 1.0 (Data(m) unqualified) still loads and runs
        f = tempname() * ".jl"
        write(f, "function make(p, Ts)\n    d = Data(p.model)\n    ((t, y) -> zeros(length(input_labels(p))), copy(qpos(d)), copy(qvel(d)))\nend\n")
        pc = Plant(joinpath(MODELS, "cartpole.xml"))
        ctl, q0, v0 = load_controller(f)(pc, 0.01)
        @test q0 == [0.0, 0.0] && ctl(0.0, [0.0, 0.0]) == [0.0]
    end

    @testset "a diverging run stops (F131)" begin
        # a tiny mass pushed by a large force (below the 1e10 ctrl limit, so the acceleration is what blows up): MuJoCo's accelerations blow up and it resets the data
        xml = """<mujoco><option timestep="0.001"/><worldbody><body><joint name="s" type="slide" axis="1 0 0"/>
                 <geom type="sphere" size="0.01" mass="1e-6"/></body></worldbody>
                 <actuator><motor joint="s"/></actuator></mujoco>"""
        p = Plant(load_model_string(xml))
        u(t, y) = t < 0.05 ? [0.0] : [1e9]
        res = @test_logs (:warn, r"MuJoCo reset the simulation") match_mode = :any simulate(p, u; T = 1.0)
        @test issorted(res.t) && res.t[end] < 0.1 && length(res.t) > 10
        @test_throws ErrorException simulate(p, u; T = 1.0, on_diverge = :error)
        @test length(simulate(p, (t, y) -> [1.0]; T = 0.1).t) == 101   # a run that does not diverge is unchanged
    end

    @testset "a run ends at the end of the cart-pole's track" begin
        p = Plant(joinpath(MODELS, "cartpole.xml"))
        for F in (5.0, -5.0)
            res = @test_logs (:warn, r"x reached the end of its track \(-?5.86 m\) at t = ") match_mode = :any simulate(p, (t, y) -> [F]; T = 4.0)
            free = simulate(p, (t, y) -> [F]; T = 4.0, track_end = :ignore)
            n = length(res.t)
            @test length(free.t) == 2001 && abs(res["x"][end]) <= 5.86 < abs(free["x"][n + 1])
            @test res["x"] == free["x"][1:n] && res["theta"] == free["theta"][1:n]
        end
        @test length(simulate(p; T = 0.1, qpos = [7.0, 0.0]).t) == 51     # a start beyond the end runs on
        @test_throws ArgumentError simulate(p; T = 0.1, track_end = :no)
    end

    @testset "an ignored control or a block blow-up stops the run (F170, F171)" begin
        # the msd with a wrong-sign P controller: u grows past 1e10, which MuJoCo would zero (BADCTRL)
        p = Plant(joinpath(MODELS, "msd.xml"))
        wrong(t, y) = [200.0 * (y[1] - 0.1)]
        res = @test_logs (:warn, r"MuJoCo ignored the control from t = ") match_mode = :any simulate(p, wrong; T = 5.0)
        @test res.t[end] < 5.0 && all(v -> isfinite(v) && abs(v) <= 1e10, res.u)
        @test_throws ErrorException simulate(p, wrong; T = 5.0, on_diverge = :error)
        # a block state that blows up (an Integrator in a Gain loop, as in the sig_div example)
        c = BlockController((t, y, s) -> (s[1] += 0.02 * (-120 * s[1]); [0.0]), [1.0]; Ts = 0.02)
        res2 = @test_logs (:warn, r"became unstable at t = .*in block state 1") match_mode = :any simulate(p, c; T = 5.0)
        @test 1.0 < res2.t[end] < 2.0
        @test_throws ErrorException simulate(p, c; T = 5.0, on_diverge = :error)
    end

    @testset "linearize (cart-pole, analytical)" begin
        p = Plant(joinpath(MODELS, "cartpole.xml"))
        @test output_labels(p) == ["x", "theta"]
        lin = linearize(p)
        A, B = cartpole_AB()
        @test lin.qacc_norm < 1e-10
        @test maximum(abs, lin.A - A) < 1e-6
        @test maximum(abs, lin.B - B) < 1e-6
        @test lin.C ≈ [1 0 0 0; 0 1 0 0] atol = 1e-6
        @test lin.Ad ≈ exp(A * lin.dt) atol = 1e-6
        @test maximum(real, eigvals(lin.A)) ≈ sqrt(A[4, 2]) rtol = 1e-6
        @test integrator(p.model) === :rk4          # restored after the Euler finite differences

        # joint outputs give unit rows
        pq = Plant(p.model; outputs = ["qpos:theta", "qvel:x"])
        lq = linearize(pq)
        @test lq.C ≈ [0 1 0 0; 0 0 1 0]

        # hanging-down equilibrium is stable (θ = π): poles on the imaginary axis
        ld = linearize(p; qpos = [0.0, π])
        @test ld.qacc_norm < 1e-8
        @test maximum(real, eigvals(ld.A)) < 1e-6
    end

    @testset "linearize is exact with actuator dynamics (DC motor, filterexact + actearly)" begin
        # J = 0.01, b = 0.1, K = 0.5, τe = 0.05: A = [0 1 0; 0 -b/J K/J; 0 0 -1/τe], B = [0; 0; 1/τe]
        for (h, integ) in ((0.001, "implicitfast"), (0.01, "implicitfast"), (0.01, "Euler"))
            xml = """<mujoco><option timestep="$h" integrator="$integ" gravity="0 0 0"/>
              <worldbody><body><joint name="th" type="hinge" axis="0 1 0" damping="0.1"/>
                <inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody>
              <actuator><general name="v" joint="th" dyntype="filterexact" dynprm="0.05" actearly="true"
                gaintype="fixed" gainprm="0.5" biastype="none"/></actuator></mujoco>"""
            m = load_model_string(xml)
            lin = linearize(Plant(m))
            @test lin.A ≈ [0 1 0; 0 -10 50; 0 0 -20] atol = 1e-6
            @test lin.B ≈ reshape([0.0, 0.0, 20.0], 3, 1) atol = 1e-6
            @test lin.B[2, 1] == 0.0
            # the model's own settings are restored
            @test unsafe_load(KinetusLab.field_ptr(m, :actuator_dyntype)) == KinetusLab.mjDYN_FILTEREXACT
            @test unsafe_load(KinetusLab.field_ptr(m, :actuator_actearly)) == 0x01
        end
    end

    @testset "linearize of a closed mechanism (slider-crank)" begin
        # crank r = 0.1 m, rod l = 0.3 m, piston along x; the rod's end pinned to the piston by an equality
        bar(len, m) = "<inertial pos='$(len / 2) 0 0' mass='$m' diaginertia='1e-3 $(m * (len^2 + 0.02^2) / 12) 1e-3'/>"
        m = load_model_string("""<mujoco><option timestep="0.001"/><worldbody>
          <body name="crank"><joint name="Crank" type="hinge" axis="0 1 0" damping="0.002"/>$(bar(0.1, 0.5))
            <body name="rod" pos="0.1 0 0"><joint name="Pin" type="hinge" axis="0 1 0"/>$(bar(0.3, 0.2))<site name="a" pos="0.3 0 0"/></body></body>
          <body name="piston" pos="0.4 0 0"><joint name="Slide" type="slide" axis="1 0 0" damping="0.5" ref="0.4"/>
            <inertial pos="0 0 0" mass="0.3" diaginertia="1e-4 1e-4 1e-4"/><site name="b"/></body></worldbody>
          <equality><connect site1="a" site2="b"/></equality>
          <actuator><motor name="t" joint="Crank"/></actuator>
          <sensor><jointpos name="p" joint="Slide"/></sensor></mujoco>""")
        p = Plant(m)
        r, l = 0.1, 0.3
        lin = linearize(p)
        @test lin.state_names == ["Crank", "Crank_dot"]       # one degree of freedom, three joints
        # at θ = 0: M = the crank and rod about their own motion, the piston stands still
        M = 0.5 * (r^2 + 0.02^2) / 12 + 0.5 * r^2 / 4 + 0.2 * r^2 / 4 + 0.2 * (l^2 + 0.02^2) / 12 * (r / l)^2
        @test lin.B ≈ [0; 1 / M] rtol = 1e-6
        @test lin.A ≈ [0 1; 0 -0.002/M] atol = 1e-4
        # at θ = 40°: the numbers of the mechanism's energy equation (the app's tests/closed.rs)
        θ = deg2rad(40); β = asin(r * sin(θ) / l)
        lin = linearize(p; qpos = [θ, -θ - β, r * cos(θ) + sqrt(l^2 - (r * sin(θ))^2)])
        @test lin.A ≈ [0 1; -101.01114 -1.034975] rtol = 1e-5
        @test lin.B ≈ [0; 195.75158] rtol = 1e-5
        @test lin.C[1, 1] ≈ -r * sin(θ) - r^2 * sin(θ) * cos(θ) / sqrt(l^2 - (r * sin(θ))^2) rtol = 1e-5
        @test Int(KinetusLab.field(m, :opt_jacobian)) == 2 && isempty(m.changes)      # its settings are restored
    end

    @testset "linearize leaves out Coulomb friction and limits (F144)" begin
        xmlf(extra, lim) = """<mujoco><option timestep="0.001" gravity="0 0 -9.81"/>
          <worldbody><body><joint name="th" type="hinge" axis="0 1 0" damping="0.1" $extra/>
            <geom type="sphere" size="0.05" pos="0 0 -0.5" mass="1"/></body></worldbody>
          <actuator><motor name="t" joint="th" gear="1" $lim/></actuator></mujoco>"""
        plain = linearize(Plant(load_model_string(xmlf("", ""))))
        m = load_model_string(xmlf("frictionloss=\"0.3\" limited=\"true\" range=\"-0.5 0.5\"", "forcelimited=\"true\" forcerange=\"-2 2\""))
        @test KinetusLab.nonsmooth_parts(m) == ["Coulomb friction", "joint limits", "actuator force limits"]
        lin = @test_logs (:info, "Coulomb friction, joint limits and actuator force limits are not in the linear model.") linearize(Plant(m))
        @test maximum(abs, lin.A - plain.A) < 1e-9 && maximum(abs, lin.B - plain.B) < 1e-9
        @test (Int(KinetusLab.field(m, :opt_disableflags)) & (KinetusLab.mjDSBL_FRICTIONLOSS | KinetusLab.mjDSBL_LIMIT)) == 0  # restored
        @test_logs linearize(Plant(load_model_string(xmlf("", ""))))   # silent without them
    end

    @testset "simulate: open loop and state feedback" begin
        m = load_model(joinpath(MODELS, "cartpole.xml"))
        p = Plant(m)
        r = simulate(p; T = 1.0, qpos = [0.0, 0.1])
        @test length(r.t) == 501 && r.t[end] ≈ 1.0
        @test abs(r["theta"][end]) > 1.0             # falls without control
        @test r["theta"] ≈ r.qpos[:, 2]              # sensors are read at the current state
        # F221: r[:x] and r(t), linear interpolation between the samples
        @test r[:theta] == r["theta"]
        k = findfirst(>=(0.5), r.t)
        @test r(r.t[k], :theta) ≈ r["theta"][k] && r(r.t[k]) ≈ r.y[k, :]
        tm = (r.t[10] + r.t[11]) / 2
        @test r(tm, :theta) ≈ (r["theta"][10] + r["theta"][11]) / 2
        @test r(0.5) ≈ [r(0.5, n) for n in r.output_names]
        @test r(-1.0, "theta") == r["theta"][1] && r(9.0, :theta) == r["theta"][end]
        @test size(r([0.1, 0.2])) == (2, length(r.output_names))

        ps = Plant(m; outputs = :state)
        lin = linearize(ps)
        K = place1(lin.A, lin.B, [-3.0, -3.5, -4.0, -4.5])
        @test all(real.(eigvals(lin.A - lin.B * K)) .< 0)
        rc = simulate(ps, StateFeedback(K); T = 6.0, Ts = 0.01, qpos = [0.0, 0.1])
        @test abs(rc["theta"][end]) < 1e-3
        @test abs(rc["x"][end]) < 1e-2
        @test all(abs.(rc["force"]) .<= 20.0 + 1e-12)
        # zero-order hold: u only changes every Ts = 5 physics steps
        @test rc.u[2, 1] == rc.u[1, 1] && rc.u[5, 1] == rc.u[1, 1]

        # F145: K's columns follow linearize's state order [x, theta, x_dot, theta_dot]
        rl = simulate(ps, StateFeedback(K, lin); T = 6.0, Ts = 0.01, qpos = [0.0, 0.1])
        @test abs(rl["theta"][end]) < 1e-3
        pv = Plant(m; outputs = ["qvel:x", "qvel:theta", "qpos:x", "qpos:theta"])
        err = try simulate(pv, StateFeedback(K, lin); T = 0.1); nothing catch e; e end
        @test err isa ErrorException && occursin("x, theta, x_dot, theta_dot", err.msg) &&
              occursin("qvel:x, qvel:theta", err.msg) && occursin("outputs = :state", err.msg)
        @test_throws DimensionMismatch simulate(p, StateFeedback(K); T = 0.1)          # 2 sensors, 4 columns
        @test_throws DimensionMismatch simulate(ps, StateFeedback(K[:, 1:3]); T = 0.1)
        @test_logs (:warn, r"not the model's state") match_mode = :any simulate(pv, StateFeedback(K); T = 0.01)
        @test_logs simulate(ps, StateFeedback(K); T = 0.01)                             # the right order: silent

        # step input and a disturbance
        rs = simulate(Plant(m; outputs = ["qpos:x"]), step_input(1.0; t0 = 0.5); T = 1.0, qpos = [0.0, π])
        @test abs(rs["qpos:x"][200]) < 1e-9 && rs["qpos:x"][end] > 0.01
        rd = simulate(Plant(m; outputs = ["qpos:x"]); T = 0.5, qpos = [0.0, π], disturbance = t -> [2.0])
        @test rd["qpos:x"][end] > 0
    end

    @testset "PID and DiscreteController" begin
        xml = """
        <mujoco><option timestep="0.001"/>
          <worldbody><body><joint name="x" type="slide" axis="1 0 0" damping="0.5"/>
            <geom type="box" size="0.1 0.1 0.1" mass="1" contype="0" conaffinity="0"/></body></worldbody>
          <actuator><motor name="f" joint="x" ctrlrange="-50 50" ctrllimited="true"/></actuator>
          <sensor><jointpos name="x" joint="x"/></sensor>
        </mujoco>"""
        m = load_model_string(xml)
        p = Plant(m)
        pid = PID(kp = 40.0, ki = 20.0, kd = 10.0, r = 1.0, Ts = 0.005, umin = -50, umax = 50)
        r = simulate(p, pid; T = 6.0, Ts = 0.005)
        @test abs(r["x"][end] - 1.0) < 1e-2
        @test maximum(abs, r["f"]) <= 50.0
        r2 = simulate(p, pid; T = 6.0, Ts = 0.005)        # state is reset between runs
        @test r2.y ≈ r.y

        # anti-windup with negative gains (as on cart-pole / Furuta): the integrator must still
        # run when it pulls the output back out of saturation, and stop when it pushes further in
        pn = PID(kp = -1.0, ki = -1.0, r = 1.0, Ts = 0.1, umin = -0.5, umax = 0.5)
        pn(0.0, [0.0])                 # e = 1, v = -1 < umin, ki*e < 0 pushes further: held
        @test pn.integ == 0.0
        pn(0.1, [3.0])                 # e = -2, v = 2 > umax, ki*e > 0 pushes further: held
        @test pn.integ == 0.0
        pn(0.2, [1.2])                 # e = -0.2, v = 0.2 inside: integrates ki*e*Ts
        @test pn.integ ≈ 0.02
        pn(0.3, [-1.0])                # e = 2, v = -2 + 0.02 < umin, ki*e < 0: held
        @test pn.integ ≈ 0.02
        pn(0.4, [2.0])                 # e = -1, v = 1.02 > umax but ki*e > 0 pushes further: held
        @test pn.integ ≈ 0.02
        pn.integ = 1.0                 # wound up positive, now saturated high with e > 0:
        pn(0.5, [0.9])                 # e = 0.1, v = 0.9 > umax, ki*e < 0 pulls it back: integrates
        @test pn.integ ≈ 1.0 - 0.01

        # a pure gain as a DiscreteController: same as P control
        P = DiscreteController(zeros(0, 0), zeros(0, 1), zeros(1, 0), fill(40.0, 1, 1); r = 1.0)
        rp = simulate(p, P; T = 3.0, Ts = 0.005)
        rk = simulate(p, PID(kp = 40.0, r = 1.0, Ts = 0.005); T = 3.0, Ts = 0.005)
        @test rp.y ≈ rk.y

        # N = 0 (and N = Inf): no derivative filter, a plain backward difference (as in the app)
        for N in (0, -1, Inf)
            pd = PID(kp = 0.0, kd = 2.0, N = N, Ts = 0.1)
            pd(0.0, [1.0])
            u = pd(0.1, [1.5])[1]
            @test isfinite(u) && u ≈ -2.0 * 0.5 / 0.1
        end
        pf = PID(kp = 0.0, kd = 2.0, N = 10, Ts = 0.1)       # filtered: Tf = 0.1, half of it
        pf(0.0, [1.0])
        @test pf(0.1, [1.5])[1] ≈ -2.0 * 0.5 / (0.1 + 0.1)

        # the sample time: the controller's own Ts is the default, a different one is refused
        @test sample_time(pid) == 0.005 && sample_time((t, y) -> [0.0]) === nothing
        r3 = simulate(p, pid; T = 6.0)                      # runs at pid.Ts = 0.005
        @test r3.y ≈ r.y
        err = try simulate(p, pid; T = 1.0, Ts = 0.05); nothing catch e; e end
        @test err isa ArgumentError && occursin("0.005", err.msg) && occursin("0.05", err.msg)
        @test_logs (:warn, r"not a multiple") simulate(p, (t, y) -> [0.0]; T = 0.01, Ts = 0.0025)
        msg = try simulate(p, PID(kp = 1.0, Ts = 0.0025); T = 0.01, Ts = 0.0025); "" catch e; sprint(showerror, e) end
        @test occursin("not a multiple of the time step", msg)
        @test_throws ArgumentError simulate(p, PID(kp = 1.0, Ts = 0.0025); T = 0.01)   # runs every 0.002 or 0.003
        @test sample_time(Decentralized(PID(kp = 1.0, Ts = 0.01), (t, y) -> [0.0])) == 0.01
        @test_throws ErrorException sample_time(Decentralized(PID(kp = 1.0, Ts = 0.01), PID(kp = 1.0, Ts = 0.02)))
        @test sample_time(BlockController((t, y, s) -> [0.0], Float64[]; Ts = 0.01)) == 0.01
    end

    @testset "ControlSystemsBase extension" begin
        m = load_model(joinpath(MODELS, "cartpole.xml"))
        ps = Plant(m; outputs = :state)
        lin = linearize(ps)
        sys = ControlSystemsBase.ss(lin)
        @test sys.A == lin.A && sys.B == lin.B && ControlSystemsBase.iscontinuous(sys)
        @test sort(real.(poles(lin))) ≈ sort(real.(eigvals(lin.A)))
        @test state_names(lin) == state_labels(m) && input_names(lin) == ["force"]
        sysd = ControlSystemsBase.ss(lin; discrete = true)
        @test sysd.Ts ≈ lin.dt && sysd.A == lin.Ad
        K = ControlSystemsBase.lqr(sys, Diagonal([10.0, 100.0, 1.0, 1.0]), fill(0.1, 1, 1))
        r = simulate(ps, StateFeedback(K); T = 5.0, Ts = 0.01, qpos = [0.0, 0.2])
        @test abs(r["theta"][end]) < 1e-3 && abs(r["x"][end]) < 1e-2

        pa = Plant(m; outputs = ["theta"])
        C = ControlSystemsBase.pid(-60.0, -40.0, -8.0; form = :parallel, Tf = 0.01)
        rc = simulate(pa, DiscreteController(C, 0.004); T = 4.0, qpos = [0.0, 0.1])
        @test sample_time(DiscreteController(C, 0.004)) == 0.004
        @test_throws ArgumentError simulate(pa, DiscreteController(C, 0.005); T = 0.1)   # 2.5 physics steps
        @test abs(rc["theta"][end]) < 1e-2
        # F90: MATLAB's pid(Kp,Ki,Kd,Tf) written out is second order; CSB's pid(...; Tf) is third
        s = ControlSystemsBase.tf("s")
        Cm = -60.0 - 40.0 / s - 8.0s / (0.01s + 1)
        @test length(ControlSystemsBase.denpoly(Cm)[1].coeffs) == 3
        @test length(ControlSystemsBase.denpoly(C)[1].coeffs) == 4
        w = 7.0
        @test ControlSystemsBase.freqresp(Cm, w)[1] ≈ -60 - 40 / (im * w) - 8im * w / (0.01im * w + 1)
        rm = simulate(pa, DiscreteController(Cm, 0.004); T = 4.0, qpos = [0.0, 0.1])
        @test abs(rm["theta"][end]) < 1e-2
        # a static gain matches the built-in P controller
        G = ControlSystemsBase.tf(40.0)
        x = load_model_string("""
        <mujoco><option timestep="0.001"/><worldbody><body><joint name="x" type="slide" axis="1 0 0" damping="0.5"/>
          <geom type="box" size="0.1 0.1 0.1" mass="1" contype="0" conaffinity="0"/></body></worldbody>
          <actuator><motor name="f" joint="x"/></actuator><sensor><jointpos name="x" joint="x"/></sensor></mujoco>""")
        px = Plant(x)
        @test simulate(px, DiscreteController(G, 0.005; r = 1.0); T = 2.0, Ts = 0.005).y ≈
              simulate(px, PID(kp = 40.0, r = 1.0, Ts = 0.005); T = 2.0, Ts = 0.005).y
        Cd = ControlSystemsBase.c2d(ControlSystemsBase.ss(C), 0.01)
        @test_throws ErrorException DiscreteController(Cd, 0.005)
        # WP46 (F254): tf(lin) drops the finite-difference residue (no 1e-14 s³ term, no s ≈ 0 pairs)
        Gf = ControlSystemsBase.tf(linearize(Plant(joinpath(MODELS, "furuta.xml"))))
        for g in Gf.matrix
            for c in (ControlSystemsBase.numvec(g), ControlSystemsBase.denvec(g))
                @test all(x -> x == 0 || abs(x) >= 1e-7 * maximum(abs, c), c)
            end
        end
        @test ControlSystemsBase.numvec(Gf.matrix[2, 1]) ≈ [-99.97, 0.0] rtol = 1e-3   # θ: −99.97 s / (s³ + …)
        @test length(ControlSystemsBase.denvec(Gf.matrix[2, 1])) == 4
        @test ControlSystemsBase.tf(linearize(Plant(joinpath(MODELS, "furuta.xml"))); discrete = true).Ts ≈ 0.001 rtol = 1e-9
        # a small step: in z all slow poles are near 1, and the falling pole had cancelled a zero
        slow = """<mujoco><option timestep="0.001"/><worldbody><body><joint name="x" type="slide" axis="1 0 0"/>
          <geom type="box" size=".1 .1 .1" mass="5"/><body><joint name="th" type="hinge" axis="0 1 0"/>
          <geom type="sphere" size=".01" pos="0 0 0.5" mass="0.2"/></body></body></worldbody>
          <actuator><motor name="F" joint="x"/></actuator><sensor><jointpos name="x" joint="x"/></sensor></mujoco>"""
        ls = linearize(Plant(load_model_string(slow)))
        Gz = ControlSystemsBase.tf(ls; discrete = true)
        @test length(ControlSystemsBase.denvec(Gz.matrix[1])) == 5
        for w in (0.5, 5.0)
            @test ControlSystemsBase.freqresp(Gz, w)[1] ≈ ControlSystemsBase.freqresp(ControlSystemsBase.ss(ls; discrete = true), w)[1] rtol = 1e-2
        end
        # B5: a stiff model keeps every pole (the leading 1 of the denominator is small beside k², not noise)
        for k in (1000, 10000, 1000000)
            stiff = """<mujoco><option timestep="0.0001" gravity="0 0 0"/><worldbody>
              <body><joint name="a" type="slide" axis="1 0 0" stiffness="$k" damping="1"/>
              <geom type="box" size=".1 .1 .1" mass="1" contype="0" conaffinity="0"/>
              <body pos="1 0 0"><joint name="b" type="slide" axis="1 0 0" stiffness="$k" damping="1"/>
              <geom type="box" size=".1 .1 .1" mass="1" contype="0" conaffinity="0"/></body></body></worldbody>
              <actuator><motor name="F" joint="a"/></actuator><sensor><jointpos name="x" joint="a"/></sensor></mujoco>"""
            ls = linearize(Plant(load_model_string(stiff)))
            Gs = ControlSystemsBase.tf(ls)
            key(z) = (round(imag(z); digits = 3), real(z))
            @test sort(ControlSystemsBase.poles(Gs); by = key) ≈ sort(ComplexF64.(eigvals(ls.A)); by = key) rtol = 1e-6
            @test ControlSystemsBase.freqresp(Gs, 20.0)[1] ≈ ControlSystemsBase.freqresp(ControlSystemsBase.ss(ls), 20.0)[1] rtol = 1e-6
            @test length(ControlSystemsBase.numvec(Gs.matrix[1, 1])) == 3      # force → position: two zeros
        end
        # RS's arm (frictionless): C·tf(lin)[1,1] has the state-space loop's margins, not PM = 414°
        arm = with_params(load_model(joinpath(@__DIR__, "data", "arm_flat.xml")); dof_frictionloss = ["Shoulder" => 0.0, "Elbow" => 0.0])
        la = linearize(Plant(arm; outputs = :state))
        Ca = 60 + 30 / s + 8s / (0.01s + 1)
        mg = ControlSystemsBase.margin(Ca * ControlSystemsBase.tf(la)[1, 1])
        @test mg.pm[1] ≈ 53.9 atol = 0.1
        @test mg.wpm[1] ≈ 59.3 rtol = 0.005
    end

    @testset "Furuta pendulum" begin
        m = load_model(joinpath(MODELS, "furuta.xml"))
        p = Plant(m; outputs = :state)
        J, r, mp, l, b, c, g = 0.01, 0.3, 0.1, 0.3, 0.01, 0.0005, 9.81
        Mlin = [J+mp*r^2 mp*r*l; mp*r*l mp*l^2] + 1e-6I
        A = [zeros(2, 2) I; Mlin\[0 0; 0 mp*g*l] -Mlin\Diagonal([b, c])]
        B = [0; 0; Mlin \ [1.0, 0]]
        up = linearize(p)
        @test maximum(abs, up.A - A) < 1e-6 && maximum(abs, up.B - B) < 1e-6
        @test count(>(0), real.(eigvals(up.A))) == 1
        down = linearize(p; keyframe = "hanging")
        @test down.qacc_norm < 1e-8 && maximum(real, eigvals(down.A)) < 1e-6
        K = ControlSystemsBase.lqr(ControlSystemsBase.ss(up), Diagonal([1.0, 10.0, 0.1, 0.1]), fill(1.0, 1, 1))
        res = simulate(p, StateFeedback(K); T = 5.0, Ts = 0.005, qpos = [0.0, 0.2])
        @test abs(res["theta"][end]) < 1e-3 && abs(res["phi"][end]) < 1e-2
        @test res["torque"][1] == 0.5                     # applied torque is clamped to ctrlrange
        @test maximum(abs, res["torque"]) <= 0.5
    end

    @testset "controller server (app's Julia tab)" begin
        dir = mktempdir()
        script = joinpath(dir, "ctrl.jl")
        write(script, """
            plant = Plant(m; outputs = :state)
            lin = linearize(plant)
            K = lqr(ss(lin), Diagonal([10.0, 100.0, 1.0, 1.0]), fill(0.1, 1, 1))
            controller = StateFeedback(K)
            Ts = 0.005
            qpos0 = [0.0, 0.1]
            println("poles: ", poles(lin))
            """)
        bad = joinpath(dir, "bad.jl")
        write(bad, "controller = (t, y) -> undefined_thing + 1
")
        pidscript = joinpath(dir, "pid.jl")
        write(pidscript, """
            plant = Plant(m; inputs = [1], outputs = ["qpos:theta"])
            Ts = 0.01   # the app's Ts wins
            controller = Decentralized(PID(kp = -60.0, r = t -> references()[1], output = 1, Ts = Ts))
            """)
        xml = joinpath(MODELS, "cartpole.xml")
        T = '\t'
        cmds = ["PING", "STEP 0 0 0 | 0 0 | ", "SETUP $xml$(T)$script", "STEP 0.0 0.0 0.1 | 0.0 0.0 | ",
                "STEP 0.0 0.0 0.1 | 0.0 0.0 |  | 0.5 0.7 | 2 0.05", "RESET",
                "SETUP@pid $xml$(T)$pidscript$(T)Ts=0.002", "STEP@pid 0.0 0.0 0.1 | 0.0 0.0 |  | 0.3",
                "SETUP $xml$(T)$bad", "STEP 0 0 0 | 0 0 | ", "STEP@pid 0.0 0.0 0.0 | 0.0 0.0 |  | 0.0",
                "BOGUS", "QUIT", "PING"]
        out = IOBuffer()
        KinetusLab.serve(IOBuffer(join(cmds, "\n") * "\n"), out)
        lines = split(String(take!(out)), '\n'; keepempty = false)
        @test startswith(lines[1], "HELLO ")
        @test lines[2] == "OK"
        @test startswith(lines[3], "ERR no script loaded")
        @test startswith(lines[4], "READY ")
        f = Dict(split(kv, '='; limit = 2) for kv in split(lines[4][7:end], '\t'))
        @test parse(Float64, f["Ts"]) == 0.005                       # no Ts from the app: the script's
        @test f["inputs"] == "0" && f["input_names"] == "force"
        @test f["outputs"] == "x;theta;x_dot;theta_dot"
        @test f["qpos0"] == "0.0,0.1" && f["qvel0"] == ""
        @test startswith(lines[5], "U ")
        u, y = split(lines[5][3:end], '|')
        @test parse.(Float64, split(y)) ≈ [0.0, 0.1, 0.0, 0.0]
        @test length(split(u)) == 1 && parse(Float64, u) > 0          # pushes the cart under the pole
        # the app's block diagram: references [0.5, 0.7] and an output disturbance 0.05 on output 2
        u2, y2 = split(lines[6][3:end], '|')
        @test parse.(Float64, split(y2)) ≈ [0.0, 0.15, 0.0, 0.0]
        @test lines[7] == "OK"
        # a second controller in its own slot; the app's Ts = 0.002 replaces the script's 0.01
        @test startswith(lines[8], "READY@pid ")
        fp = Dict(split(kv, '='; limit = 2) for kv in split(lines[8][11:end], '\t'))
        @test parse(Float64, fp["Ts"]) == 0.002 && fp["outputs"] == "qpos:theta"
        up, yp = split(lines[9][3:end], '|')
        @test parse(Float64, up) ≈ -60 * (0.3 - 0.1)                   # P on r₁ − θ
        @test startswith(lines[10], "ERR ") && occursin("undefined_thing", lines[10])  # error in the warm-up call
        @test startswith(lines[11], "ERR no script loaded")             # a failed setup clears the controller
        @test startswith(lines[12], "U ")                               # … but not the other slot's
        @test startswith(lines[13], "ERR unknown command")
        @test length(lines) == 13                                       # QUIT ends the loop
        @test references() == [0.0] && reference() == 0.0
        set_reference!([0.5, 0.7])
        @test reference() == 0.5 && reference(1.0) == 0.5 && references() == [0.5, 0.7]
        set_reference!(0.0)
    end

    @testset "Decentralized PID (MIMO)" begin
        c = Decentralized(PID(kp = 2.0, output = 1, input = 1, ninputs = 2, r = 1.0, Ts = 0.01),
                          PID(kp = 3.0, output = 2, input = 2, ninputs = 2, r = 2.0, Ts = 0.01))
        @test c(0.0, [0.0, 0.0]) ≈ [2.0, 6.0]
        reset_controller!(c)
        @test c(0.0, [1.0, 2.0]) ≈ [0.0, 0.0]
    end

    @testset "KinetusLab app models" begin
        dir = mktempdir()
        cp(joinpath(MODELS, "cartpole.xml"), joinpath(dir, "my_design.xml"))
        withenv("MUJOCO_LAB_MODELS" => dir) do
            @test lab_models_dir() == dir
            @test lab_models() == ["my_design"]
            @test lab_model("my_design").nq == 2
            @test_throws ErrorException lab_model("nope")
        end
    end

    @testset "link to the app (connect_lab, fake app)" begin
        # a stand-in for the app: answers like it and records what Julia sent
        srv = Sockets.listen(Sockets.localhost, 0)
        port = Int(getsockname(srv)[2])
        got = String[]
        model = joinpath(MODELS, "cartpole.xml")
        allow_stop = Ref(false)       # ■ Stop: POLL answers stop after 4 frames of the current run
        poll_delay = Ref(0.0)         # a slow app: POLL answers late
        # stderr of f() as a string
        function captured(f)
            path = tempname()
            v = open(io -> redirect_stderr(f, io), path, "w")
            v, read(path, String)
        end
        app = @async begin
            s = accept(srv)
            while isopen(s)
                line = readline(s)
                isempty(line) && eof(s) && break
                push!(got, line)
                cmd = first(split(line, ' '; limit = 2))
                # FRAME and LIVE samples get no answer (LIVE begin does)
                (cmd == "FRAME" || (cmd == "LIVE" && !startswith(line, "LIVE begin"))) && continue
                cmd == "POLL" && sleep(poll_delay[])
                reply = cmd == "HELLO" ? "OK Fake Lab pid=4321 port=$port model=Cart-pole (inverted pendulum)" :
                        cmd == "MODEL" ? "OK $model\tcartpole" :
                        cmd == "TIMING" ? "OK 2.0 0.002" :
                        cmd == "POLL" ? (allow_stop[] && count(startswith("FRAME"), got[findlast(startswith("LIVE begin"), got):end]) >= 4 ? "OK stop" : "OK run") :
                        startswith(line, "TRAJ 0.0\t1.0") ? "ERR bad size" : "OK"
                write(s, reply, '\n')
            end
        end
        lab, msg = captured(() -> connect_lab(; port))
        @test lab.app == "Fake Lab"
        @test occursin("Connected to Fake Lab (process 4321, model \"Cart-pole (inverted pendulum)\") on port $port", msg)    # F154, F203
        m = lab_model(lab)
        @test m.nq == 2
        show_model!(lab, m)
        @test got[end] == "LOAD cartpole\t$(abspath(model))"
        show_model!(lab, m; clear = false)                                   # WP25 (F134): keep the Julia page's curves
        @test got[end] == "LOAD cartpole\t$(abspath(model))\tkeep"
        # F278 (RS N8, DY L4): a changed copy of the app's "<name>.kinetuslab.xml" is "<name> (changed)"
        appfile = joinpath(mktempdir(), "cartpole_rs.kinetuslab.xml")
        cp(model, appfile)
        mc = with_params(load_model(appfile); body_mass = "pole" => 0.3)
        show_model!(lab, mc)
        @test startswith(got[end], "LOAD cartpole_rs (changed)\t")
        # WP25 (F135): styled series and labelled runs
        lab_plot!(lab, [0.0, 1.0], [2.0, 3.0]; name = "s", color = :red, linestyle = :dot, width = 3, unit = "rad")
        @test got[end] == "SERIES y\ts\t0.0 1.0\t2.0 3.0\tcolor=#d62728;dash=dot;width=3.0;unit=rad"
        lab_plot!(lab, [0.0], [1.0]; name = "plain", panel = :u)
        @test got[end] == "SERIES u\tplain\t0.0\t1.0"                      # no style: four fields as before
        @test_throws ErrorException lab_plot!(lab, [0.0], [1.0]; color = :nope)
        rr = simulate(Plant(m), nothing; T = 0.004)
        show!(lab, rr; label = "run 2", color = 2, clear = false, play = false,
              refs = ["reference r (theta)" => zeros(length(rr.t))])
        sent = filter(startswith("SERIES"), got)[end-3:end]
        @test startswith(sent[1], "SERIES y\tx (run 2)\t") && endswith(sent[1], "\tcolor=#ff7f0e;unit=m")
        @test startswith(sent[3], "SERIES y\treference r (theta (run 2))\t") && endswith(sent[3], "\tdash=dash;unit=rad")   # the app colours references
        @test startswith(sent[4], "SERIES u\tforce (run 2)\t") && endswith(sent[4], "\tcolor=#ff7f0e;unit=N")
        @test lab_timing(lab) == (T = 2.0, Ts = 0.002)
        pid = PID(kp = 1.0, Ts = 0.01)
        # explicit T wins over the app's 2.0; Ts is the PID's own (not the app's 0.002), never changed
        r = animate!(lab, Plant(m), pid; T = 0.1, speed = 4.0, qpos = [0.0, 0.1])
        @test r.t[end] ≈ 0.1
        @test pid.Ts == 0.01
        @test r.u[5, 1] == r.u[1, 1]                       # held for Ts / dt = 5 steps
        @test_throws ArgumentError animate!(lab, Plant(m), pid; Ts = 0.004)
        # without T: the app's T = 2.0; its ■ Stop (POLL → stop after 4 frames) ends the run early
        allow_stop[] = true
        r = animate!(lab, Plant(m), pid; speed = 2.0, qpos = [0.0, 0.1])
        @test count(startswith("FRAME"), got) >= 2
        @test 0 < r.t[end] < 2.0 - 1e-9
        @test any(startswith("SERIES y\tx\t"), got) && any(startswith("SERIES u\tforce\t"), got)
        # the plots grow while it runs: LIVE begin with the names, then samples (t, y rows, u rows)
        @test any(startswith("LIVE begin\t"), got)
        live = filter(l -> startswith(l, "LIVE ") && !startswith(l, "LIVE begin"), got)
        @test !isempty(live)
        f = split(live[1], '\t')
        nt = length(split(f[1][6:end]))
        # the PID's reference rides along as one extra y row, named after its output
        begin_line = got[findfirst(startswith("LIVE begin\t"), got)]
        @test occursin("reference r ($(r.output_names[pid.output]))", begin_line)
        @test nt >= 1 && length(split(f[2])) == nt * (length(r.output_names) + 1) && length(split(f[3])) == nt * length(r.input_names)
        traj = got[findlast(startswith("TRAJ"), got)]
        @test endswith(traj, "\tpaused")
        @test length(split(split(traj, '\t')[2])) == length(r.t) * 2
        # F89: the references survive the final redraw (after the last SERIES clear)
        last_clear = findlast(==("SERIES clear"), got)
        @test any(startswith("SERIES y\treference r ("), got[last_clear:end])
        # F149: a user's controller type streams its probes
        allow_stop[] = false
        animate!(lab, Plant(m), ProbeCtl(0.0); T = 0.1, speed = 4.0, qpos = [0.0, 0.1])
        @test endswith(got[findlast(startswith("LIVE begin\t"), got)], "\ts\tm;rad\tN")   # probes, then units (WP51)
        lv = filter(l -> startswith(l, "LIVE ") && !startswith(l, "LIVE begin"), got)[end]
        @test !isempty(strip(split(lv, '\t')[4]))
        # F133: a slow POLL answer no longer slows the run; the real-time factor is printed
        poll_delay[] = 0.3
        r2, msg = captured(() -> animate!(lab, Plant(m), pid; T = 1.0, speed = 2.0, qpos = [0.0, 0.1]))
        poll_delay[] = 0.0
        mt = match(r"real-time factor ([0-9.]+)", msg)
        @test mt !== nothing
        if get(ENV, "MUJOCO_LAB_TIMING_TESTS", "") == "1"
            @test parse(Float64, mt[1]) >= 0.9
        else
            @test_skip parse(Float64, mt[1]) >= 0.9          # wall-clock: MUJOCO_LAB_TIMING_TESTS=1 to check
        end
        @test r2.t[end] ≈ 1.0
        status!(lab, "hi\nthere")
        @test got[end] == "STATUS hi there"
        @test_throws ErrorException KinetusLab.request(lab, "TRAJ 0.0\t1.0")
        close(lab)
        close(srv)
        @test_throws ErrorException connect_lab(; port)
    end

    @testset "sample models (free joints, keyframes)" begin
        path = joinpath(SAMPLES, "humanoid", "humanoid.xml")
        if isfile(path)
            m = load_model(path)
            @test m.nq == m.nv + 1                        # one free joint
            @test length(state_labels(m)) == 2m.nv
            @test state_labels(m)[1:3] == ["root_x", "root_y", "root_z"] || startswith(state_labels(m)[1], joint_names(m)[1])
            d = KinetusLab.Data(m)
            KinetusLab.reset!(d; keyframe = "squat")
            q1 = qpos(d)
            KinetusLab.reset!(d; keyframe = 1)
            @test q1 == qpos(d)
            @test_throws ErrorException Plant(m; outputs = :state)
            lin = linearize(Plant(m; outputs = ["qpos:" * joint_names(m)[2]]); keyframe = "squat")
            @test size(lin.A) == (2m.nv, 2m.nv)
            @test size(lin.B, 2) == m.nu
        else
            @info "MuJoCo sample models not found; skipping" path
        end
    end

    # ---- WP25: studies (parameters, excitation, FRF, noise/delay, CSV) ----

    @testset "parameters: field copies, set_param!, with_params (F150)" begin
        m = load_model(joinpath(MODELS, "cartpole.xml"))
        bm = KinetusLab.field(m, :body_mass)
        @test bm isa Vector{Float64} && bm == [0.0, 1.0, 0.1]
        bm[3] = 5.0                                                 # a copy: the model is unchanged
        @test KinetusLab.field(m, :body_mass)[3] == 0.1
        @test KinetusLab.field(m, :actuator_gear) isa Matrix{Float64} && size(KinetusLab.field(m, :actuator_gear)) == (1, 6)
        @test KinetusLab.field(m, :actuator_gear)[1, 1] == 1.0
        @test KinetusLab.field(m, :body_inertia)[3, :] ≈ [0.00833333333, 0.00833333333, 1e-6]
        @test KinetusLab.field(m, :opt_gravity) == [0.0, 0.0, -9.81]
        @test KinetusLab.field(m, :nbody) == 3
        @test field_ptr(m, :body_mass) isa Ptr{Float64}
        # body_mass 2×: the inertia scales with it, and the unstable pole moves as the analytical model says
        m2 = with_params(m; body_mass = "pole" => 0.2)
        @test KinetusLab.field(m, :body_mass)[3] == 0.1                         # the original is untouched
        @test KinetusLab.field(m2, :body_mass)[3] == 0.2
        @test KinetusLab.field(m2, :body_inertia)[3, :] ≈ 2 .* KinetusLab.field(m, :body_inertia)[3, :]
        A2, B2 = cartpole_AB(; m = 0.2)
        lin2 = linearize(Plant(m2))
        @test maximum(abs, lin2.A - A2) < 1e-6 && maximum(abs, lin2.B - B2) < 1e-6
        @test maximum(real, eigvals(lin2.A)) ≈ maximum(real, eigvals(A2)) atol = 1e-6
        @test !(maximum(real, eigvals(lin2.A)) ≈ maximum(real, eigvals(linearize(Plant(m)).A)))
        # a Plant keeps its outputs; the other keys
        p2 = with_params(Plant(m; outputs = ["theta"]); dof_damping = ["x" => 0.5, "theta" => 0.01], opt_timestep = 0.001)
        @test output_labels(p2) == ["theta"] && p2.model.timestep == 0.001 && m.timestep == 0.002
        @test KinetusLab.field(p2.model, :dof_damping) == [0.5, 0.01]
        set_param!(m2, :jnt_stiffness, "x", 3.0)
        set_param!(m2, :actuator_gear, "force", 2.0)
        set_param!(m2, :dof_frictionloss, 2, 0.3)                    # a joint by number
        set_param!(m2, :opt_gravity, [0, 0, -1.62])
        @test KinetusLab.field(m2, :jnt_stiffness) == [3.0, 0.0] && KinetusLab.field(m2, :actuator_gear)[1, 1] == 2.0
        @test KinetusLab.field(m2, :dof_frictionloss) == [0.0, 0.3] && KinetusLab.field(m2, :opt_gravity) == [0.0, 0.0, -1.62]
        @test linearize(Plant(m2)).B[3] ≈ 2 * B2[3] rtol = 1e-6        # gear 2: twice the force per unit input
        e = try set_param!(m, :geom_size, "pole", 1.0); "" catch err; sprint(showerror, err) end
        @test occursin("unknown parameter :geom_size", e) && occursin(":body_mass", e) && occursin(":opt_gravity", e)
        @test_throws ErrorException set_param!(m, :body_mass, "nope", 1.0)
        @test_throws ErrorException set_param!(m, :body_mass, "pole", -1.0)
    end

    @testset "excitation signals (F138)" begin
        p = prbs(10; Ts = 0.01, amplitude = 2.0, offset = 1.0)
        @test length(p.seq) == 1023 && period(p) ≈ 10.23
        @test count(==(1), p.seq) == 512 && count(==(-1), p.seq) == 511      # balanced
        @test p(0.0) == 1.0 + 2.0 * p.seq[1] && p(10.23 + 0.005) == p(0.005)  # repeats every period
        @test Set(p.(0:0.01:10.22)) == Set([-1.0, 3.0])
        for n in 2:16                                                        # every length is maximal
            s = prbs(n; Ts = 1).seq
            N = 2^n - 1
            @test sum(s) == 1 && all(d -> N % d != 0 || s != circshift(s, d), 1:N-1)
        end
        s7 = prbs(10; Ts = 1, seed = 7).seq                                  # another seed: the same sequence, shifted
        @test s7 != p.seq && any(k -> circshift(p.seq, k) == s7, 0:1022)
        ms = multisine((1:20) .* 0.1)
        @test period(ms) ≈ 10.0
        t = range(0, period(ms); length = 20001)[1:end-1]
        @test crest_factor(ms.(t)) < 1.8
        @test crest_factor(multisine((1:20) .* 0.1; phases = :random, rng = Random.Xoshiro(1)).(t)) > crest_factor(ms.(t))
        @test ms(1.234) == ms(1.234 + 10.0) || ms(1.234) ≈ ms(11.234)
        @test ms(0.3, [1.0]) == ms(0.3)                                      # usable as a controller
        for kind in (:log, :lin)
            c = chirp(; f0 = 0.1, f1 = 10.0, T = 20.0, amplitude = 0.5, kind)
            @test instantaneous_frequency(c, 0.0) ≈ 0.1 rtol = 1e-12
            @test instantaneous_frequency(c, 20.0) ≈ 10.0 rtol = 1e-12
            # it is the derivative of the phase (central differences near both ends)
            for t0 in (1e-3, 20.0 - 1e-3)
                h = 1e-5
                fd = (KinetusLab.phase(c, t0 + h) - KinetusLab.phase(c, t0 - h)) / (2h) / 2π
                @test fd ≈ instantaneous_frequency(c, t0) rtol = 1e-6
            end
            @test c(25.0) == 0.0 && abs(c(3.0)) <= 0.5
        end
        @test_throws ArgumentError prbs(30; Ts = 1)
    end

    @testset "make's parameters keep what Julia set (B6), sample times (B11)" begin
        msd(k, m) = """<mujoco><option timestep="0.001"/><worldbody><body name="b">
        <joint name="x" type="slide" axis="1 0 0" stiffness="$k" damping="0.5"/>
        <geom type="box" size=".1 .1 .1" mass="$m" contype="0" conaffinity="0"/></body></worldbody>
        <actuator><motor name="F" joint="x"/></actuator><sensor><jointpos name="x" joint="x"/></sensor></mujoco>"""
        lines = [(old = "stiffness=\"8.0\"", parts = ["stiffness=\"", "\""], nums = [(8.0, [(1, 1.0)])]),
                 (old = "mass=\"2.0\"", parts = ["mass=\"", "\""], nums = [(2.0, [(2, 1.0)])])]
        set(p, k, m) = KinetusLab.set_mechanism!(p, "msd", lines, [k, m], [8.0, 2.0], ["k 8 → $k"])
        val(p, f, i = 1) = KinetusLab.field(p.model, f)[i]
        p = Plant(load_model_string(msd(8.0, 2.0)))
        set_param!(p.model, :opt_gravity, [0, 0, -1.62])
        set_param!(p.model, :dof_damping, "x", 3.0)
        set(p, 20.0, 2.0)
        @test val(p, :jnt_stiffness) == 20 && val(p, :dof_damping) == 3 && KinetusLab.field(p.model, :opt_gravity) == [0, 0, -1.62]
        # a copy knows the parameters it was made with
        q = with_params(p; dof_damping = "x" => 4.0)
        set(q, 8.0, 5.0)
        @test val(q, :jnt_stiffness) == 8 && val(q, :body_mass, 2) == 5 && val(q, :dof_damping) == 4
        @test val(p, :jnt_stiffness) == 20 && val(p, :body_mass, 2) == 2
        # back at the file's values; the result is the model compiled with those numbers
        set(p, 8.0, 5.0)
        r = Plant(load_model_string(msd(8.0, 5.0)))
        set_param!(r.model, :opt_gravity, [0, 0, -1.62])
        set_param!(r.model, :dof_damping, "x", 3.0)
        same(f) = KinetusLab.field(p.model, f) ≈ KinetusLab.field(r.model, f)
        @test all(same, (:body_mass, :body_inertia, :body_subtreemass, :jnt_stiffness, :dof_damping, :dof_invweight0, :actuator_acc0))
        @test simulate(p, step_input(1.0); T = 1.0).y ≈ simulate(r, step_input(1.0); T = 1.0).y
        # the times are k·dt as decimals: a step at 0.7 s is seen at the sample 0.7 s
        t = simulate(r, step_input(1.0); T = 5.0).t
        @test t == [k / 1000 for k in 0:5000]
    end

    @testset "diagram model parameters from Julia (WP53)" begin
        src = normpath(joinpath(@__DIR__, "..", "..", "mujoco_lab_rs", "tests", "data", "msd_params.scape.json"))
        if lab_exe() === nothing || !isfile(src)
            @test_skip "kinetuslab.exe or the test design not found"
        else
            dir = mktempdir()
            cp(src, joinpath(dir, "msd_params.kinetus"))     # the next test set has the older .scape.json
            withenv("MUJOCO_LAB_MODELS" => dir) do
                m, make, ch = lab_design("msd_params"; k = 20)
                @test ch == ["k 8 → 20"] && m.changes == ["k 8 → 20"]
                p = Plant(m)
                ctrl, q0, v0 = make(p, m.timestep)
                pr = Vector{Float64}[]
                r = simulate(p, ctrl; T = 80, Ts = m.timestep, qpos = q0, qvel = v0, record = (t, y, u) -> push!(pr, copy(ctrl.probes)))
                @test isapprox(r.y[end, 1], 2.0 / 20; rtol = 0.01)                     # static deflection F0/k
                @test pr[end][findfirst(==("Gain"), ctrl.probe_names)] ≈ 2.0 / 20      # the Gain block 1/k · F
                @test "# changed: k 8 → 20" in readlines(write_csv(r, tempname() * ".csv"))
                # the file's values: nothing changed; the same value again gives the same run, bit for bit
                m8, make8 = lab_design("msd_params")
                m8b, make8b = lab_design("msd_params"; k = 8)
                @test isempty(m8.changes) && isempty(m8b.changes)
                run8(m, mk) = (c = mk(Plant(m), m.timestep); simulate(Plant(m), c[1]; T = 5, Ts = m.timestep, qpos = c[2], qvel = c[3]).y)
                @test run8(m8, make8) == run8(m8b, make8b)
                @test lab_model("msd_params"; k = 20).changes == ["k 8 → 20"]
                @test lab_controller("msd_params"; k = 20) isa Function
                err = try lab_model("msd_params"; q = 1); "" catch e; sprint(showerror, e) end
                @test occursin("no model parameter 'q'; it has: m, k, c, F0", err)
                @test_throws ErrorException lab_model("nope"; k = 1)
                # the whole diagram linearised (lab_linearize): F → x is 1/(m s² + c s + k), the Gain 1/k · F
                lin = lab_linearize("msd_params"; k = 20)
                @test lin.input_names == ["F"] && lin.output_names == ["Slider.p", "Gain"]
                @test lin.info["changes"] == ["k 8 → 20"] && lin.info["operating_point"] == "at_rest"
                G = ss(lin)
                @test dcgain(G)[1] ≈ 1 / 20 rtol = 1e-6
                @test sort(poles(G); by = imag) ≈ [-0.2 - sqrt(10 - 0.04)im, -0.2 + sqrt(10 - 0.04)im] rtol = 1e-6
                @test lab_linearize("msd_params"; outputs = "Gain").output_names == ["Gain"]
                # 1 N of Coulomb friction is left out, and said so: m = 1, k = 20, c = 2
                cp(joinpath(dirname(src), "review18_fric.kinetus"), joinpath(dir, "fric.kinetus"); force = true)
                lf = @test_logs (:warn, r"Coulomb friction") match_mode = :any lab_linearize("fric")
                @test sort(poles(ss(lf)); by = imag) ≈ [-1 - sqrt(19)im, -1 + sqrt(19)im] rtol = 1e-5
                err = try lab_linearize("msd_params"; inputs = "Nope"); "" catch e; sprint(showerror, e) end
                @test occursin("no source block 'Nope'; its sources are: F", err)
            end
        end
    end

    @testset "controller files take the model parameters (Dyad gap 5)" begin
        data = normpath(joinpath(@__DIR__, "..", "..", "mujoco_lab_rs", "tests", "data"))
        if lab_exe() === nothing || !isfile(joinpath(data, "pend_params.scape.json"))
            @test_skip "kinetuslab.exe or the test designs not found"
        else
            dir = mktempdir()
            for f in ("msd_params.scape.json", "pend_params.scape.json")
                cp(joinpath(data, f), joinpath(dir, f))
            end
            withenv("MUJOCO_LAB_MODELS" => dir) do
                function runit(p, mk; kw...)
                    c = mk(p, p.model.timestep; kw...)
                    pr = Vector{Float64}[]
                    r = simulate(p, c[1]; T = 3, Ts = p.model.timestep, qpos = c[2], qvel = c[3],
                                 record = (t, y, u) -> push!(pr, copy(c[1].probes)))
                    r.y, pr
                end
                # the file's controller with keywords = KinetusLab building it again with those values
                m, make = lab_design("pend_params")
                p = Plant(m)
                kw = (L = 0.7, mb = 2.0, th0 = 20.0, Kp = 60.0, r1 = 0.5, zz = 3.0)
                y1, pr1 = runit(p, make; kw...)
                @test p.model.changes == ["L 0.5 → 0.7", "mb 1 → 2", "th0 0 → 20", "Kp 40 → 60", "r1 0.8 → 0.5", "zz 2 → 3"]
                md, mk2 = lab_design("pend_params"; kw...)
                y2, pr2 = runit(Plant(md), mk2)
                @test y1 == y2 && pr1 == pr2                                   # mechanism, joint start, PID, lead-lag
                @test KinetusLab.field(p.model, :body_inertia) == KinetusLab.field(md, :body_inertia)
                # again with the file's values: as a fresh plant, and no change notes left
                y0, _ = runit(Plant(lab_design("pend_params").model), make)
                @test runit(p, make)[1] == y0 && isempty(p.model.changes)
                err = try runit(p, make; ang = 10); "" catch e; sprint(showerror, e) end
                @test occursin("ang also sets RodCentre Rotation angle", err) && occursin("lab_design(\"pend_params\"; ang = 10)", err)
                err = try runit(p, make; q = 1); "" catch e; sprint(showerror, e) end
                @test occursin("no parameter 'q'", err)
                # the mass-spring-damper: k sets the spring and the Gain 1/k
                ms, makes = lab_design("msd_params")
                ps = Plant(ms)
                @test runit(ps, makes; k = 20)[1] == runit(Plant(lab_design("msd_params"; k = 20).model), lab_design("msd_params"; k = 20).make)[1]
            end
        end
        # tf_canon matches KinetusLab's canonical form: (2s + 3)/(s² + 4s + 5)
        a, c, d = KinetusLab.tf_canon([2, 3], [1, 4, 5])
        @test a == [5.0, 4.0] && c == [3.0, 2.0] && d == 0.0
        @test KinetusLab.tf_canon([1, 0], [0.5, 1])[3] == 2.0
    end

    @testset "frequency response from a run (F140)" begin
        p = Plant(joinpath(MODELS, "msd.xml"))
        u = multisine((1:30) .* 0.1; amplitude = 0.5)
        r = simulate(p, u; T = 4 * period(u))
        G = frf(r; freqs = u)
        @test G.f == u.freqs && G.periods == 3 && G.input == "F" && G.output == "x"
        lin = linearize(p)
        Gl = [(lin.C*((2π * im * f * I - lin.A) \ lin.B))[1] for f in G.f]
        @test maximum(abs, G.mag_db .- 20 .* log10.(abs.(Gl))) < 0.1
        @test maximum(abs, G.phase_deg .- rad2deg.(angle.(Gl))) < 1.0
        # a PRBS works too (its harmonics up to 0.4/Ts), and the measured outputs with noise
        pr = prbs(8; Ts = 0.02, amplitude = 0.5)
        r2 = simulate(p, pr; T = 4 * period(pr), noise = 1e-4, rng = Random.Xoshiro(2))
        G2 = frf(r2; freqs = pr, periods = 2)
        # one frequency that was not excited: NaN there only, the phase goes on after it
        ph = KinetusLab.unwrap_deg([-170.0, NaN, 170.0, 160.0, NaN, NaN, -30.0])
        @test isequal(ph, [-170.0, NaN, -190.0, -200.0, NaN, NaN, -30.0 - 360.0 * round((-30.0 + 200.0) / 360)])
        G2m = frf(r2; freqs = pr, measured = true)
        lo = G2.f .< 3
        Gp = [(lin.C*((2π * im * f * I - lin.A) \ lin.B))[1] for f in G2.f]
        @test G2.periods == 2 && maximum(abs, (G2.mag_db .- 20 .* log10.(abs.(Gp)))[lo]) < 0.1
        @test maximum(abs, (G2m.mag_db .- 20 .* log10.(abs.(Gp)))[lo]) < 0.5
        @test_throws ErrorException frf(simulate(p, u; T = 5.0); freqs = u)          # no whole period after settling
        @test_throws ErrorException frf(r; freqs = u, measured = true)              # no noise: no ym
        # 1.0 (U2): w = … in rad/s is the same as freqs = w/2π in Hz
        Gw = frf(r; w = 2π .* u.freqs)
        @test Gw.f ≈ G.f && Gw.w ≈ 2π .* G.f && Gw.periods == G.periods
        @test maximum(abs, Gw.G .- G.G) < 1e-9 * maximum(abs, G.G)
        @test frf(r; w = 2π * 0.5).f ≈ [0.5]
        @test_throws ArgumentError frf(r; freqs = u, w = [1.0])                    # one or the other
        @test_throws ArgumentError frf(r)                                           # neither
        @test_throws ArgumentError frf(r; w = u)                                    # an excitation goes in freqs
        # F189: a chirp is one record (rectangular window): within 0.5 dB / 5° of the model in its band
        c = chirp(; f0 = 0.1, f1 = 3.0, T = 20.0, amplitude = 0.5)
        rc = simulate(p, c; T = 40)
        Gc = frf(rc; freqs = c)
        @test Gc.method === :record && Gc.periods == 0 && all(f -> 0.1 <= f <= 3.0, Gc.f) && length(Gc.f) > 100
        Gm = [(lin.C*((2π * im * f * I - lin.A) \ lin.B))[1] for f in Gc.f]
        @test maximum(abs, Gc.mag_db .- 20 .* log10.(abs.(Gm))) < 0.5
        @test maximum(abs, Gc.phase_deg .- rad2deg.(angle.(Gm))) < 5.0
        @test occursin("one record", sprint(show, Gc)) && occursin(" rad/s)", sprint(show, Gc))   # Hz and rad/s
        @test_throws ArgumentError frf(rc; freqs = c, method = :periodic)          # not periodic, in words
        @test_logs (:warn, r"has not died away") frf(simulate(p, c; T = 20.5); freqs = c)
        # F279 (DY L1): a sweep longer than the run: the bins it never reached are NaN
        Gl = @test_logs (:warn, r"its \d+ bins are NaN") (:warn, r"died away") match_mode = :any frf(simulate(p, c; T = 12.0); freqs = c)
        @test any(isnan, Gl.G) && all(isnan, Gl.G[Gl.f .> 0.8]) && !any(isnan, Gl.G[Gl.f .< 0.7])
        @test occursin("not excited (NaN)", sprint(show, Gl))
        # F279 (RS N9): a step with freqs leaks: said so
        rs = simulate(p, (t, y) -> [t >= 0.5 ? 0.05 : 0.0]; T = 60.0)
        @test_logs (:warn, r"does not repeat with the period") match_mode = :any frf(rs; freqs = 0.1:0.1:2)
        # a force limit clips the command: input = :applied divides by what was applied (within 3 dB)
        ml = with_params(p.model; actuator_forcerange = "F" => [-0.2, 0.2])
        rl = simulate(Plant(ml), c; T = 40)
        Gcmd, Gapp = frf(rl; freqs = c), frf(rl; input = :applied, freqs = c)
        Gm = [(lin.C*((2π * im * f * I - lin.A) \ lin.B))[1] for f in Gapp.f]
        @test Gapp.input == "F (applied)" && maximum(abs, Gapp.mag_db .- 20 .* log10.(abs.(Gm))) < 3.0
        @test maximum(abs, Gcmd.mag_db .- 20 .* log10.(abs.(Gm))) > 6.0
        # Coulomb friction: frf says the response is amplitude-dependent and may stick
        rf = simulate(Plant(with_params(p.model; dof_frictionloss = "x" => 0.6)), c; T = 40)
        @test rf.info["coulomb friction"] == 0.6
        @test_logs (:warn, r"stuck|sticks \(friction\?\)") match_mode = :any frf(rf; freqs = c)
        # a band that does not move at all is called stuck
        Y = ComplexF64[1, 1, 1e-5, 1]
        @test_logs (:warn, r"stuck \(friction\?\)") KinetusLab.frf_checks([1.0, 2, 3, 4], Y, ones(ComplexF64, 4), [1.0, -1.0])
    end

    @testset "noise, output disturbance, delay (F148)" begin
        pc = Plant(joinpath(MODELS, "cartpole.xml"))
        ctl = (t, y) -> [20 * y[2] + 2 * y[1]]
        a = simulate(pc, ctl; T = 1, qpos = [0, 0.05])
        b = simulate(pc, ctl; T = 1, qpos = [0, 0.05], noise = 0, delay = 0)
        @test a.y == b.y && a.u == b.u && a.qpos == b.qpos && isempty(b.ym)          # bit-identical
        c1 = simulate(pc, ctl; T = 1, qpos = [0, 0.05], noise = [0.001, 0.002], rng = Random.Xoshiro(3))
        c2 = simulate(pc, ctl; T = 1, qpos = [0, 0.05], noise = [0.001, 0.002], rng = Random.Xoshiro(3))
        @test c1.y == c2.y && c1.ym == c2.ym && c1.u == c2.u                          # same seed, same run
        @test size(c1.ym) == size(c1.y) && c1.y != a.y
        e = c1.ym .- c1.y
        @test 0.0007 < sqrt(sum(abs2, e[:, 1]) / size(e, 1)) < 0.0013 && 0.0015 < sqrt(sum(abs2, e[:, 2]) / size(e, 1)) < 0.0025
        @test c1.info["noise"] == [0.001, 0.002]
        # an output disturbance: the controller sees it, res.y does not
        d = simulate(pc, nothing; T = 0.1, output_disturbance = t -> [0.0, 0.5])
        @test all(d.ym[:, 2] .≈ d.y[:, 2] .+ 0.5) && d.y == simulate(pc, nothing; T = 0.1).y
        # delay = 1 is the same as a hand-written one-call hold
        d1 = simulate(pc, ctl; T = 1, qpos = [0, 0.05], Ts = 0.01, delay = 1)
        hold = let prev = [0.0]
            (t, y) -> (o = prev; prev = ctl(t, y); o)
        end
        d2 = simulate(pc, hold; T = 1, qpos = [0, 0.05], Ts = 0.01)
        @test d1.u == d2.u && d1.y == d2.y && d1.u != simulate(pc, ctl; T = 1, qpos = [0, 0.05], Ts = 0.01).u
        @test d1.u[1:5, 1] == zeros(5)                                                # nothing applied before the first output
        @test d1.info["delay"] == 1
        @test_throws ArgumentError simulate(pc, ctl; T = 0.1, delay = -1)
        @test_throws DimensionMismatch simulate(pc, ctl; T = 0.1, noise = [1.0, 2.0, 3.0])
    end

    @testset "CSV with the run's metadata (F142)" begin
        pc = Plant(joinpath(MODELS, "cartpole.xml"))
        r = simulate(pc, (t, y) -> [20 * y[2] + 2 * y[1]]; T = 0.5, Ts = 0.01, qpos = [0, 0.05], noise = 1e-3,
                     rng = Random.Xoshiro(5), delay = 1)
        path = write_csv(r, tempname() * ".csv")
        lines = readlines(path)
        head = filter(startswith("#"), lines)
        @test occursin("model cartpole (sha1 " * bytes2hex(KinetusLab.SHA.sha1(read(joinpath(MODELS, "cartpole.xml")))) * ")", head[1])
        @test occursin("h = 0.002 s · Ts = 0.01 s · integrator RK4 · record every step", head[1])
        @test endswith(head[1], " UTC")
        @test any(l -> occursin("noise σ = 0.001 0.001", l) && occursin("controller delay 1 call", l), head)
        body = lines[length(head)+1:end]
        @test body[1] == "t,x,theta,force,x (measured),theta (measured)"
        M = reduce(vcat, [permutedims(parse.(Float64, split(l, ','))) for l in body[2:end]])
        @test size(M) == (length(r.t), 6)
        @test maximum(abs, M - hcat(r.t, r.y, r.u, r.ym)) < 1e-9
        p2 = write_csv(simulate(pc; T = 0.01), tempname() * ".csv"; meta = false)
        @test readline(p2) == "t,x,theta,force"
        # 1.0 (U2): the path-first order of CSV.write / writedlm writes the same file
        p3 = tempname() * ".csv"
        @test write_csv(p3, r) == p3
        @test filter(!startswith("#"), readlines(p3)) == body
        @test readline(write_csv(tempname() * ".csv", simulate(pc; T = 0.01); meta = false)) == "t,x,theta,force"
        @test occursin("KinetusLab.jl $(pkgversion(KinetusLab)) (MuJoCo", head[1])
        @test pkgversion(KinetusLab) == v"1.0.0-beta.4"
    end

    @testset "run provenance (WP32: F193, F195, F196, F199)" begin
        # F193: the hash is the one of the text that was compiled, not of the file later
        dir = mktempdir()
        f = joinpath(dir, "msd_copy.xml")
        cp(joinpath(MODELS, "msd.xml"), f)
        m = load_model(f)
        h0 = bytes2hex(KinetusLab.SHA.sha1(read(f)))
        write(f, replace(read(f, String), "stiffness=\"40\"" => "stiffness=\"400\""))
        r = simulate(Plant(m), step_input(1.0); T = 0.5)
        @test r.info["sha1"] == h0 && m.sha1 == h0
        @test KinetusLab.field(m, :jnt_stiffness)[1] == 40 && maximum(r.y[:, 1]) > 0.02    # k = 40 ran (k = 400: x < 0.005)
        # with_params: the change is logged and written as a `changed:` line; the original is untouched
        p = Plant(load_model(joinpath(MODELS, "msd.xml")))
        p2 = with_params(p; body_mass = "mass" => 1.2, dof_damping = ["x" => 3.0])
        @test isempty(p.model.changes)
        @test p2.model.changes == ["body_mass mass 1.0 → 1.2", "dof_damping x 2.0 → 3.0"]
        r2 = simulate(p2, step_input(1.0); T = 0.2, note = "WP32 check")
        head = filter(startswith("#"), readlines(write_csv(r2, tempname() * ".csv")))
        @test "# changed: body_mass mass 1.0 → 1.2" in head && "# note: WP32 check" in head
        @test any(startswith("# initial state: qpos = [0.0]"), head) && any(startswith("# columns: t [s]"), head)
        set_option!(p2.model, :integrator, :implicitfast)
        @test p2.model.changes[end] == "opt integrator RK4 → implicitfast"
        # seed: the same seed gives the same run, and the header says so
        a = simulate(p, step_input(1.0); T = 0.2, noise = 0.01, seed = 7)
        b = simulate(p, step_input(1.0); T = 0.2, noise = 0.01, seed = 7)
        @test a.y == b.y && a.ym == b.ym && a.info["seed"] == 7
        @test any(l -> occursin("seed 7", l), filter(startswith("#"), readlines(write_csv(a, tempname() * ".csv"))))
        c = simulate(p, step_input(1.0); T = 0.2, noise = 0.01, rng = Random.Xoshiro(7))
        @test c.info["rng"] == "user-supplied (seed not known)"
        @test_throws ArgumentError simulate(p; T = 0.1, noise = 0.01, seed = 1, rng = Random.Xoshiro(1))
        # save_model: the changed model round-trips (A, B to 1e-12)
        fx = joinpath(dir, "saved.xml")
        @test save_model(p2.model, fx) == fx
        l2, l3 = linearize(p2), linearize(Plant(load_model(fx)))
        @test maximum(abs, l2.A - l3.A) < 1e-12 && maximum(abs, l2.B - l3.B) < 1e-12
        @test KinetusLab.field(load_model(fx), :body_mass)[2] == 1.2
        # F278 (RS N6, DY L3): save_model writes where the file came from; load_model reads it back
        txt = read(fx, String)
        @test occursin("<!-- saved by KinetusLab.jl from msd.xml (sha1 $(p2.model.sha1)); changed: body_mass mass 1.0 → 1.2", txt)
        mx = load_model(fx)
        @test startswith(mx.origin, "msd.xml (sha1 $(p2.model.sha1)); changed: body_mass mass 1.0 → 1.2")
        rx = simulate(Plant(mx), step_input(1.0); T = 0.01)
        @test rx.info["origin"] == mx.origin
        @test any(startswith("# model saved from: msd.xml (sha1"), readlines(write_csv(rx, tempname() * ".csv")))
        # F278 (RS N7): the controller and the disturbance are in info and the CSV header
        @test r2.info["controller"] == "function"                            # step_input is a function
        rd = simulate(p, (t, y) -> [1.0]; T = 0.01, disturbance = t -> [0.1])
        @test rd.info["controller"] == "function" && rd.info["disturbance"] == "given (function)"
        @test simulate(p, PID(kp = 1.0, Ts = 0.001); T = 0.01).info["controller"] == "PID"
        @test simulate(p; T = 0.01).info["controller"] == "none"
        @test "# controller: function · input disturbance: given (function)" in readlines(write_csv(rd, tempname() * ".csv"))
        # F278 (DY L5): the log keeps every change and adds what they amount to
        pk = with_params(p; dof_damping = ["x" => 3.0])
        set_param!(pk.model, :dof_damping, "x", 2.0)
        @test length(pk.model.changes) == 2 && KinetusLab.net_change(pk.model.changes) == "none"
        rk = simulate(pk, step_input(1.0); T = 0.01)
        @test rk.info["net change"] == "none" && "# net change: none" in readlines(write_csv(rk, tempname() * ".csv"))
        @test KinetusLab.net_change(["k a 1.0 → 2.0", "opt_gravity [0.0, 0.0, -9.81] → [0.0, 0.0, 0.0]", "k a 2.0 → 3.0"]) ==
              "k a 1.0 → 3.0; opt_gravity [0.0, 0.0, -9.81] → [0.0, 0.0, 0.0]"
        # linearize's temporary settings are not logged as changes
        nlog = length(pk.model.changes); linearize(pk); @test length(pk.model.changes) == nlog
        # F278 (RS N11): times are k·h with h's digits
        rows = filter(l -> !startswith(l, "#"), readlines(write_csv(simulate(p; T = 0.02), tempname() * ".csv")))
        ts = first.(split.(rows[2:end], ','))
        @test "0.009" in ts && "0.017" in ts && all(t -> length(t) <= 5, ts)
        # WP40: an actuator-force sensor is never the default output 1, even when the model lists it first
        xf = tempname() * ".xml"
        write(xf, """<mujoco><worldbody><body><joint name="j" type="slide" axis="1 0 0"/>
            <geom type="box" size=".1 .1 .1" mass="1"/></body></worldbody>
            <actuator><motor name="j_f" joint="j" forcelimited="true" forcerange="-2 2"/></actuator>
            <sensor><actuatorfrc name="j_f_applied" actuator="j_f"/><jointpos name="j_p" joint="j"/>
            <jointvel name="j_v" joint="j"/></sensor></mujoco>""")
        mf = load_model(xf)
        @test output_labels(Plant(mf)) == ["j_p", "j_v", "j_f_applied"]
        @test output_labels(Plant(mf; outputs = ["j_f_applied"])) == ["j_f_applied"]
        # F195: a 20 N command on a ±6 N force limit: u is the command, ua what was applied
        m6 = load_model(joinpath(MODELS, "msd.xml"))
        set_param!(m6, :actuator_forcerange, "F", 6)
        r6 = simulate(Plant(m6), step_input(20.0); T = 0.1)
        @test all(==(20.0), r6.u) && all(==(6.0), r6.ua)
        csv6 = readlines(write_csv(r6, tempname() * ".csv"))
        @test "t,x,F,F (applied)" in csv6
        @test (@test_logs (:info, r"force range") ctrl_range(m6)) == [-6.0 6.0]
        @test ctrl_range(m6; forcerange = false) == [-Inf Inf]
        @test isempty(simulate(p; T = 0.01).ua) == false                 # one output per actuator: recorded
        # F196: limit and actuator keys
        set_param!(m6, :jnt_range, "x", [-0.01, 0.01])
        @test KinetusLab.field(m6, :jnt_limited)[1] == 1 && KinetusLab.field(m6, :jnt_range)[1, :] == [-0.01, 0.01]
        @test maximum(simulate(Plant(m6), step_input(6.0); T = 1.0)["x"]) < 0.02     # the stop holds (soft; free: 0.15+)
        set_param!(m6, :actuator_ctrlrange, "F", [-1, 2])
        @test ctrl_range(m6) == [-1.0 2.0]
        set_param!(m6, :actuator_gainprm, "F", 2.0)
        @test KinetusLab.field(m6, :actuator_gainprm)[1, 1] == 2.0
        @test m6.changes[1] == "actuator_forcerange F [0.0, 0.0] → [-6.0, 6.0]"
        @test_throws ErrorException set_param!(m6, :geom_size, "x", 1.0)
        # F199: the readdlm line of docs/details.md runs in the examples environment
        if HAS_DLM
            path = write_csv(r2, tempname() * ".csv")
            data, names = readdlm(path, ','; header = true, comments = true)
            @test vec(names) == ["t", "x", "F"] && size(data, 1) == length(r2.t) && data[:, 2] == r2.y[:, 1]
        end
    end
end
    @testset "LaTeX labels by default (texlabel)" begin
        @test texlabel("Error_MPC [m]") == raw"Error$_{\mathrm{MPC}}$ [m]"
        @test texlabel("y_tube [m]") == raw"$y_{\mathrm{tube}}$ [m]"
        @test texlabel("t [s]") == raw"$t$ [s]"
        @test texlabel("theta1") == raw"$\theta_{1}$"
        @test texlabel("x1_ref") == raw"$x_{1,\mathrm{ref}}$"
        @test texlabel("Lane_position") == "Lane position"
        @test texlabel("Error_tube [m]") == raw"Error$_{\mathrm{tube}}$ [m]"
        @test texlabel("Error_and_steering") == "Error and steering"
        @test texlabel("Off_path_MPC") == raw"Off path$_{\mathrm{MPC}}$"
        @test texlabel("Shoulder_q") == raw"Shoulder $q$"
        @test texlabel(raw"$\omega$ [rad/s]") == raw"$\omega$ [rad/s]"
    end
end   # "KinetusLab.jl"
