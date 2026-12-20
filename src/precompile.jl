# Precompile workload: the calls a first script makes (a model, a Plant, simulate with PID / state
# feedback / an input signal, linearize, the test signals), compiled when the package is precompiled
# (at install), so a student's first run starts in about a second instead of several.
# It needs the MuJoCo library at precompile time (the installer sets MUJOCO_LIB); without it only the
# pure-Julia parts are compiled.

using PrecompileTools: @setup_workload, @compile_workload

@setup_workload begin
    xml = """
    <mujoco model="precompile">
      <option timestep="0.002"/>
      <worldbody>
        <body name="cart"><joint name="x" type="slide" axis="1 0 0"/><geom type="box" size=".1 .1 .1" mass="1"/>
          <body name="pole"><joint name="theta" type="hinge" axis="0 1 0"/><geom type="capsule" fromto="0 0 0 0 0 .5" size=".02" mass=".1"/></body>
        </body>
      </worldbody>
      <actuator><motor name="force" joint="x"/></actuator>
      <sensor><jointpos name="xpos" joint="x"/><jointpos name="theta" joint="theta"/></sensor>
    </mujoco>"""
    @compile_workload begin
        chirp(; f0 = 0.1, f1 = 10.0, T = 1.0)
        prbs(5; Ts = 0.01)
        multisine([1.0, 2.0])
        texlabel("Error_MPC [m]")
        if (try load_library!(); true catch; false end)
            let m = load_model_string(xml)
                p = Plant(m)
                simulate(p; T = 0.02)
                simulate(p, step_input(1.0); T = 0.02)
                simulate(p, PID(kp = 10.0, kd = 1.0, Ts = 0.01); T = 0.02)
                linearize(p)
                ps = Plant(m; outputs = :state)
                lin = linearize(ps)
                simulate(ps, StateFeedback(zeros(1, length(lin.x_op)), lin); T = 0.02)
            end
        end
    end
end
