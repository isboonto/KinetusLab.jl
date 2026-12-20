"""
    KinetusLab

Connect MuJoCo 4.1 models (any MJCF: your own or downloaded robots) to Julia for analysis and
control:

* [`load_model`](@ref), [`KinetusLab.Data`](@ref), [`KinetusLab.step!`](@ref), [`KinetusLab.sensor`](@ref): the
  simulator itself (these generic names are not exported: write them qualified),
* [`Plant`](@ref): a model as a control block with named inputs and outputs,
* [`simulate`](@ref): nonlinear MuJoCo simulation with a Julia controller in the loop (with
  measurement noise and delay if wanted), [`write_csv`](@ref) to save a run,
* [`set_param!`](@ref), [`with_params`](@ref): change masses, damping, gears, gravity for parameter studies,
* [`chirp`](@ref), [`prbs`](@ref), [`multisine`](@ref), [`frf`](@ref): excitation signals and the
  measured frequency response for identification,
* [`linearize`](@ref): A, B, C, D by MuJoCo's finite differences (→ `ss(lin)` with ControlSystemsBase),
* [`PID`](@ref), [`StateFeedback`](@ref), [`DiscreteController`](@ref): ready-made controllers,
* [`viewer`](@ref): open a model in MuJoCo's interactive viewer,
* [`lab_model`](@ref): load a model built in the KinetusLab app,
* [`connect_lab`](@ref): drive the running KinetusLab app (3-D view and plots) from Julia.

The binding is our own (`ccall` into `mujoco.dll`), pinned to MuJoCo 4.1.0.
"""
module KinetusLab

using Libdl
using LinearAlgebra
using Random
using SHA

include("layout.jl")
include("libmujoco.jl")
include("shapes.jl")
include("model.jl")
include("plant.jl")
include("params.jl")
include("simulate.jl")
include("signals.jl")
include("texlabel.jl")
include("ident.jl")
include("csv.jl")
include("closed.jl")
include("linearize.jl")
include("controllers.jl")
include("viewer.jl")
include("labmodels.jl")
include("paramexport.jl")
include("server.jl")
include("link.jl")

# the library is found again in every session: a handle kept in the precompile cache would point
# into the process that precompiled the package
function __init__()
    LIB[] = C_NULL
    LIB_PATH[] = ""
end

# ---- plots: drawn by the Makie extensions (ext/KinetusLabMakieExt.jl, ext/KinetusLabMakieControlExt.jl),
# loaded with `using GLMakie` (windows) or `using CairoMakie` (PDF/SVG). bodeplot, marginplot,
# nyquistplot, rlocusplot and pzmap are ControlSystemsBase's names; these are the others.

"""
    stepplot(sys, T = nothing; kwargs...) -> Figure

Step response of a ControlSystems system (or a `LinearModel`), like MATLAB's `step(sys)`: one
panel per output, t [s]. Needs Makie (`using GLMakie`) and ControlSystemsBase.
"""
function stepplot end

"""
    impulseplot(sys, T = nothing; kwargs...) -> Figure

Impulse response, like MATLAB's `impulse(sys)`. Needs Makie and ControlSystemsBase.
"""
function impulseplot end

"""
    paper_theme(; columns = 1, aspect = 0.62, fontsize = 9) -> Theme

`theme_latexfonts()` sized for a journal column: 3.5 in (252 pt) wide for `columns = 1`, 7.16 in
(516 pt) for 2, with `fontsize`-pt text, when saved with CairoMakie as PDF/SVG. Use
`set_theme!(paper_theme())`, then `save("fig.pdf", fig)`; for a 300 dpi PNG
`save("fig.png", fig; px_per_unit = 300 / 96)`. Needs Makie.
"""
function paper_theme end

export load_library!, mujoco_version, library_path
export load_model, load_model_string, save_model, field_ptr, fieldnames_mj, set_timestep!, set_option!, integrator
export set_param!, with_params
export joint_names, joint_types, actuator_names, sensor_names, body_names, sensor_layout, ctrl_range, state_labels
export sim_time, qpos, qvel, act, ctrl, qacc, sensordata
export set_qpos!, set_qvel!, set_act!, set_ctrl!, set_state!, forward!
export Plant, input_labels, output_labels, output_units, input_units, read_outputs, write_inputs!
export SimResult, simulate, step_input, reset_controller!, write_csv
export chirp, prbs, multisine, period, excited_freqs, instantaneous_frequency, crest_factor, FRF, frf
export LinearModel, linearize
export PID, StateFeedback, DiscreteController, Decentralized, BlockController, tf_rk4!, sample_time
export reference, references, set_reference!, probes, reference_signals
export viewer
export lab_models_dir, lab_models, lab_model, lab_design, lab_controller, lab_linearize, lab_exe, load_controller
export Lab, connect_lab, show_model!, frame!, show!, lab_plot!, status!, animate!, lab_timing, set_sample_time!
export stepplot, impulseplot, paper_theme, texlabel
# Not exported (1.0, U2): the generic low-level names Model, Data, step!, reset!, field, sensor clash
# with ModelingToolkit/SciML/JuMP; write KinetusLab.step!(d, u) etc. (or `import KinetusLab as KL`).

include("precompile.jl")

end
