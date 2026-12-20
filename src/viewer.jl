# MuJoCo's own interactive viewer (simulate), shipped next to the library.

"""
    viewer(m::Model)
    viewer(path::AbstractString)

Open the model in MuJoCo's interactive `simulate` viewer (runs in its own window; Julia
carries on). The viewer is looked for next to the loaded MuJoCo library.
"""
function viewer(path::AbstractString)
    dir = dirname(library_path())
    exe = joinpath(isempty(dir) ? "." : dir, Sys.iswindows() ? "simulate.exe" : "simulate")
    isfile(exe) || error("MuJoCo's viewer was not found at $exe")
    run(`$exe $(abspath(path))`; wait = false)
    nothing
end

function viewer(m::Model)
    isempty(m.path) && error("this model was compiled from a string; save the XML to a file and call viewer(path)")
    viewer(m.path)
end
