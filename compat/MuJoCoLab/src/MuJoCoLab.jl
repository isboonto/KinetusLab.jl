# MuJoCoLab is now KinetusLab. This small package keeps scripts and lab sheets that say
# `using MuJoCoLab` working: it re-exports everything KinetusLab exports. New scripts: `using KinetusLab`.
# Old scripts also call the low-level names that KinetusLab 1.0 no longer exports (Model, Data, step!,
# reset!, field, sensor): this package still exports them, so those scripts run unchanged.
module MuJoCoLab

import KinetusLab

const LEGACY = (:Model, :Data, :step!, :reset!, :field, :sensor)

for n in union(names(KinetusLab), LEGACY)
    (n === :KinetusLab || startswith(string(n), "@")) && continue
    @eval const $n = KinetusLab.$n
    @eval export $n
end

function __init__()
    @info "MuJoCoLab is now called KinetusLab: write `using KinetusLab` (this old name keeps working for now)."
end

end
