# About this manual

KinetusLab.jl is the Julia package of KinetusLab, the teaching program of the System Modelling course. With it you
**build or load the physical part of a system as a MuJoCo model, and do the control in Julia**: simulate, linearise,
design a controller, run it on the nonlinear model, identify the frequency response, and plot the results.

This manual is for students who use the package for the first time and for lecturers who prepare labs with it.
Read chapters 1 to 6 in order: each builds on the one before. The later chapters can be read when you need them.

| Chapter | What you learn |
|---|---|
| 1 Getting started | Open Julia Editor or a Julia REPL, load the package, run the first script |
| 2 Models and plants | Load an MJCF model, turn it into a block with inputs and outputs, change its parameters |
| 3 Simulation | Run the nonlinear model with or without a controller, read and save the results |
| 4 Linear models | Linearise about an operating point: A, B, C, D, poles and transfer functions |
| 5 Controllers | PID, your own controller, state feedback (LQR), any linear controller, MIMO loops |
| 6 Frequency response and identification | Excitation signals (multisine, PRBS, chirp) and the measured Bode plot |
| 7 Plots | Figures with Makie, MATLAB-style plots, figures for reports and papers |
| 8 Working with the KinetusLab app | Show runs in the app's 3-D view, use models built in the app |
| 9 For MATLAB users | The Control System Toolbox commands and their Julia equivalents |
| 10 Low-level MuJoCo access | Step the simulation yourself, read any MuJoCo field |
| 11 Troubleshooting | Common messages and what to do |
| 12 How it works | The binding, the linearisation method and the timing of the loop |
| 13 Stable API | The names frozen for 1.x, and `import KinetusLab as KL` next to ModelingToolkit |
| Function reference | Every exported function, from its built-in help |

**How to read the examples.** Every example in this manual was run when the manual was built, with the version of
the package named on the cover. A code box is followed by a lighter box with what Julia printed:

```julia-out
1 + 1
```

A dashed code box needs the KinetusLab app or a window, so it was not run when the manual was built.

**Conventions.** The same as the app's:

- SI units everywhere, written in square brackets: `θ [rad]`, `F [N]`, `t [s]`.
- Frequencies ω in rad/s, magnitudes in dB, phases in degrees. Only the excitation signals of chapter 6 and `frf` use Hz
  (cycles per second), as MATLAB's `idinput` and `chirp` do; ω = 2π·f (`frf` also takes `w = …` in rad/s, and `G.w`
  gives its frequencies in rad/s).
- Negative feedback with the error **e = r − y**.
- The state of a model is `x = [q; q̇; act]`: the joint positions, the joint velocities, then the actuator activations,
  in the order MuJoCo lists them.
- Names follow MATLAB and the textbooks where they can: `linearize`, `step`, `bode`, `margin`, `lqr`.

**Help inside Julia.** Type `?` and a name in the REPL or in Julia Editor's command window (for example `?simulate`)
to see the same text as in the function reference at the end of this manual.
