# KinetusLab.jl

**Run MuJoCo models from Julia, with your own controller in the loop.** This is the Julia package of
[KinetusLab](https://github.com/isboonto/KinetusLab), a free app for learning system modelling and control.

**[Manual (PDF)](docs/KinetusLab.jl-manual.pdf)** ·
[All details](docs/details.md) ·
[Examples](examples) ·
[Report a problem](https://github.com/isboonto/KinetusLab.jl/issues) ·
[♥ Sponsor](https://github.com/sponsors/isboonto)

## Example

Balance an inverted pendulum with LQR, then move the cart to 0.5 m:

```julia
using KinetusLab, ControlSystemsBase, LinearAlgebra, GLMakie

m   = load_model(joinpath(pkgdir(KinetusLab), "models", "cartpole.xml"))
p   = Plant(m; outputs = :state)                       # x, theta and their speeds
lin = linearize(p)                                     # A, B, C, D about upright
K   = lqr(ss(lin), Diagonal([10, 100, 1, 1]), fill(0.1, 1, 1))

ctrl = StateFeedback(K, lin; x_ref = t -> [t < 1 ? 0.0 : 0.5, 0, 0, 0])
r    = simulate(p, ctrl; T = 6, Ts = 0.01, qpos = [0, 0.2])     # the nonlinear model
plot(r; outputs = ["x", "theta"])
```

<img src="docs/figures/cartpole_lqr.png" width="600" alt="Cart position, pole angle and force over 6 seconds: the pole is caught and the cart moves to 0.5 m">

## What you can do

* **Simulate** any MuJoCo model (MJCF file) with a PID, state feedback or your own Julia function as the controller.
* **Linearise** it, and design the controller with
  [ControlSystems.jl](https://github.com/JuliaControl/ControlSystems.jl).
* **Identify** it from data: multisine, PRBS and chirp signals, and the measured frequency response.
* **Plot** with Makie: runs, Bode, margins, Nyquist, root locus, and figures for a paper.
* **Work with the KinetusLab app**: load the models you drew there, and show your simulations in its 3-D view.

## Install

**With KinetusLab (the easy way).** The [KinetusLab setup](https://isboonto.github.io/KinetusLab/) includes Julia, this
package and everything the example needs. Open **Julia Editor** and type `using KinetusLab`.

**In your own Julia** (1.10 or newer, on Windows):

```julia
using Pkg
Pkg.add(url = "https://github.com/isboonto/KinetusLab.jl")
Pkg.add(["ControlSystemsBase", "GLMakie"])             # for the example above
```

The package also needs MuJoCo 4.1.0. It finds the one of an installed KinetusLab by itself; otherwise set
`MUJOCO_LIB` to the full path of `mujoco.dll` ([more](docs/details.md#setup)).

## Documentation

| Read | For |
|---|---|
| [Manual (PDF)](docs/KinetusLab.jl-manual.pdf) | Learning the package step by step, and a reference of every function |
| [Examples](examples) | Seven scripts in the order of a course, from the first simulation to identification |
| [For MATLAB users](docs/details.md#for-matlab-users) | The Julia command for each MATLAB command |
| [All details](docs/details.md) | Every option, the link to the app, how it works and the tests |

In the app, the manual is under *Help ▸ KinetusLab.jl manual*. This package was called `MuJoCoLab.jl` until December
2026; old scripts still work in Julia Editor for now.

## Licence

© 2026 Sudchai Boonto. The code is under the [MIT licence](LICENSE); the manual and the examples are under
[CC BY 4.0](LICENSE-docs.md): share and adapt them, crediting "KinetusLab by Sudchai Boonto". Parts made by others
keep their own licences (MuJoCo: Apache 2.0).
