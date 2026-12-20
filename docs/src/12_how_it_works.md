# How it works

This chapter is for lecturers and for students who want to know where the numbers come from.

## The binding to MuJoCo

KinetusLab.jl calls MuJoCo 4.1.0's C library (`mujoco.dll`) directly with Julia's `ccall`; it needs no other
package. The positions of the fields in MuJoCo's structures (`mjModel`, `mjData`, `mjOption`) are generated from the
KinetusLab app's Rust binding, whose layout is checked against the C compiler. That is why only MuJoCo 4.1.0 is
accepted. `src/layout.jl` lists every field with its offset, type and MuJoCo's description, and `src/shapes.jl` gives
the shape of each array field.

## Simulation

- The physics runs at the model's time step `h` with the model's integrator (RK4 for the package's models).
- The controller runs every `round(Ts/h)` steps. Its output is held in between (zero-order hold).
- MuJoCo's `mj_step` computes the sensors before it integrates. So when the outputs include sensors, `simulate` calls
  `mj_forward` first, and the controller sees y(tₖ) at the current state.
- Without `delay`, u acts in the same step in which it is computed. `delay = n` applies it n controller calls later.
- The inputs are clamped to each actuator's `ctrlrange`, as MuJoCo clamps them; `r.u` records the clamped values and
  `r.ua` the force that was applied.

## Linearisation

`linearize` uses MuJoCo's finite-difference derivatives (`mjd_transitionFD`) of **one explicit Euler step** of the
nonlinear model, whatever integrator the model itself uses:

- implicit damping is off for that step; first-order actuator activations are integrated by Euler too, and
  `actearly` is off (both are restored afterwards);
- then the velocity and activation rows of the step are exactly v⁺ = v + h·q̈(x, u) and act⁺ = act + h·ȧct(x, u),
  so A = (A_d − I)/h and B = B_d/h are the continuous-time Jacobians **without discretisation error**, at any time
  step; the position rows are δq̇ = q̇;
- `Ad`, `Bd` are then the zero-order-hold discretisation of (A, B) over one time step;
- the state is `[δq (tangent space, one per degree of freedom); q̇; act]`;
- the differences are centred, with a step of 1e-6 (`eps`, `centered`).

The app's Linearisation page uses the same method, so the app and Julia give the same A and B. For the cart-pole they
match the hand-derived model to about 1e-9.

## Frequency response

For a periodic excitation (multisine, PRBS), `frf` takes a whole number of periods after a settle time (one period by
default) and computes the Fourier coefficients of the input and the output at the excited frequencies, so there is no
leakage. For a chirp it takes one DFT of the whole record with a rectangular window. The ratio Y/U is the frequency
response. Because the input is held over each physics step, the measured phase lags the continuous model by half a
step, ω·h/2.

## Reproducibility

Every run records how it was made in `r.info`, and `write_csv` writes the same in the file header: package and MuJoCo
versions, the model with the SHA-1 of the MJCF text it was compiled from, every parameter change, h, Ts, the
integrator, the noise and its seed, the delay, the initial state, and the date in UTC. With the same model, the same
settings and the same seed, a run is bit-for-bit repeatable.

## Tests

The package's tests (`julia --project=examples test/runtests.jl` from the package folder) check the linearisation
against hand-derived models, the controllers, the signals and `frf`, the CSV format, the plots, and the link to the
app (a stand-in for the app checks what `connect_lab`, `animate!`, `show!` and the others send). This manual is
tested too: every example in it runs when it is built.
