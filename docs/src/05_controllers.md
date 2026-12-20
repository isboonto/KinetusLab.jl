# Controllers

A controller is anything that `simulate` can call as `u = controller(t, y)`: it gets the time t [s] and the vector
of measured outputs y (in the order of `output_labels(p)`) and returns the vector of inputs u (in the order of
`input_labels(p)`). KinetusLab.jl has the usual controllers built in, and any Julia function works too.

## PID

`PID` is a discrete PID controller in parallel form, with the error e = r − y[output]:

```eq
u = Kp·e + Ki·∫e dt + Kd·(derivative of −y, filtered by 1/(s/N + 1))
```

```julia-norun
PID(; kp, ki = 0, kd = 0, N = 100, r = 0, output = 1, input = 1, ninputs = 1,
      umin = -Inf, umax = Inf, Ts)
```

| Keyword | Meaning |
|---|---|
| `kp, ki, kd` | the gains (negative when the plant gain is negative, as for a pendulum angle) |
| `N` | the derivative filter: `kd·s/(s/N + 1)`, so Tf = 1/N; `N = 0` means no filter |
| `r` | the reference: a number or a function of time `r(t)` |
| `output` | which output is fed back (its position in `output_labels(p)`) |
| `input`, `ninputs` | which input it drives, of how many (the others get 0) |
| `umin, umax` | the output limits; the integrator stops while the output is saturated (anti-windup) |
| `Ts` | the sample time; `simulate` runs the PID every `Ts` |

- The derivative acts on the **measurement**, not on the error, so a step of the reference gives no derivative kick.
- In MATLAB terms this is `pid(Kp, Ki, Kd, 1/N, Ts, 'IFormula', 'ForwardEuler', 'DFormula', 'BackwardEuler')`
  with the derivative on −y: the same loop gain, and a softer set-point response.

**Example: balance the cart-pole.** Pushing the cart in +x tips the pole towards −θ, so the plant gain θ/F is
negative and the gains are negative. The PID runs at 250 Hz (Ts = 4 ms, two physics steps):

```julia-out
using KinetusLab
p = Plant(load_model("models/cartpole.xml"); outputs = ["theta", "x"])
pid = PID(kp = -60, ki = -40, kd = -8, N = 50, r = 0, output = 1,   # output 1 = theta
          Ts = 0.004, umin = -20, umax = 20)
r = simulate(p, pid; T = 5, qpos = [0, 0.15])
r["theta"][end], r["x"][end]
```

```julia
@assert abs(r["theta"][end]) < 0.01 #hide
using CairoMakie #hide
fig = plot(r)
#figure cartpole_pid A PID on the pole angle balances the cart-pole from θ = 0.15 rad. The cart drifts, because nothing feeds back its position x.
```

The pole is balanced, but the cart keeps moving: a feedback of the angle alone cannot hold the cart's position. State
feedback (below) fixes that.

## Your own controller: a function

Any function `(t, y) -> u` is a controller. It must return a vector, one value per input:

```julia-out
pctrl = (t, y) -> [clamp(70 * y[1], -20, 20)]     # y[1] = theta: a P controller (it oscillates)
r2 = simulate(p, pctrl; T = 2, Ts = 0.004, qpos = [0, 0.05])
maximum(abs, r2["theta"])
```

Give `Ts` to `simulate` for a function: it has no sample time of its own, so without `Ts` it runs at every physics
step.

## A controller with memory

A controller that keeps a state (an integrator, an observer, a mode) is a small `mutable struct` that can be called.
Add a method of `reset_controller!`, which `simulate` calls before every run, so a second run starts fresh:

```julia-out
mutable struct MyPI
    kp::Float64
    ki::Float64
    Ts::Float64
    integral::Float64
end
function (c::MyPI)(t, y)
    e = 0.02 - y[1]                    # hold x at 2 cm
    c.integral += e * c.Ts
    [c.kp * e + c.ki * c.integral]
end
KinetusLab.reset_controller!(c::MyPI) = (c.integral = 0.0; nothing)
KinetusLab.sample_time(c::MyPI) = c.Ts            # so simulate runs it every Ts

pm = Plant(load_model("models/msd.xml"))
pi_ctrl = MyPI(50.0, 60.0, 0.01, 0.0)   # closed-loop poles −0.67, −0.66 ± 9.42j: stable
rp = simulate(pm, pi_ctrl; T = 10)
rp["x"][end]
```

```julia
@assert abs(rp["x"][end] - 0.02) < 1e-3 #hide
```

`examples/05_furuta.jl` uses this pattern for a swing-up controller that switches to LQR near upright.

## State feedback and LQR

`StateFeedback(K, lin)` is `u = u_op − K·(x − x_ref)`. The plant must give the whole state, so build it with
`outputs = :state`. Design K with ControlSystemsBase on the linear model, then test it on the nonlinear one:

```julia-out
using ControlSystemsBase, LinearAlgebra
ps = Plant(load_model("models/cartpole.xml"); outputs = :state)
lin = linearize(ps)
K = lqr(ss(lin), Diagonal([10.0, 100.0, 1.0, 1.0]), fill(0.1, 1, 1))
```

```julia-out
ctrl = StateFeedback(K, lin; x_ref = t -> [t < 1 ? 0.0 : 0.5, 0, 0, 0])   # move the cart to 0.5 m at t = 1 s
rs = simulate(ps, ctrl; T = 6, Ts = 0.01, qpos = [0, 0.2])
rs["x"][end], rs["theta"][end]
```

```julia
@assert abs(rs["x"][end] - 0.5) < 0.01 #hide
fig = plot(rs; outputs = ["x", "theta"])
#figure cartpole_lqr LQR state feedback on the nonlinear cart-pole: it catches the pole from 0.2 rad, then moves the cart to x = 0.5 m.
```

!!! warning "The columns of K"
    The columns of K follow the state order of the linear model (`lin.state_names`: here `x, theta, x_dot,
    theta_dot`). `StateFeedback(K, lin)` remembers that order, and `simulate` stops before the run, printing both
    orders, when the plant's outputs differ. A K with the wrong number of columns gives a `DimensionMismatch`.

## Any linear controller

`DiscreteController` runs a linear controller from e = r − y to u. With ControlSystemsBase, give it any transfer
function or state-space model and a sample time; it is discretised with Tustin's method:

```julia-out
s = tf("s")
C = -60 - 40 / s - 8s / (0.01s + 1)          # MATLAB's pid(Kp, Ki, Kd, Tf) written out
pa = Plant(load_model("models/cartpole.xml"); outputs = ["theta"])
rc = simulate(pa, DiscreteController(C, 0.004); T = 3, qpos = [0, 0.1])
rc["theta"][end]
```

!!! note "ControlSystemsBase's pid"
    ControlSystemsBase's `pid(Kp, Ki, Kd; Tf)` is **not** MATLAB's `pid(Kp,Ki,Kd,Tf)`: it filters the whole
    controller with a second-order filter, not only the derivative. For MATLAB's form, write it out as above.

`DiscreteController(A, B, C, D; Ts)` takes a discrete state-space controller directly.

## Several loops (MIMO)

`Decentralized(c1, c2, …)` adds up the commands of several controllers. The usual MIMO PID has one loop per
output/input pair:

```julia-norun
Decentralized(PID(kp = 80, ki = 100, kd = 10, output = 1, input = 1, ninputs = 2, Ts = 0.002),
              PID(kp = 80, ki = 100, kd = 10, output = 2, input = 2, ninputs = 2, Ts = 0.002))
```

## Controllers from a KinetusLab diagram

`BlockController(f, s0)` is a controller with a state vector `s`, reset to `s0` before each run. KinetusLab
writes the signal blocks of a diagram (Sum, Gain, PID, Transfer Fcn, …) as one, so a diagram can run in Julia
with the same result as in the app (chapter 8).

## Sample time, summary

| Controller | Runs every |
|---|---|
| `PID(…; Ts)`, `DiscreteController(…; Ts)`, `BlockController(…; Ts)` | its own `Ts` |
| a function, `StateFeedback` | the `Ts` given to `simulate`, else every physics step |
| your own type | `sample_time(c)` if you define it |

`sample_time(c)` returns a controller's own sample time, or `nothing` when it works at any rate.
