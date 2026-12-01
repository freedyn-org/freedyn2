# Python API

`import freedyn2` loads, runs, checks and sweeps models from Python; results come as numpy
arrays. It does what the [command line](cli.md) does: read the model (`.fd2` or a legacy
`.fds`), write the runtime model file, compile the model plugin if the model needs one, run
`freedyn2_run` in a subprocess and read its result CSV. The package comes with
`pip install freedyn2`; from the sources, `PYTHONPATH=generator` and a built `build/freedyn2_run`.

```python
import freedyn2

m = freedyn2.load("model.fd2")                 # validated; ModelError if not
m.name, m.parameters, m.bodies, m.joints, m.forces

r = freedyn2.run(m, end_time=2, step=1e-3, params={"k": 2e4})
r.t                                             # numpy array
r["rod.R_x"]                                    # a channel (docs: result channels)
r.channels                                      # their names, without t
r.kpi("rod.R_z", "peak-peak", t0=1.0)           # max, min, max |x|, peak-peak, mean, rms, final
r.to_pandas()                                   # a DataFrame indexed by t (needs pandas)
r.csv_path, r.log, r.simulation_seconds
```

## Functions

| | |
|---|---|
| `load(path, profile="v2", params=None)` | the `Model` of a `.fd2` or `.fds` file; `profile="legacy"`: `.fds` models with the legacy algorithms |
| `run(model, end_time=, step=, output_step=, params=, inputs=, options=, workdir=, profile=, runtime=)` | build and simulate a `Model` or a path; a `Result` |
| `check(model, results=None, run=False, **run_kwargs)` | the [checks](reference/checks.md) of the model, and of its results (a `Result`, a CSV path, or `run=True`); a `Report` |
| `sweep(model, parameter, values, jobs=None, **run_kwargs)` | one value over several, simulated in parallel; a list of `Result` |
| `identify(model, parameters, measurements, weight=1, cost=(), end_time=, step=, inputs=, options=, max_iter=50, callback=)` | fit numbers of the model to measurements ([below](#parameter-identification)); an `Identified` |
| `gradient(model, parameters, measurements, ...)` | the cost of `identify` and its gradient, `(cost, {name: dcost/dvalue})`: one simulation forward and backward |
| `optimal_control(model, controls, targets=None, weight=1, cost=(), grid=, points=, effort=, smoothness=, max_iter=200, ...)` | runtime inputs over time that minimize a cost ([below](#optimal-control)); an `Optimized` |
| `convert(path, output=None, profile="v2", force=False)` | write a legacy `.fds` model as a YAML model file, as [`freedyn2 convert`](cli.md#convert); its path |
| `examples()`, `example_path(name)` | the example models: `{name: path}`; the path of one (`"quarter_car"`, `"compare/pendulum.fds"`) |
| `__version__` | the version |

- `params`: `{name: value}` sets values of the model file before it is validated, as the
  viewer's tuning sliders do. A bare name is a model parameter (`parameters` section), a path
  any number of the file: `"forces.spring.stiffness"`, `"bodies.rod.position.2"`. `.fd2`
  models only. `m.with_parameters({...})` gives the changed model; `m` stays as it is.
- `end_time`, `step`, `output_step` override the model's `solver` section, `inputs`
  (`{name: value}`) sets [runtime inputs](reference/model-file.md#runtime-inputs), `options`
  passes further [runtime options](cli.md#runtime-options), e.g. `["--linear-solver", "dense"]`.
- `workdir`: keep the model file, plugin and result CSV there. By default a run goes into a
  temporary directory that is removed with its `Result`.
- `runtime`: the `freedyn2_run` to use; by default found as by the command line (the
  installed one, `FREEDYN2_RUN`, `build/freedyn2_run`, the PATH).

`Model.to_yaml(path=None, force=False)` writes a `.fds` model (loaded with its `profile`) as
a YAML file, as `convert`:

```python
m = freedyn2.load("crank.fds", profile="legacy")
y = m.to_yaml("crank.fd2")                     # runs as crank.fds with --profile legacy
r = freedyn2.run(y)
```

`Result.check()` checks the run, `Result.eigenvalues(time=None)` linearizes the model about
the output at `time` (the first by default, Lie group bodies), as the viewer's eigenmodes.

Errors are exceptions: `ModelError` (invalid model, unknown parameter; a `ValueError`),
`SimulationError` (`freedyn2_run` failed; the message holds its output),
`RuntimeNotFoundError` (a `FileNotFoundError`); `FreeDynError` is the base of all three.

## In Jupyter

```python
import freedyn2
import matplotlib.pyplot as plt

path = freedyn2.example_path("quarter_car")
m = freedyn2.load(path)
print(m.parameters)

r = freedyn2.run(m, end_time=3)
plt.plot(r.t, r["body.R_z"], label="body")
plt.plot(r.t, r["wheel.R_z"], label="wheel")
plt.xlabel("t [s]"); plt.ylabel("z [m]"); plt.legend()

print(freedyn2.check(m, r))                     # the text of freedyn2 check
r.to_pandas().describe()
```

`freedyn2 examples quarter_car` copies the example next to the notebook to change it; the
[viewer](viewer.md) (`freedyn2 view model.fd2`) shows the same model in 3D.

## Parameter studies

`sweep` builds the model once per value and runs the simulations in parallel (`jobs`, default
one per core), as the viewer's sweep:

```python
import numpy as np
import freedyn2

path = freedyn2.example_path("forced_oscillator")
values = np.linspace(100, 800, 8)
runs = freedyn2.sweep(path, "k", values, end_time=5, params={"d": 2.0})
amplitude = [r.kpi("mass.R_z", "max |x|", t0=3.0) for r in runs]
```

A value that fails raises `SimulationError` naming each failed value; with `strict=False` it
gives `None` in its place. For more than one value at a time, a loop over `run` with `params`
does it, one run after the other:

```python
for k in (1e4, 2e4):
    for d in (500, 1000):
        r = freedyn2.run(path, params={"k": k, "d": d}, end_time=5)
```

## Parameter identification

`identify` fits numbers of a model to measured curves. It needs `freedyn2_adjoint` (built with
the runtime): the gradient of the cost comes from the discrete adjoint method, one simulation
forward and one backward per evaluation, however many numbers are fitted, and it is exact for the
computed motion (not a difference quotient).

```python
import freedyn2

fit = freedyn2.identify(
    "quarter_car.fd2",
    {"k_spring": (1000, None), "c_damper": (10, None)},        # names or paths, (lower, upper) bounds
    {"body.R_z": "measured.csv:z_body", "wheel.R_z": "measured.csv:z_wheel"},
    weight=1e4, end_time=1.5)
fit.values        # {'k_spring': 30000.0, 'c_damper': 1500.0}
fit.cost, fit.start_cost, fit.iterations, fit.evaluations, fit.converged, fit.message
fit.model         # the Model with the fitted values: freedyn2.run(fit.model)
```

- **Measurements**: `{output channel: "file.csv:column"}`; the CSV has the header `t,NAME,...` and is
  taken linear between its rows. Each gives the cost `0.5 weight integral (channel - measured)^2 dt`
  over the simulated time; `weight` is one number or `{channel: number}` (e.g. one over the
  variance of the sensor). A measurement sampled more coarsely than the time step is interpolated:
  the fit then reproduces the interpolated curve, not the samples.
- **Parameters**: a bare name is a model parameter, a path any number of the model file
  (`"forces.spring.stiffness"`, `"bodies.arm.position.2"`), as for `params`. Numbers used in
  formulas, force laws written as expressions and positions of bodies or joint points all work; a
  number that moves a body or a joint point moves both consistently, so the gradient stays exact.
- **Optimizer**: projected L-BFGS within the bounds (no dependencies), in the numbers divided by
  their start values. A run that fails (a value far off) shortens the step. It stops when the
  projected gradient has fallen to `gtol` of its start value or the cost no longer changes.
- **Further cost terms** (`cost=[(kind, channel, weight, reference)]`): `kind` is `integral` or
  `final` (the value at the end time), the reference a number or `"file.csv:column"`, e.g.
  `("final", "arm.R_z", 10.0, 0.5)`.
- `gradient(...)` gives the cost and its gradient at the model's values, for an optimizer of your
  own.

Not yet: initial velocities that do not fit the joints (the runtime projects them, and that
projection is not differentiated), and numbers that change the structure of the model (a count, a
switch). Design: [architecture,
Discrete adjoint](architecture.md#discrete-adjoint).

## Optimal control

`optimal_control` finds runtime inputs of a model (its `inputs` section) over time that minimize a
cost: a force that moves a load along a path, a torque that brings an arm to rest. The inputs are
linear between the points of a time grid, and their values there are the unknowns; each evaluation
is one simulation forward and one backward (`freedyn2_adjoint`), however many values there are.
The gradient comes from the runtime for the grid points directly, so the step size control may take
other steps in every iteration.

The overhead crane of Lauss et al. (`freedyn2 examples overhead_crane`): the cart force `F` and
the rope force `T` move the load 5 m along and 3 m up in 3 s, along a path given by its
accelerations:

```python
import freedyn2

r = freedyn2.optimal_control(
    "overhead_crane.fd2",
    {"F": {"scale": 100}, "T": {"scale": 100}},      # inputs; start, lower, upper, scale
    cost=[("integral", "load.Rddot_x", 2.0, "path.csv:ax"),
          ("integral", "load.Rddot_z", 2.0, "path.csv:az"),
          ("final", "load.Rddot_x", 0.2, "path.csv:ax"),
          ("final", "load.Rddot_z", 0.2, "path.csv:az")],
    points=61)                                        # or grid=[0, 0.05, ...] in seconds
r.t, r.controls["F"], r.controls["T"]                 # the controls at the grid points
r.cost, r.start_cost, r.iterations, r.message
freedyn2.run("overhead_crane.fd2", options=["--inputs", r.inputs_file])   # the motion with them
```

From `F = 0` and `T = m g` (the load at rest) the cost falls from 44 to 1e-5 in 300 iterations
(7 s). The controls are those of the inverse dynamics of the crane (it is flat: the path of the
load gives both forces): the cart force (up to 508 N) to 2.4 N and the rope force (840 to 1390 N) to
0.7 N, apart from the first grid points. A cost of positions and velocities instead of
accelerations (the paper's first version) gives the same controls.

- **Controls**: names, or `{name: {start, lower, upper, scale}}`. `start` is a number or the values
  at the grid points (default: the input's value in the model file); `lower`, `upper` bound every
  point; `scale` is the magnitude the optimizer works in (default: half the range of the bounds,
  else the largest start value, else 1). Other inputs over time: `options=["--inputs", ...]` is
  not combined with the controls yet; give them as `inputs={name: value}` (constant).
- **Cost**: `targets={channel: "file.csv:column" or number}` gives the terms `0.5 weight integral
  (channel - target)^2 dt`; `cost=[(kind, channel, weight, reference)]` further terms, `kind`
  `integral` or `final`. Every output channel can be used, accelerations and constraint forces
  included. `effort` (`0.5 w integral u^2 dt`) and `smoothness` (`0.5 w integral u'^2 dt`)
  regularize, per control a weight (`{name: w}`) or one for all.
- The optimizer is that of `identify`.

### Time-optimal control

With `end=(channel, value)` the cost ends where the channel first crosses the value (a finish
line, a target position) instead of at the end of the run, and `time_weight` puts that time into the
cost (Eichmair, Lauss, Oberpeilsteiner, Nachbagauer, Steiner: time-optimal control of a racing
vehicle by the adjoint gradient). The time of the crossing is interpolated linearly between the two
steps around it, so it changes smoothly with the controls, and the gradient includes how it moves.
State constraints are penalties, `("penalty", channel, weight, lower, upper[, linear])` in `cost`:
nothing inside `[lower, upper]`, `0.5 d^2` at a distance `d` outside, linear from `d = linear`
(the track of a race car, a speed limit); bounds of the controls are bounds.

A sled of 1 kg on a rail with `|F| <= 1 N`, to `x = 1 m`, arriving (nearly) at rest:

```python
r = freedyn2.optimal_control(
    "sled.fd2", {"F": {"lower": -1, "upper": 1, "start": 0.5}},
    cost=[("final", "sled.Rdot_x", 10.0, 0.0)],      # 0.5 * 10 * v^2 at the end
    end=("sled.R_x", 1.0), time_weight=1.0,           # J = t_end + ...
    points=31)
r.end_time       # 1.916 s (the exact optimum of this cost: 1.913 s)
r.controls["F"]  # +1 to 1 s, then -1: bang-bang
```

The run must reach the end: the model's end time (or `end_time=`) is the latest end, and the grid
should cover it; a start that does not reach it is an error, a step of the optimizer that does not
is shortened. Bang-bang solutions take many iterations with a gradient method: here 62 (6 s); with
the velocity at the end weighted ten times more and 61 points about 1500 (150 s), as the race car of
the paper took 634 and 1300.

## What it is not

The API runs whole simulations: `freedyn2_run` is a separate program, a run is a subprocess
and the results are read from its CSV file. There is no step-by-step control yet (advance one
step, read the state, set an input, go on); between runs, runtime inputs over time
(`options=["--inputs", "inputs.csv"]`) are the way to drive a model. A binding of the runtime
to Python, for co-simulation and control loops, is planned; this API is meant to stay the
same with it.
