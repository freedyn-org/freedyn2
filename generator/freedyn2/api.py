"""The Python API: a thin layer over the generator (fdgen) and the runtime program freedyn2_run.

A run is what `freedyn2 run` does: read the model, write the runtime model file (.fdm) and the
model plugin, run freedyn2_run in a subprocess, read its result CSV. Nothing here changes the
model or the methods; parameter values are set in the model file's data before validation, as
the viewer's tuned values (fdgen.view.server.apply_overrides).
"""

import copy
import tempfile
from pathlib import Path

import numpy as np

from fdgen import resources
from fdgen.files import model_files
from fdgen.errors import FreeDynError, ModelError, RuntimeNotFoundError, SimulationError


def _runtime(path=None):
    """freedyn2_run, found as by the command line (fdgen.cli.find_runtime)."""
    from fdgen import cli

    if path is not None and not Path(path).is_file():  # given: that one, not the next one found
        raise RuntimeNotFoundError(f"freedyn2_run not found: {path}")
    try:
        return cli.find_runtime(path)
    except FileNotFoundError as e:
        raise RuntimeNotFoundError(str(e)) from None


def _options(end_time=None, step=None, output_step=None, inputs=None, options=()):
    """Runtime options of freedyn2_run (docs/cli.md) from the keywords of run and sweep."""
    out = []
    for flag, value in (("--end-time", end_time), ("--step", step), ("--output-step", output_step)):
        if value is not None:
            out += [flag, repr(float(value))]
    for name, value in (inputs or {}).items():
        out += ["--input", f"{name}={float(value)!r}"]
    return out + [str(o) for o in options]


class Model:
    """A model file (.fd2 or legacy .fds), validated, with parameter values set (overrides).

    name, path, profile, overrides; data: the validated internal model (dict); parameters,
    inputs, solver; bodies, joints, forces, sensors, measures, drivers, outputs: element names.
    """

    def __init__(self, path, profile="v2", overrides=None):
        self.path = Path(path).resolve()
        self.profile = profile
        self.overrides = dict(overrides or {})
        if self.overrides and self.is_fds:
            raise ModelError(f"{self.path.name}: parameter values can be set in .fd2 models only")
        self._data = None

    @property
    def is_fds(self):
        return self.path.suffix.lower() == ".fds"

    @property
    def data(self):
        if self._data is None:
            from fdgen.model import load_yaml, validate

            if self.is_fds:
                from fdgen.fds import load_fds

                self._data = load_fds(self.path, self.profile)
            else:
                raw = load_yaml(self.path)
                if self.overrides:
                    from fdgen.view.server import apply_overrides

                    try:
                        raw = apply_overrides(copy.deepcopy(raw), self.overrides)
                    except (ValueError, KeyError, IndexError, TypeError) as e:
                        raise ModelError(str(e)) from None
                self._data = validate(raw, self.path.parent)
        return self._data

    def _path_of(self, key):
        """The path of a value in the model file: a bare name is a model parameter."""
        if "." in key:
            return key
        if self.is_fds:
            raise ModelError(f"{self.path.name}: parameter values can be set in .fd2 models only")
        names = self.data["parameters"]
        if key not in names:
            raise ModelError(f"no parameter {key!r}; parameters: {', '.join(names) or 'none'} "
                             "(other values: their path, e.g. forces.spring.stiffness)")
        return f"parameters.{key}"

    def with_parameters(self, values=None, **kwargs):
        """A copy with these values set: {name or path: number}; a bare name is a model
        parameter (parameters.<name>), a path any number of the model file
        (forces.spring.stiffness, bodies.rod.position.2)."""
        values = {**(values or {}), **kwargs}
        m = Model(self.path, self.profile, {**self.overrides, **{self._path_of(k): float(v) for k, v in values.items()}})
        m.data  # validate now: errors at the call that caused them
        return m

    @property
    def name(self):
        return self.data["model"]

    @property
    def parameters(self):
        return dict(self.data["parameters"])

    @property
    def inputs(self):
        return dict(self.data.get("inputs") or {})

    @property
    def solver(self):
        return dict(self.data["solver"])

    def _names(self, key):
        section = self.data.get(key) or {}
        return list(section) if isinstance(section, dict) else [e["name"] for e in section]

    bodies = property(lambda self: self._names("bodies"))
    joints = property(lambda self: self._names("joints"))
    forces = property(lambda self: self._names("forces"))
    sensors = property(lambda self: self._names("sensors"))
    measures = property(lambda self: self._names("measures"))
    drivers = property(lambda self: self._names("drivers"))
    outputs = property(lambda self: self._names("outputs"))

    def build(self, workdir):
        """Write <workdir>/<name>.fdm (and compile the model plugin if it needs one); its path."""
        from fdgen.model import write_fdm

        workdir = Path(workdir)
        workdir.mkdir(parents=True, exist_ok=True)
        fdm = workdir / f"{self.name}.fdm"
        write_fdm(self.data, fdm)
        return fdm

    def to_yaml(self, path=None, force=False):
        """Write this .fds model as a YAML model file with the solver settings of its profile
        (freedyn2.convert); its path."""
        if not self.is_fds:
            raise ModelError(f"{self.path.name} is a YAML model already")
        return convert(self.path, path, self.profile, force)

    def run(self, **kwargs):
        """run(self, ...): see freedyn2.run."""
        return run(self, **kwargs)

    def check(self, results=None, **kwargs):
        """check(self, results, ...): see freedyn2.check."""
        return check(self, results, **kwargs)

    def __repr__(self):
        extra = f", overrides={self.overrides}" if self.overrides else ""
        return f"<freedyn2.Model {self.path.name} profile={self.profile}{extra}>"


def load(path, profile="v2", params=None):
    """The model of a .fd2 or legacy .fds file, validated (ModelError if not). profile: for
    .fds models, freedyn2 methods (v2) or the legacy algorithm (legacy). params: values to
    set (Model.with_parameters)."""
    if isinstance(path, Model):
        m = path
    else:
        m = Model(path, profile)
        m.data
    return m.with_parameters(params) if params else m


class Result:
    """The results of one run: channels of the result CSV as numpy arrays.

    r.t, r["rod.R_x"], r.channels, r.to_pandas(); r.csv_path, r.fdm_path, r.workdir, r.log
    (the output of freedyn2_run), r.build_seconds, r.simulation_seconds; r.model (Model).
    A run in a temporary directory keeps it while the Result exists.
    """

    def __init__(self, model, csv_path, fdm_path=None, log="", build_seconds=None, simulation_seconds=None,
                 tmp=None):
        self.model, self.csv_path = model, Path(csv_path)
        self.fdm_path = Path(fdm_path) if fdm_path else None
        self.log, self.build_seconds, self.simulation_seconds = log, build_seconds, simulation_seconds
        self._tmp, self._data = tmp, None  # tmp: a TemporaryDirectory, removed with the last Result in it

    @property
    def workdir(self):
        return self.csv_path.parent

    @property
    def data(self):
        """{channel: numpy array}, with "t"."""
        if self._data is None:
            from fdgen.view.scene import read_results

            self._data = read_results(self.csv_path)
        return self._data

    @property
    def t(self):
        return self.data["t"]

    @property
    def channels(self):
        """The channel names (without t)."""
        return [n for n in self.data if n != "t"]

    def __getitem__(self, name):
        try:
            return self.data[name]
        except KeyError:
            raise KeyError(f"no channel {name!r}; r.channels lists them") from None

    def __contains__(self, name):
        return name in self.data

    def __len__(self):
        return len(self.t)

    def to_pandas(self):
        """A pandas DataFrame, indexed by t (needs pandas)."""
        try:
            import pandas as pd
        except ImportError:
            raise ImportError("Result.to_pandas needs pandas (pip install pandas)") from None
        return pd.DataFrame({n: self.data[n] for n in self.channels}, index=pd.Index(self.t, name="t"))

    def kpi(self, channel, name="max", t0=None, t1=None):
        """A key figure of a channel over t0 <= t <= t1: max, min, max |x|, peak-peak, mean, rms,
        final (fdgen.sweep.kpi)."""
        from fdgen.sweep import KPIS, kpi

        if name not in KPIS:
            raise ValueError(f"no key figure {name!r}; one of {', '.join(KPIS)}")
        return kpi(self.t, self[channel], name, t0, t1)

    def check(self):
        """The checks of the model and these results (freedyn2.check)."""
        return check(self.model, self)

    def eigenvalues(self, time=None):
        """Eigenvalues of the model linearized about the output at time (default: the first),
        fdgen.linearize; the model's bodies must be Lie group bodies (profile v2)."""
        from fdgen.linearize import linearize

        if self.fdm_path is None:
            raise FreeDynError("this result has no runtime model file (.fdm)")
        k = 0 if time is None else int(np.argmin(np.abs(self.t - time)))
        row = {n: v[k] for n, v in self.data.items()}
        lam, _, _ = linearize(self.model.data, self.fdm_path, row)
        return lam

    def __repr__(self):
        return (f"<freedyn2.Result {self.model.name}: t = {self.t[0]:g} .. {self.t[-1]:g} s, {len(self)} outputs, "
                f"{len(self.channels)} channels>")


def _workdir(workdir):
    """(directory, TemporaryDirectory or None): workdir, or a new temporary directory."""
    if workdir is not None:
        Path(workdir).mkdir(parents=True, exist_ok=True)
        return Path(workdir), None
    tmp = tempfile.TemporaryDirectory(prefix="freedyn2_")
    return Path(tmp.name), tmp


def run(model, end_time=None, step=None, output_step=None, params=None, inputs=None, options=(), workdir=None,
        profile="v2", runtime=None):
    """Build and simulate a model (a Model or the path of a .fd2 or .fds file); the Result.

    end_time, step, output_step override the model's solver section; params: values to set
    (Model.with_parameters); inputs: runtime inputs held constant ({name: value}); options:
    further options of freedyn2_run (docs/cli.md), e.g. ["--linear-solver", "dense"].
    workdir: keep the model file, plugin and result CSV there (default: a temporary directory,
    removed with the Result). runtime: path of freedyn2_run (default: as the command line).
    Raises ModelError (model), SimulationError (freedyn2_run failed), RuntimeNotFoundError.
    """
    import time

    from fdgen import cli

    model = load(model, profile, params)
    exe = _runtime(runtime)
    d, tmp = _workdir(workdir)
    t0 = time.perf_counter()
    fdm = model.build(d)
    build_seconds = time.perf_counter() - t0
    csv = d / f"{model.name}.csv"
    try:
        seconds, log = cli.simulate(exe, fdm, csv, _options(end_time, step, output_step, inputs, options))
    except RuntimeError as e:
        raise SimulationError(str(e)) from None
    return Result(model, csv, fdm, log, build_seconds, seconds, tmp)


_run = run  # check(run=...) shadows it


def _identification(model, parameters, measurements, weight, cost, end_time, step, inputs, options, workdir, profile,
                    program):
    """The fdgen.identify.Identification of the arguments of identify / gradient."""
    from fdgen import identify as fid

    model = load(model, profile)
    if model.is_fds:
        raise ModelError(f"{model.path.name}: parameter identification needs a .yaml model")
    if isinstance(parameters, str):
        parameters = [parameters]
    if not isinstance(parameters, dict):
        parameters = {k: None for k in parameters}
    paths = {model._path_of(k): b for k, b in parameters.items()}
    names = dict(zip(paths, parameters))
    terms = list(cost)
    for channel, ref in (measurements or {}).items():
        w = weight.get(channel, 1.0) if isinstance(weight, dict) else weight
        terms.append(("integral", channel, w, ref))
    if not terms:
        raise ValueError("no cost: give measurements ({channel: 'file.csv:column'}) or cost terms")
    opts = list(_options(end_time, step, None, inputs, options))
    try:
        ident = fid.Identification(model.path, paths, terms, opts, model.overrides, workdir, program)
    except FileNotFoundError as e:
        raise RuntimeNotFoundError(str(e)) from None
    return model, ident, names


class Identified:
    """The result of identify: values {name: value} (the names as given), start, cost,
    start_cost, gradient, iterations, evaluations, converged, message, history ([{values, cost,
    gradient}] per evaluation, model-file paths) and model (the Model with the values set)."""

    def __init__(self, model, names, r):
        rename = lambda d: {names[k]: v for k, v in d.items()}
        self.values, self.start, self.gradient = rename(r["values"]), rename(r["start"]), rename(r["gradient"])
        self.cost, self.start_cost = r["cost"], r["start_cost"]
        self.iterations, self.evaluations, self.converged, self.message = (r["iterations"], r["evaluations"],
                                                                         r["converged"], r["message"])
        self.history = r["history"]
        self.model = model.with_parameters(r["values"])

    def __repr__(self):
        vals = ", ".join(f"{k}={v:.6g}" for k, v in self.values.items())
        return f"<freedyn2.Identified {vals}: cost {self.cost:.4g} (start {self.start_cost:.4g}), {self.message}>"


def identify(model, parameters, measurements=None, weight=1.0, cost=(), end_time=None, step=None, inputs=None,
             options=(), max_iter=50, gtol=1e-6, callback=None, workdir=None, profile="v2", program=None):
    """Fit numbers of a model to measurements with the gradient of the discrete adjoint method
    (docs/python-api.md, Parameter identification).

    parameters: names or paths of the numbers (["k", "forces.tire.stiffness"]) or {name:
    (lower, upper)} with bounds (None: none). measurements: {output channel: "file.csv:column"}
    (the csv with the header t,NAME,...; linear between its rows), each a term 0.5 weight
    integral (channel - measured)^2 dt; weight a number or {channel: number}. cost: further terms
    of freedyn2_adjoint, (kind, channel, weight[, reference]). end_time, step, inputs, options as
    for run (inputs over time: options=["--inputs", "u.csv"]). Starts at the values of the model
    (with its params). callback(iteration, values, cost). An Identified."""
    model, ident, names = _identification(model, parameters, measurements, weight, cost, end_time, step, inputs,
                                          options, workdir, profile, program)
    cb = (lambda k, v, f: callback(k, {names[p]: x for p, x in v.items()}, f)) if callback else None
    return Identified(model, names, ident.run(max_iter=max_iter, gtol=gtol, callback=cb))


def gradient(model, parameters, measurements=None, weight=1.0, cost=(), end_time=None, step=None, inputs=None,
             options=(), workdir=None, profile="v2", program=None):
    """The cost (as for identify) at the model's values and its gradient: (cost, {name: dcost/dvalue}),
    one simulation forward and backward. For an optimizer of your own."""
    model, ident, names = _identification(model, parameters, measurements, weight, cost, end_time, step, inputs,
                                          options, workdir, profile, program)
    J, g = ident.evaluate(ident.start)
    return J, {names[p]: float(x) for p, x in zip(ident.paths, g)}


class Optimized:
    """The result of optimal_control: t (the grid), controls {name: values at t}, start, cost,
    start_cost, end_time (where the cost ends: the end condition's crossing, else the run's end), iterations, evaluations, converged, message, history ([{cost, tracking,
    regularization}] per evaluation) and inputs_file (the controls as an inputs file: run the model
    with them by freedyn2.run(model, options=["--inputs", r.inputs_file]))."""

    def __init__(self, r, inputs_file):
        self.t, self.controls, self.start = r["t"], r["controls"], r["start"]
        self.cost, self.start_cost, self.end_time = r["cost"], r["start_cost"], r["end_time"]
        self.iterations, self.evaluations, self.converged, self.message = (r["iterations"], r["evaluations"],
                                                                         r["converged"], r["message"])
        self.history, self.inputs_file = r["history"], inputs_file

    def __repr__(self):
        return (f"<freedyn2.Optimized {', '.join(self.controls)} at {len(self.t)} points: cost {self.cost:.4g} "
                f"(start {self.start_cost:.4g}), end time {self.end_time:.6g}, {self.message}>")


def optimal_control(model, controls, targets=None, weight=1.0, cost=(), grid=None, points=None, effort=None,
                    smoothness=None, end=None, time_weight=0.0, end_time=None, step=None, inputs=None, options=(),
                    max_iter=200, gtol=1e-6, callback=None, workdir=None, profile="v2", program=None):
    """Runtime inputs over time that minimize a cost, with the gradient of the discrete adjoint
    method (docs/python-api.md, Optimal control).

    controls: names of runtime inputs of the model, or {name: {start, lower, upper, scale}}
    (start a number or the values at the grid points; default the input's value). The controls are
    linear between the points of grid (seconds; or points equally spaced points from 0 to the end
    time). targets: {output channel: "file.csv:column" or a number}, each a term 0.5 weight integral
    (channel - target)^2 dt (weight a number or {channel: number}); cost: further terms (kind,
    channel, weight[, reference]) with kind integral or final. effort, smoothness: regularization
    0.5 w integral u^2 dt, 0.5 w integral u'^2 dt per control (a number or {name: number}).
    Time-optimal control: end=(channel, value) ends the cost where the channel first crosses the
    value (a finish line), time_weight weighs that time; ("penalty", channel, weight, lower, upper[,
    linear]) in cost keeps a channel within bounds. end_time (the latest end), step, inputs,
    options as for run. callback(iteration, {name: values}, cost). An
    Optimized."""
    import numpy as np

    from fdgen import control

    model = load(model, profile)
    if model.is_fds:
        raise ModelError(f"{model.path.name}: optimal control needs a .fd2 model")
    terms = list(cost)
    for channel, ref in (targets or {}).items():
        w = weight.get(channel, 1.0) if isinstance(weight, dict) else weight
        terms.append(("integral", channel, w, ref))
    if not terms and not time_weight:
        raise ValueError("no cost: give targets ({channel: 'file.csv:column' or a number}), cost terms or time_weight")
    if grid is None:
        if not points:
            raise ValueError("give the time grid of the controls: grid (seconds) or points")
        grid = np.linspace(0.0, float(end_time if end_time is not None else model.solver["end_time"]), int(points))
    opts = list(_options(end_time, step, None, inputs, options))
    try:
        oc = control.OptimalControl(model.path, controls, terms, grid, effort, smoothness, opts, model.overrides,
                                    workdir, program, end, time_weight)
    except FileNotFoundError as e:
        raise RuntimeNotFoundError(str(e)) from None
    r = oc.run(max_iter=max_iter, gtol=gtol, callback=callback)
    inputs_file = control.write_inputs(oc.workdir / "optimal_controls.csv", r["t"], r["controls"])
    return Optimized(r, str(inputs_file))


class Report:
    """The checks of a model (and its results): summary, findings, references; passed: no
    errors and no failed references; str(report): the text of freedyn2 check."""

    def __init__(self, model_report, results_report=None):
        self.model_report, self.results_report = model_report, results_report
        self.summary = model_report["summary"]
        self.findings = model_report["findings"] + (results_report["findings"] if results_report else [])
        self.references = (results_report or model_report).get("references") or []

    @property
    def passed(self):
        return not any(e.get("severity") == "error" or e.get("passed") is False
                       for e in self.findings + self.references)

    def __str__(self):
        from fdgen.checks import report_text

        return report_text(self.model_report, self.results_report)

    def __repr__(self):
        return f"<freedyn2.Report {'passed' if self.passed else 'FAILED'}: {len(self.findings)} findings, " \
               f"{len(self.references)} references>"


def check(model, results=None, run=False, profile="v2", **run_kwargs):
    """The checks of a model (fdgen.checks): plausibility and the references of its `checks`
    section; with results (a Result, the path of a result CSV) or run=True (simulate it first,
    run_kwargs as freedyn2.run) also of the results. A Report."""
    from fdgen.checks import check_model, check_results

    model = load(model, profile)
    if run:
        results = _run(model, **run_kwargs)
    data = None
    if isinstance(results, Result):
        data = results.data
    elif results is not None:
        from fdgen.view.scene import read_results

        data = read_results(results)
    return Report(check_model(model.data), check_results(model.data, data) if data is not None else None)


def sweep(model, parameter, values, jobs=None, end_time=None, step=None, output_step=None, params=None, inputs=None,
          options=(), workdir=None, runtime=None, strict=True):
    """Simulate a .fd2 model with one value (a parameter name or path, as Model.with_parameters)
    set to each of values, in parallel (jobs processes, default: one per core; fdgen.sweep).
    params: further values for all runs. The Results in the order of values; a failed value
    raises SimulationError (strict) or gives None."""
    from fdgen.sweep import run_sweep

    model = load(model, params=params)
    if model.is_fds:
        raise ModelError(f"{model.path.name}: sweeps need a .fd2 model")
    path = model._path_of(parameter)
    values = [float(v) for v in values]
    exe = _runtime(runtime)
    d, tmp = _workdir(workdir)
    out = run_sweep(model.path, path, values, exe, d, overrides=model.overrides,
                    options=_options(end_time, step, output_step, inputs, options), jobs=jobs)
    failed = [r for r in out if isinstance(r, str)]
    if failed and strict:
        raise SimulationError(f"sweep of {path}: {len(failed)} of {len(values)} values failed:\n" + "\n".join(failed))
    results = []
    for v, r in zip(values, out):
        if isinstance(r, str):
            results.append(None)
            continue
        fdm = next(iter(sorted(Path(r).parent.glob("*.fdm"))), None)
        results.append(Result(Model(model.path, model.profile, {**model.overrides, path: v}), r, fdm, tmp=tmp))
    return results


def convert(path, output=None, profile="v2", force=False):
    """Write a legacy .fds model as a YAML model file, as `freedyn2 convert` (fdgen.convert):
    output (default: next to the .fds, .fd2; a directory: <name>.fd2 in it), profile: the
    solver settings and bodies of that profile, so the YAML runs as the .fds with it; force:
    overwrite. The path of the YAML file; ModelError if a part of the model cannot be written."""
    from fdgen.convert import convert as convert_fds

    return convert_fds(path.path if isinstance(path, Model) else path, output, profile, force)


def examples():
    """{name: path} of the example models (.fd2) that come with FreeDyn (freedyn2 examples)."""
    base = resources.path("examples")
    return {p.relative_to(base).with_suffix("").as_posix(): p for p in model_files(base)}


def example_path(name):
    """The path of an example: a name of examples() (pendulum, scaling/...) or a file below
    examples/ (compare/pendulum.fds)."""
    found = examples()
    if name in found:
        return found[name]
    p = resources.path("examples") / name
    if p.is_file():
        return p
    raise ModelError(f"no example {name!r}; freedyn2.examples() lists them")


def version():
    """The version (fdgen.__version__: pyproject.toml from the sources, else the installed package)."""
    from fdgen import __version__

    return __version__
