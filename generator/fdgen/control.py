"""Optimal control: runtime inputs over time that minimize a cost, with the gradient of the discrete
adjoint method (freedyn2_adjoint, fdgen.adjoint).

  OptimalControl(model_path, controls, cost, grid, ...)  the problem
      .evaluate(U) -> (cost, gradient)                    one simulation forward and backward
      .run(max_iter=..) -> dict                           the optimization (fdgen.identify.minimize)
  write_inputs(path, t, {name: values})                   an inputs file of freedyn2_run

The controls are runtime inputs of the model (its `inputs` section), linear between the points of
the time grid (the inputs file of freedyn2_run, --inputs). The unknowns are their values at the
grid points; the gradient with respect to them comes from the runtime (the input at a state is
linear in two rows of the file), so it does not depend on the step sizes of the integration:
no interpolation of gradients between discretizations is needed when the step size control
changes the steps from one iteration to the next.

The cost is that of freedyn2_adjoint (terms (kind, channel, weight[, reference])) plus, per
control, an effort 0.5 w integral u^2 dt and a smoothness 0.5 w integral (du/dt)^2 dt of the
piecewise linear control (exact integrals).
"""

import math
from pathlib import Path

import numpy as np

from . import adjoint
from .identify import ModelRuns, minimize


def write_inputs(path, t, controls):
    """The inputs file (header t,NAME,...) of the controls {name: values at t}."""
    names = list(controls)
    data = np.column_stack([np.asarray(t, dtype=float)] + [np.asarray(controls[n], dtype=float) for n in names])
    np.savetxt(path, data, delimiter=",", header=",".join(["t", *names]), comments="", fmt="%.17g")
    return Path(path)


def _per_control(value, names, default):
    if value is None:
        return {n: default for n in names}
    if isinstance(value, dict):
        return {n: value.get(n, default) for n in names}
    return {n: value for n in names}


def regularization(t, U, effort, smoothness):
    """0.5 sum_i (effort_i integral u_i^2 dt + smoothness_i integral u_i'^2 dt) of the piecewise
    linear controls (columns of U at the points t) and its gradient with respect to U."""
    dt = np.diff(t)
    R, G = 0.0, np.zeros_like(U)
    for i in range(U.shape[1]):
        u, a, b = U[:, i], U[:-1, i], U[1:, i]
        if effort[i]:
            R += 0.5 * effort[i] * np.sum(dt / 3 * (a * a + a * b + b * b))
            G[:-1, i] += 0.5 * effort[i] * dt / 3 * (2 * a + b)
            G[1:, i] += 0.5 * effort[i] * dt / 3 * (a + 2 * b)
        if smoothness[i]:
            du = np.diff(u)
            R += 0.5 * smoothness[i] * np.sum(du * du / dt)
            G[:-1, i] -= smoothness[i] * du / dt
            G[1:, i] += smoothness[i] * du / dt
    return R, G


class OptimalControl(ModelRuns):
    """Inputs of a model over the time grid (seconds) that minimize the cost.

    controls: names of inputs, or {name: {start, lower, upper, scale}} (start: a number or the
    values at the grid points, default the input's default value; scale: the magnitude for the
    optimizer, default from the bounds or the start). cost: terms of freedyn2_adjoint (references
    "file.csv:column" relative to the model file; ("penalty", channel, weight, lower, upper[,
    linear]) a state constraint). effort, smoothness: weights of the regularization, a number or
    {name: number}. options: of freedyn2_adjoint (--end-time, --step, --adaptive ...).

    Time-optimal control (free end time, Eichmair et al.): end = (channel, value) ends the cost
    where the channel first crosses the value (the finish line), time_weight the weight of that end
    time in the cost. The run must reach it: its end time (end_time of the model or --end-time) is
    the latest end, and the grid should cover it. A run that does not reach the end counts as a
    failed evaluation (the optimizer takes a shorter step)."""

    def __init__(self, model_path, controls, cost, grid, effort=None, smoothness=None, options=(), overrides=None,
                 workdir=None, program=None, end=None, time_weight=0.0, lock=None):
        cost = list(cost)
        if end is not None:
            channel, value = end
            cost.append(("end", channel, float(value)))
        if time_weight:
            cost.append(("time", float(time_weight)))
        super().__init__(model_path, cost, options, overrides, workdir, program, lock)
        if isinstance(controls, (list, tuple, str)):
            controls = {c: {} for c in ([controls] if isinstance(controls, str) else controls)}
        self.names = list(controls)
        if not self.names:
            raise ValueError("no controls")
        self.t = np.asarray(grid, dtype=float)
        if self.t.ndim != 1 or len(self.t) < 2 or np.any(np.diff(self.t) <= 0):
            raise ValueError("the time grid must increase, with two points at least")
        self.fdm = self.build(self.workdir / "model", adjoint_plugin=True)  # once: the controls are inputs
        declared = self._declared_inputs()
        n = len(self.t)
        self.start = np.zeros((n, len(self.names)))
        self.lower = np.full_like(self.start, -math.inf)
        self.upper = np.full_like(self.start, math.inf)
        self.scale = np.ones(len(self.names))
        for i, name in enumerate(self.names):
            if name not in declared:
                raise ValueError(f"the model has no input {name!r}; inputs: {', '.join(declared) or 'none'}")
            c = controls[name] or {}
            self.start[:, i] = np.broadcast_to(np.asarray(c.get("start", declared[name]), dtype=float), (n,))
            lo, hi = c.get("lower"), c.get("upper")
            if lo is not None:
                self.lower[:, i] = lo
            if hi is not None:
                self.upper[:, i] = hi
            if "scale" in c:
                self.scale[i] = float(c["scale"])
            elif lo is not None and hi is not None:
                self.scale[i] = max(0.5 * (hi - lo), 1e-300)
            else:
                self.scale[i] = max(np.max(np.abs(self.start[:, i])), 1.0)
        self.start = np.minimum(np.maximum(self.start, self.lower), self.upper)
        self.effort = [float(v or 0.0) for v in _per_control(effort, self.names, 0.0).values()]
        self.smoothness = [float(v or 0.0) for v in _per_control(smoothness, self.names, 0.0).values()]
        self.history = []

    def _declared_inputs(self):
        names = {}
        for line in Path(self.fdm).read_text(encoding="utf-8").splitlines():
            if line.startswith("input "):
                _, name, value = line.split()
                names[name] = float(value)
        return names

    def evaluate(self, U):
        """Cost and its gradient with respect to the control values U (grid points x controls)."""
        U = np.asarray(U, dtype=float).reshape(len(self.t), len(self.names))
        inputs = write_inputs(self.workdir / "controls.csv", self.t, dict(zip(self.names, U.T)))
        g = adjoint.gradient(self.fdm, self.cost_file, self.options + ["--inputs", str(inputs)],
                             out=self.workdir / "gradient.json", program=self.program)
        series = g["input_series"]
        G = np.column_stack([np.asarray(series[n], dtype=float) for n in self.names])
        R, GR = regularization(self.t, U, self.effort, self.smoothness)
        J = g["cost"] + R
        self.history.append({"cost": J, "tracking": g["cost"], "regularization": R, "end_time": g["end_time"]})
        return J, G + GR

    def run(self, max_iter=200, gtol=1e-6, ftol=1e-12, callback=None):
        """Optimize from the start values; returns {t, controls: {name: values}, start, cost,
        start_cost, end_time (of the cost, at the result), iterations, evaluations, converged,
        message, history}. callback(iteration, {name: values}, cost) after each iteration."""
        s = np.broadcast_to(self.scale, self.start.shape)

        def fun(x):
            J, G = self.evaluate(x.reshape(self.start.shape) * s)
            return J, (G * s).ravel()

        unpack = lambda x: dict(zip(self.names, (x.reshape(self.start.shape) * s).T.copy()))
        cb = (lambda k, x, f: callback(k, unpack(x), f)) if callback else None
        r = minimize(fun, (self.start / s).ravel(), (self.lower / s).ravel(), (self.upper / s).ravel(), max_iter,
                     gtol, ftol, cb)
        at_result = [h for h in self.history if h["cost"] == r["f"]]  # the evaluation at the result
        return {"t": self.t.copy(), "controls": unpack(r["x"]), "start": dict(zip(self.names, self.start.T.copy())),
                "cost": r["f"], "start_cost": r["f0"], "end_time": at_result[-1]["end_time"] if at_result else None,
                "iterations": r["iterations"], "evaluations": r["evaluations"], "converged": r["converged"],
                "message": r["message"], "history": self.history}
