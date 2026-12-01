"""Parameter identification: numbers of a model file fitted to measurements, with the gradient of
the discrete adjoint method (freedyn2_adjoint, fdgen.adjoint).

  Identification(model_path, parameters, cost, ...)   the problem: which numbers, which cost
      .evaluate(values) -> (cost, gradient)             one simulation forward and backward
      .run(max_iter=..) -> dict                         the fit (projected L-BFGS within the bounds)
  minimize(fun, x0, lower, upper, ...) -> dict          the optimizer (no dependencies)
  measurement_terms(csv, {channel: column}, weight)     cost terms of measured curves

A parameter is a path of the model file as for the viewer's tuned values and sweeps (fdgen.view
.server.apply_overrides): parameters.k_spring, forces.spring.stiffness, bodies.arm.position.2, with
bounds (lower, upper) or None. The cost terms are those of freedyn2_adjoint: (kind, channel, weight
[, reference]) with kind integral or final and the reference a number or "file.csv:column"
(relative to the model file).

The gradient with respect to the numbers of the model file follows from the gradient with respect
to the element parameters p and the initial state (q, qd) of the model file the runtime reads, by
the chain rule through the build: dp/dvalue, dq/dvalue and dqd/dvalue by differences of two builds
(no simulation; linear in most numbers, e.g. a mass or a stiffness, so exact up to round-off). A
number that moves a body or a joint point moves both consistently (the build writes positions and
joint constants together), so the runtime does not assemble the positions and the gradient stays
exact.
"""

import contextlib
import copy
import math
import tempfile
from pathlib import Path

import numpy as np

from . import adjoint


def read_fdm(path):
    """Elements of a model file: {name: {type, coords, dofs, p, q, u}} (numbers as numpy arrays)."""
    elems, cur = {}, None
    for line in Path(path).read_text(encoding="utf-8").splitlines():
        key, _, rest = line.partition(" ")
        if key == "element":
            etype, name = rest.split(" ", 1)
            cur = elems[name] = {"type": etype, "coords": [], "dofs": [], "p": np.zeros(0), "q": np.zeros(0),
                                 "u": np.zeros(0)}
        elif cur is not None and key in ("coords", "dofs"):
            cur[key] = [int(x) for x in rest.split()]
        elif cur is not None and key in ("p", "q", "u"):
            cur[key] = np.array([float(x) for x in rest.split()])
        elif key == "end":
            cur = None
    return elems


def get_value(raw, path):
    """The number at a path of the YAML data (as apply_overrides sets it)."""
    node = raw
    for k in path.split("."):
        node = node[int(k)] if isinstance(node, list) else node.get(k) if isinstance(node, dict) else None
        if node is None:
            raise ValueError(f"{path}: no {k} in the model file")
    if isinstance(node, dict) and "value" in node:
        node = node["value"]
    if isinstance(node, bool) or not isinstance(node, (int, float)):
        raise ValueError(f"{path}: not a number in the model file ({node!r}); a formula's parameter is "
                         "parameters.<name>")
    return float(node)


def measurement_terms(csv, channels, weight=1.0):
    """Integral cost terms of measured curves: csv with the header t,NAME,...; channels {output
    channel: column of the csv}; weight one number or {channel: weight} (e.g. 1 / variance)."""
    w = weight if isinstance(weight, dict) else {c: weight for c in channels}
    return [("integral", ch, w[ch], f"{csv}:{col}") for ch, col in channels.items()]


_INIT = {}


def _velocity(etype, q, u, p):
    """qd of an element that owns coordinates, from its user velocities (its init function)."""
    from .codegen import ELEMENT_BUILDERS

    if etype not in _INIT:
        build = ELEMENT_BUILDERS.get(etype)
        _INIT[etype] = build().funs.get("init") if build else None
    f = _INIT[etype]
    return None if f is None else np.array(f(q, u, p)).ravel()


class ModelRuns:
    """A model file with numbers set (overrides: {path: value}) and a cost of freedyn2_adjoint
    (terms with references relative to the model file), built into a working directory: what
    Identification and fdgen.control.OptimalControl share."""

    def __init__(self, model_path, cost, options=(), overrides=None, workdir=None, program=None, lock=None):
        from .model import load_yaml

        self.lock = lock  # held while building (CasADi, one thread at a time: the viewer)
        self.model_path = Path(model_path).resolve()
        self.raw = load_yaml(self.model_path)
        self.overrides = dict(overrides or {})
        self.options, self.program = [str(o) for o in options], program
        self.workdir = Path(workdir or tempfile.mkdtemp(prefix="freedyn2_adjoint_"))
        self.workdir.mkdir(parents=True, exist_ok=True)
        self.cost_file = adjoint.write_cost(self.workdir / "cost.txt", [self._resolve(t) for t in cost])
        adjoint.find_adjoint(program)  # fail early

    def _resolve(self, term):
        """A cost term with the reference file relative to the model file made absolute."""
        term = list(term)
        if len(term) > 3 and isinstance(term[3], str) and ":" in term[3]:
            file, col = term[3].rsplit(":", 1)
            if not Path(file).is_absolute():
                file = str((self.model_path.parent / file).resolve())
            term[3] = f"{file}:{col}"
        return tuple(term)

    def value(self, path):
        """The number at a path of the model file, with the overrides."""
        from .view.server import apply_overrides

        return get_value(apply_overrides(copy.deepcopy(self.raw), self.overrides), path)

    def build(self, directory, values=None, adjoint_plugin=False):
        """The model file with the overrides and values ({path: number}) set (and the model's
        adjoint plugin)."""
        from .model import validate, write_fdm
        from .view.server import apply_overrides

        with self.lock or contextlib.nullcontext():
            raw = apply_overrides(copy.deepcopy(self.raw), {**self.overrides, **(values or {})})
            model = validate(raw, self.model_path.parent)
            directory = Path(directory)
            directory.mkdir(parents=True, exist_ok=True)
            fdm = directory / f"{model['model']}.fdm"
            write_fdm(model, fdm)
            if adjoint_plugin:
                adjoint.generate_adjoint_plugin(model, directory)
        return fdm


class Identification(ModelRuns):
    """Fit numbers of a model file (parameters: {path: (lower, upper) or None}) to a cost (terms as
    for freedyn2_adjoint) by the discrete adjoint gradient. overrides: other numbers set for every
    run (paths as for the parameters); options: of freedyn2_adjoint (e.g. --end-time, --inputs)."""

    def __init__(self, model_path, parameters, cost, options=(), overrides=None, workdir=None, program=None,
                 rel_step=1e-7, lock=None):
        super().__init__(model_path, cost, options, overrides, workdir, program, lock)
        if isinstance(parameters, (list, tuple)):
            parameters = {p: None for p in parameters}
        self.paths = list(parameters)
        if not self.paths:
            raise ValueError("no parameters to identify")
        self.start = np.array([self.value(p) for p in self.paths])
        bounds = [parameters[p] or (-math.inf, math.inf) for p in self.paths]
        self.lower = np.array([-math.inf if b[0] is None else float(b[0]) for b in bounds])
        self.upper = np.array([math.inf if b[1] is None else float(b[1]) for b in bounds])
        if np.any(self.lower > self.upper):
            raise ValueError("a lower bound above its upper bound")
        self.rel_step = rel_step
        self.history = []

    def _build(self, values, directory, adjoint_plugin=False):
        return self.build(directory, dict(zip(self.paths, map(float, values))), adjoint_plugin)

    def evaluate(self, values):
        """Cost and its gradient with respect to the numbers at values (one run of freedyn2_adjoint
        and one build per number for the chain rule)."""
        values = np.asarray(values, dtype=float)
        fdm = self._build(values, self.workdir / "run", adjoint_plugin=True)
        g = adjoint.gradient(fdm, self.cost_file, self.options, out=self.workdir / "gradient.json", program=self.program)
        base = read_fdm(fdm)
        dJdp = {e["element"]: np.array(e["dJ_dp"], dtype=float) for e in g["parameters"]}
        q0, qd0 = np.array(g["q0"], dtype=float), np.array(g["qd0"], dtype=float)
        grad = np.zeros(len(values))
        for i in range(len(values)):
            delta = self.rel_step * max(1.0, abs(values[i]))
            v = values.copy()
            v[i] += delta
            moved = read_fdm(self._build(v, self.workdir / "step"))
            total = 0.0
            for name, e in base.items():
                m = moved[name]
                if len(e["p"]):
                    total += dJdp[name] @ (m["p"] - e["p"])
                if len(e["q"]):
                    total += q0[e["coords"]] @ (m["q"] - e["q"])
                    qd, qd_m = _velocity(e["type"], e["q"], e["u"], e["p"]), _velocity(m["type"], m["q"], m["u"], m["p"])
                    if qd is not None:
                        total += qd0[e["dofs"]] @ (qd_m - qd)
            grad[i] = total / delta
        self.history.append({"values": values.tolist(), "cost": g["cost"], "gradient": grad.tolist()})
        return g["cost"], grad

    def run(self, max_iter=50, gtol=1e-6, ftol=1e-12, callback=None):
        """Fit from the values of the model file; returns {values: {path: value}, start, cost,
        start_cost, gradient, iterations, evaluations, converged, message, history}. Internally in
        the numbers divided by their start values (1 where 0), so that numbers of different
        magnitude take part alike. callback(iteration, values, cost) after each iteration."""
        scale = np.where(self.start != 0.0, np.abs(self.start), 1.0)

        def fun(x):
            J, g = self.evaluate(x * scale)
            return J, g * scale

        cb = (lambda k, x, f: callback(k, dict(zip(self.paths, (x * scale).tolist())), f)) if callback else None
        r = minimize(fun, self.start / scale, self.lower / scale, self.upper / scale, max_iter, gtol, ftol, cb)
        values = r["x"] * scale
        return {"values": dict(zip(self.paths, values.tolist())), "start": dict(zip(self.paths, self.start.tolist())),
                "cost": r["f"], "start_cost": r["f0"], "gradient": dict(zip(self.paths, (r["g"] / scale).tolist())),
                "iterations": r["iterations"], "evaluations": r["evaluations"], "converged": r["converged"],
                "message": r["message"], "history": self.history}


def minimize(fun, x0, lower, upper, max_iter=50, gtol=1e-6, ftol=1e-12, callback=None, memory=10):
    """Minimize f(x) within lower <= x <= upper with its gradient: fun(x) -> (f, g). Projected
    L-BFGS (two-loop recursion on the free variables, Armijo backtracking along the projected
    path; when that fails, once more along the steepest descent with the curvature forgotten). A failed evaluation (an exception, f not finite) counts as a too long step. Stops when
    the projected gradient (infinity norm) is below gtol times that at the start, the cost changes
    by less than ftol relative, or after max_iter iterations. Returns {x, f, g, f0, iterations, evaluations,
    converged, message}."""
    lower, upper = np.asarray(lower, dtype=float), np.asarray(upper, dtype=float)
    clip = lambda x: np.minimum(np.maximum(x, lower), upper)
    evaluations = 0

    def evaluate(x):
        nonlocal evaluations
        evaluations += 1
        try:
            f, g = fun(x)
        except Exception:  # noqa: BLE001  a run that fails (e.g. a parameter far off): a too long step
            return math.inf, None
        return (float(f), np.asarray(g, dtype=float)) if math.isfinite(f) else (math.inf, None)

    x = clip(np.asarray(x0, dtype=float))
    evaluations += 1
    f, g = fun(x)  # at the start a failure is an error, with its own message
    f, g = float(f), np.asarray(g, dtype=float)
    if not math.isfinite(f):
        raise RuntimeError("the cost is not finite at the start values")
    f0, S, Y = f, [], []
    message, converged, k = "iteration limit", False, 0
    pg0 = np.max(np.abs(x - clip(x - g)))
    for k in range(1, max_iter + 1):
        pg = x - clip(x - g)
        if np.max(np.abs(pg)) <= gtol * pg0:
            message, converged, k = "projected gradient below tolerance", True, k - 1
            break
        free = ~(((x <= lower) & (g > 0)) | ((x >= upper) & (g < 0)))
        q = np.where(free, g, 0.0)
        alphas = []
        for s, y in reversed(list(zip(S, Y))):
            a = (s @ q) / (y @ s)
            alphas.append(a)
            q = q - a * y
        if S:
            q *= (S[-1] @ Y[-1]) / (Y[-1] @ Y[-1])
        for (s, y), a in zip(zip(S, Y), reversed(alphas)):
            q = q + (a - (y @ q) / (y @ s)) * s
        d = np.where(free, -q, 0.0)
        if g @ d >= 0:  # not a descent direction: steepest descent
            d, S, Y = np.where(free, -g, 0.0), [], []
        step, accepted = 1.0, False
        if not S:  # first step (or after a reset): at most a tenth of the scaled values
            step = min(1.0, 0.1 * max(1.0, np.max(np.abs(x))) / max(np.max(np.abs(d)), 1e-300))
        for _ in range(40):
            x_new = clip(x + step * d)
            f_new, g_new = evaluate(x_new)
            if g_new is not None and f_new <= f + 1e-4 * (g @ (x_new - x)):
                accepted = True
                break
            step *= 0.5
        if not accepted:
            if S:  # the quasi-Newton direction failed: forget the curvature, steepest descent
                S, Y = [], []
                continue
            message = "line search failed (no decrease along the direction)"
            break
        s, y = x_new - x, g_new - g
        if s @ y > 1e-12 * (s @ s):
            S.append(s), Y.append(y)
            S, Y = S[-memory:], Y[-memory:]
        change = abs(f - f_new) / max(abs(f), abs(f_new), 1e-300)
        x, f, g = x_new, f_new, g_new
        if callback:
            callback(k, x.copy(), f)
        if change <= ftol:
            message, converged = "cost change below tolerance", True
            break
    return {"x": x, "f": f, "g": g, "f0": f0, "iterations": k, "evaluations": evaluations, "converged": converged,
            "message": message}
