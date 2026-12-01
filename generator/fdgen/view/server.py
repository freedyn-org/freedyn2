"""freedyn2 view: serve the viewer, rebuild and re-simulate when the model file changes.

  freedyn2 view model.fd2                  simulate, show; again after every save of the model
  freedyn2 view model.fd2 result.csv       show these results (reloaded when the file changes)
  freedyn2 view model.fd2 --no-run         the model at t = 0
  freedyn2 view ... --export page.html      one self-contained HTML file instead of a server

The server listens on localhost only and answers requests for 127.0.0.1 or localhost only
(Host: no DNS rebinding). The page polls /api/state; a new version means: fetch
/api/scene and /api/results.csv again (the camera and the time stay). Every simulation is kept
as a run (/api/runs/<id>.csv, the last MAX_RUNS and the reference run), so the page compares
runs; while a simulation runs, /api/running.csv is its CSV so far and the state has its
progress. The scene carries the checks of the model and its results (fdgen.checks) and the
YAML source of each element.

From the page (POST, JSON):
  /api/overrides  {path: value}: numbers of the model file tuned in the viewer (apply_overrides),
                  kept by the server (not written to the file) and applied to every rebuild;
                  simulates in the background, a simulation still running is stopped
  /api/runs/<id>  {reference: true | false} / {delete: true} / {keep: true | false} / {label: text};
                  kept and named runs are saved next to the model (fdgen.view.store) and are there
                  again after a restart
  /api/layout     the plot layout (pages, plots, formulas), saved as <model>.view.json; GET: it, or null
  /api/sweep      {path, values}: one tuned number over several values, simulated in parallel
                  (fdgen.sweep; the fan of curves, key figures over the value) / {stop: true}
                  / {clear: true}; its results: GET /api/sweep/<k>.csv
  /api/adjoint    the discrete adjoint (freedyn2_adjoint): {kind: sensitivities | fit | control,
                  channels, target: "reference" | a measurement file (columns named as the
                  channels), parameters {path: [lower, upper]} (sensitivities, fit), controls
                  {input: {lower, upper}}, points, end [channel, value], time_weight (control)},
                  in the background from the tuned values; a fit or control ends as a new run
                  (a fit with the fitted values as its tuned values) / {stop: true} / {clear: true}
  /api/source     {text, stamp}: save the model file from the editor (fdgen.view.source); 409 with
                  the file as it is now if it changed since the editor read it (stamp)
  /api/lint       {text, base}: diagnostics of a text not yet saved, at their lines; renames: elements
                  renamed by hand against base (the saved text), found by their ids
  /api/flex-interface {body, point, radius, type, axis, remove}: an interface of a flexible body
                  meshed from its STL in the model file (fdgen.flex.edit), saved
  /api/rename     {old, new, section, references_only, text}: a rename (fdgen.rename) as edits of text
                  for the editor; without text, of the model file (renames of the state: offered)
  /api/notes      {text, context, image}: a note to the assistant (fdgen.view.notes)
  /api/notes/<id> {done} / {delete}: close, reopen or delete a note
GET /api/source: the model file for the editor {text, stamp, editable}; GET /api/schema: the
JSON schema of the model file (completion and hover help in the editor).
GET /api/modes?t=T: eigenmodes about the results at time T (fdgen.linearize.modes).
POST /api/modes {t, overrides}: the same for other tuned values, about the state of the current
run (a preview while a slider moves); POST /api/locus {t, path, values}: the eigenvalues for
each value of one tuned number (root locus), likewise about the state of the current run.
"""

import base64
import json
import mimetypes
import re
import shutil
import subprocess
import tempfile
import threading
import time
import traceback
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np

from ..checks import check_model, check_references, check_results
from ..files import is_model_file
from . import notes, source, store
from .scene import attach_sources, read_results, scene

WEB = Path(__file__).resolve().parent / "web"
# types the page needs, independent of the platform's table (Windows reads it from the registry,
# where .woff2, .mjs or .svg can be missing or wrong)
for _ext, _type in ((".woff2", "font/woff2"), (".svg", "image/svg+xml"), (".js", "text/javascript"),
                    (".mjs", "text/javascript"), (".css", "text/css"), (".json", "application/json")):
    mimetypes.add_type(_type, _ext)
POLL_SECONDS = 0.5
MAX_POST = 20_000_000  # bytes (a note with its picture)
MAX_RUNS = 20  # kept for comparison, besides the reference and the runs marked to keep


def apply_overrides(raw, overrides):
    """Set numbers in the YAML data of a model: path "section.name.key[.index]" (e.g.
    forces.spring.stiffness, bodies.rod.position.2, parameters.k) -> value. A missing last key
    is added (a default made explicit); everything before it must exist."""
    for path, value in overrides.items():
        keys = path.split(".")
        node = raw
        for k in keys[:-1]:
            node = node[int(k)] if isinstance(node, list) else node.get(k) if isinstance(node, dict) else None
            if node is None:
                raise ValueError(f"tuned value {path}: no {k} in the model file")
        last = keys[-1]
        if isinstance(node, list):
            node[int(last)] = float(value)
        elif isinstance(node, dict) and isinstance(node.get(last), dict) and "value" in node[last]:
            node[last]["value"] = float(value)  # the long form {value: ..., id: ...}
        elif isinstance(node, dict):
            node[last] = float(value)
        else:
            raise ValueError(f"tuned value {path}: not a number in the model file")
    return raw


class Cancelled(Exception):
    """A rebuild overtaken by a newer request (new tuned values, a save of the model)."""


class View:
    """Model, results and scene of the viewer; rebuilt when one of the watched files changes or
    tuned values arrive. Every simulation is a run (self.runs): the page compares runs with each
    other and with a reference run. A new request cancels the rebuild in progress."""

    def __init__(self, model_path, results_path=None, run=True, profile="v2", runtime=None, options=()):
        self.model_path = Path(model_path).resolve()
        self.results_path = Path(results_path).resolve() if results_path else None
        self.run, self.profile, self.runtime, self.options = run and not results_path, profile, runtime, list(options)
        self.workdir = Path(tempfile.mkdtemp(prefix="freedyn2_view_"))
        self.version, self.status, self.error, self.log = 0, "loading", "", ""
        self.scene, self.csv, self.meshes = None, None, []
        self.overrides, self.model, self.fdm, self._modes = {}, None, None, {}
        self.runs, self.current, self.reference = [], None, None  # runs: [{id, csv, overrides, edit, seconds, created, label, keep}]
        self._sources = []  # hashes of the versions of the model file the runs were made with (run["edit"] - 1)
        self._store = threading.Lock()  # writing the kept runs next to the model, one at a time
        self._load_runs()
        self._progress = None  # (csv, end time) of the simulation in progress
        self.sweep, self._sweep_csv, self._sweeps = None, [], 0  # the parameter sweep (fan) and its results
        self.adjoint, self._adjoints = None, 0  # the job of the discrete adjoint (sensitivities, fit, control)
        self._generation = 0  # raised by every request; a rebuild of an older one stops
        self._stamps = {}
        self._lock = threading.Lock()
        self._building = threading.Lock()  # one rebuild at a time
        self._symbolic = threading.Lock()  # CasADi model building: one thread at a time
        self.renames, self._last_text = [], None  # elements renamed by hand in the file (fdgen.rename.renamed)
        self.agent = None  # {"name": client}: the MCP client whose session serves this viewer (mcp_server)

    def road_tool(self):
        if self.runtime is None:
            return None
        tool = self.runtime.with_name("freedyn2_road" + self.runtime.suffix)
        return tool if tool.is_file() else None

    def _watched(self):
        files = [self.model_path] + ([self.results_path] if self.results_path else []) + self.meshes + self._data()
        return {f: f.stat().st_mtime_ns if f.exists() else None for f in files}

    def _data(self):
        """The data files the model reads (roads, splines, .tir), found again when it changes."""
        from ..model import data_files

        stamp = self.model_path.stat().st_mtime_ns if self.model_path.exists() else None
        if getattr(self, "_data_stamp", ()) != stamp:
            self._data_stamp = stamp
            self._data_paths = [self.model_path.parent / p for p in data_files(self.model_path)]
        return self._data_paths

    def load_model(self):
        """The validated model with the tuned values (overrides)."""
        from .. import cli
        from ..model import load_yaml, validate

        if not self.overrides:
            return cli.load(self.model_path, self.profile)
        if not is_model_file(self.model_path):
            raise ValueError("tuning values needs a .fd2 model file")
        return validate(apply_overrides(load_yaml(self.model_path), self.overrides), self.model_path.parent)

    def set_overrides(self, overrides, wait=True):
        """New tuned values; simulate with them (wait=False: in the background, the page polls)."""
        with self._lock:
            self.overrides = {str(k): float(v) for k, v in overrides.items()}
        self.request(wait)

    def modes(self, time):
        """Eigenmodes about the results at time (fdgen.linearize.modes), kept per version."""
        from ..linearize import modes
        from ..model import write_fdm

        with self._lock:
            model, fdm, csv_path, version = self.model, self.fdm, self.csv, self.version
        if model is None or csv_path is None:
            raise ValueError("eigenmodes need results")
        key = (version, round(float(time), 9))
        if key not in self._modes:
            if fdm is None:  # results given: the model file of these results
                fdm = self.workdir / f"{model['model']}.fdm"
                write_fdm(model, fdm)
            self._modes = {key: modes(model, fdm, csv_path, time)}
        return self._modes[key]

    def preview_modes(self, overrides, time, count=24):
        """Eigenmodes (fdgen.linearize.modes) of the model with other tuned values, about the
        positions and velocities of the current run at time, with the constraint forces of the
        changed model there: a preview, before simulating with them (the motion of the new
        values differs by what the change moves, e.g. a softer spring sags further)."""
        from ..linearize import modes
        from ..model import load_yaml, validate, write_fdm

        with self._lock:
            csv_path = self.csv
        if csv_path is None:
            raise ValueError("eigenmodes need results")
        if not is_model_file(self.model_path):
            raise ValueError("tuning values needs a .fd2 model file")
        work = self.workdir / "preview"
        work.mkdir(exist_ok=True)
        with self._symbolic:
            model = validate(apply_overrides(load_yaml(self.model_path), overrides), self.model_path.parent)
            fdm = work / f"{model['model']}.fdm"
            write_fdm(model, fdm)
            return modes(model, fdm, csv_path, time, count, consistent=True)

    def locus(self, path, values, time):
        """Eigenvalues for each value of one tuned number (the others as tuned now), about the
        state of the current run: {path, values, time, eigenvalues: [[[re, im], ...] per value]}."""
        out = []
        for v in values:
            data = self.preview_modes({**self.overrides, path: float(v)}, time, count=1000)
            out.append([m["eigenvalue"] for m in data["modes"]])
        return {"path": path, "values": [float(v) for v in values], "time": data["time"], "eigenvalues": out}

    def start_sweep(self, path, values):
        """Simulate the model with the tuned number path set to each of values, in the
        background, the other tuned values as they are; a sweep still running is stopped."""
        from ..sweep import Cancelled, run_sweep

        if self.runtime is None:
            raise ValueError("a sweep needs freedyn2_run")
        values = [float(v) for v in values]
        if not 2 <= len(values) <= 25:
            raise ValueError("a sweep needs 2 to 25 values")
        with self._lock:
            self._sweeps += 1
            sid = self._sweeps
            self.sweep = {"id": sid, "path": str(path), "values": values, "results": [None] * len(values),
                          "status": "running", "error": "", "overrides": dict(self.overrides)}
            self._sweep_csv = [None] * len(values)
            overrides = dict(self.overrides)
        workdir = self.workdir / f"sweep_{sid}"

        def done(k, result):
            with self._lock:
                if self.sweep and self.sweep["id"] == sid:
                    self.sweep["results"][k] = "ok" if isinstance(result, Path) else result
                    self._sweep_csv[k] = result if isinstance(result, Path) else None

        def work():
            try:
                run_sweep(self.model_path, path, values, self.runtime, workdir, overrides, self.options,
                          cancelled=lambda: self._sweeps != sid, done=done, lock=self._symbolic)
                status, error = "done", ""
            except Cancelled:
                return
            except Exception as e:  # noqa: BLE001  (shown on the page)
                status, error = "error", str(e)
            with self._lock:
                if self.sweep and self.sweep["id"] == sid:
                    self.sweep["status"], self.sweep["error"] = status, error

        threading.Thread(target=work, daemon=True).start()
        return self.sweep

    def stop_sweep(self, clear=False):
        with self._lock:
            self._sweeps += 1  # the running one sees it and stops
            if self.sweep and self.sweep["status"] == "running":
                self.sweep["status"] = "stopped"
            if clear:
                self.sweep, self._sweep_csv = None, []

    def sweep_csv(self, k):
        with self._lock:
            return self._sweep_csv[k] if 0 <= k < len(self._sweep_csv) else None

    # ---- the discrete adjoint: sensitivities, fit, optimal control ----
    ADJOINT_OPTIONS = {"--end-time", "--step", "--alpha", "--rho-inf", "--tolerance", "--adaptive", "--linear-solver",
                       "--input"}

    def _adjoint_options(self):
        """The viewer's runtime options that freedyn2_adjoint knows (with their values)."""
        out, opts = [], list(self.options)
        i = 0
        while i < len(opts):
            if opts[i] == "--fixed-step":
                out.append(opts[i])
            elif opts[i] in self.ADJOINT_OPTIONS and i + 1 < len(opts):
                out += opts[i:i + 2]
                i += 1
            i += 1
        return out

    def _target(self, directory, channels, target):
        """The measurement file of the cost (t and the channels; the reference run or a file of the
        person, relative to the model) and the weights: 1 / mean square of each channel, so that
        channels of other units count alike. Cost terms of freedyn2_adjoint."""
        if target == "reference":
            if self.reference is None:
                raise ValueError("no reference run: ☆ a run in the run strip, or give a measurement file")
            csv = self.run_csv(self.reference)
        else:
            csv = Path(target)
            if not csv.is_absolute():
                csv = self.model_path.parent / csv
            if not csv.is_file():
                raise ValueError(f"no measurement file {csv}")
        data = read_results(csv)
        missing = [c for c in channels if c not in data]
        if missing:
            raise ValueError(f"{csv.name} has no column {', '.join(missing)} (its columns are named as the channels)")
        path = directory / "target.csv"
        np.savetxt(path, np.column_stack([data["t"]] + [data[c] for c in channels]), delimiter=",",
                   header=",".join(["t", *channels]), comments="", fmt="%.17g")
        terms = []
        for c in channels:
            ms = float(np.mean(np.square(data[c])))
            terms.append(("integral", c, 1.0 / ms if ms > 0 else 1.0, f"{path}:{c}"))
        return terms

    def start_adjoint(self, spec):
        """POST api/adjoint: a job of the discrete adjoint in the background (see the module)."""
        from ..adjoint import find_adjoint

        kind = spec.get("kind")
        if kind not in ("sensitivities", "fit", "control"):
            raise ValueError("kind: sensitivities, fit or control")
        if self.runtime is None:
            raise ValueError("this needs freedyn2_run and freedyn2_adjoint")
        program = self.runtime.with_name("freedyn2_adjoint" + self.runtime.suffix)
        program = program if program.is_file() else find_adjoint()
        channels = [str(c) for c in spec.get("channels") or []]
        if not channels and not (kind == "control" and spec.get("time_weight")):
            raise ValueError("plot the channels the cost is made of (the active plot's channels count)")
        with self._lock:
            self._adjoints += 1
            jid = self._adjoints
            self.adjoint = {"id": jid, "kind": kind, "status": "running", "iteration": 0, "cost": None,
                            "start_cost": None, "history": [], "result": None, "error": "", "run": None,
                            "channels": channels}
            overrides = dict(self.overrides)
        work = self.workdir / f"adjoint_{jid}"
        work.mkdir(parents=True, exist_ok=True)

        def update(**kw):
            with self._lock:
                if self.adjoint and self.adjoint["id"] == jid:
                    self.adjoint.update(kw)

        def progress(k, values, f):
            if self._adjoints != jid:
                raise Cancelled()
            with self._lock:
                if self.adjoint and self.adjoint["id"] == jid:
                    if self.adjoint["start_cost"] is None:
                        self.adjoint["start_cost"] = f
                    self.adjoint["iteration"], self.adjoint["cost"] = k, f
                    if len(self.adjoint["history"]) < 1000:
                        self.adjoint["history"].append(f)

        def work_():
            try:
                terms = self._target(work, channels, spec.get("target") or "reference") if channels else []
                options = self._adjoint_options()
                if kind in ("sensitivities", "fit"):
                    from ..identify import Identification
                    params = {str(k): (tuple(v) if v else None) for k, v in (spec.get("parameters") or {}).items()}
                    if not params:
                        raise ValueError("no values to vary: tune some (parameters, or numbers picked in the 3D view)")
                    ident = Identification(self.model_path, params, terms, options, overrides, work, program,
                                           lock=self._symbolic)
                    if kind == "sensitivities":
                        J, g = ident.evaluate(ident.start)
                        rows = [{"path": p, "value": float(v), "gradient": float(d), "effect": float(v * d)}
                                for p, v, d in zip(ident.paths, ident.start, g)]
                        update(status="done", cost=J, result={"rows": rows})
                        return
                    r = ident.run(max_iter=int(spec.get("max_iter", 50)), callback=progress)
                    values = {**overrides, **r["values"]}
                    fdm = ident.build(work / "result", r["values"])
                    label = "fit"
                    inputs = None
                    result = {"values": r["values"], "start": r["start"], "message": r["message"]}
                else:
                    from ..control import OptimalControl, write_inputs
                    controls = {str(k): {kk: float(vv) for kk, vv in (v or {}).items() if vv is not None}
                                for k, v in (spec.get("controls") or {}).items()}
                    if not controls:
                        raise ValueError("no controls: tick runtime inputs of the model")
                    end_time = self._end_time(self.model)
                    grid = np.linspace(0.0, end_time, int(spec.get("points", 31)))
                    end = spec.get("end")
                    oc = OptimalControl(self.model_path, controls, terms, grid, spec.get("effort"),
                                        spec.get("smoothness"), options, overrides, work, program,
                                        tuple(end) if end else None, float(spec.get("time_weight") or 0.0),
                                        lock=self._symbolic)
                    r = oc.run(max_iter=int(spec.get("max_iter", 200)), callback=progress)
                    inputs = write_inputs(work / "optimal_controls.csv", r["t"], r["controls"])
                    fdm, values, label = oc.fdm, overrides, "optimal control"
                    result = {"t": r["t"].tolist(), "controls": {k: v.tolist() for k, v in r["controls"].items()},
                              "end_time": r["end_time"], "message": r["message"], "inputs_file": str(inputs)}
                if self._adjoints != jid:
                    raise Cancelled()
                # the result as a run (the fitted values as its tuned values, the controls as its inputs)
                csv = work / "run.csv"
                t0 = time.perf_counter()
                cmd = [str(self.runtime), str(fdm), "-o", str(csv), *self.options]
                if inputs is not None:
                    cmd += ["--inputs", str(inputs)]
                subprocess.run(cmd, check=True, capture_output=True, text=True)
                with self._lock:
                    rid, _ = self._new_run(csv, time.perf_counter() - t0)
                    run = next(x for x in self.runs if x["id"] == rid)
                    run["overrides"], run["label"] = dict(values), label
                update(status="done", cost=r["cost"], start_cost=r["start_cost"], result=result, run=rid)
            except Cancelled:
                update(status="stopped")
            except subprocess.CalledProcessError as e:
                update(status="error", error=(e.stderr or e.stdout or str(e)).strip()[-2000:])
            except Exception as e:  # noqa: BLE001  shown in the panel
                update(status="error", error=str(e)[-2000:])

        threading.Thread(target=work_, daemon=True).start()
        return self.adjoint

    def stop_adjoint(self, clear=False):
        with self._lock:
            self._adjoints += 1  # the running one sees it at its next iteration
            if self.adjoint and self.adjoint["status"] == "running":
                self.adjoint["status"] = "stopped"
            if clear:
                self.adjoint = None

    def changed(self):
        return self._watched() != self._stamps

    def request(self, wait=True):
        """Rebuild (and simulate) the current model; a rebuild still running for an older
        request stops (its simulation is killed)."""
        with self._lock:
            self._generation += 1
            gen = self._generation
            self.status = "simulating" if self.run else "loading"
        if wait:
            self._build(gen)
        else:
            threading.Thread(target=self._build, args=(gen,), daemon=True).start()

    def rebuild(self):
        """Load, (simulate,) and make the scene; errors go to the page."""
        self.request(wait=True)

    def _build(self, gen):
        with self._building:
            if gen != self._generation:
                return  # overtaken while waiting
            try:
                self._rebuild(gen)
            except Cancelled:
                pass  # the newer request builds

    def _simulate(self, fdm, csv_path, gen):
        """freedyn2_run as cli.simulate, but stopped when a newer request arrives."""
        t0 = time.perf_counter()
        proc = subprocess.Popen([str(self.runtime), str(fdm), "-o", str(csv_path), *self.options],
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, text=True)
        while True:
            try:
                out, _ = proc.communicate(timeout=0.05)
                break
            except subprocess.TimeoutExpired:
                if gen != self._generation:
                    proc.kill()
                    proc.communicate()
                    raise Cancelled() from None
        if proc.returncode != 0:
            raise RuntimeError(f"{Path(self.runtime).name} failed:\n{out}")
        return time.perf_counter() - t0, out

    def _end_time(self, model):
        opts = self.options
        for k, o in enumerate(opts[:-1]):
            if o == "--end-time":
                return float(opts[k + 1])
        return float(model["solver"].get("end_time", 0.0))

    def _edit(self, source):
        """The version number of the model file with this hash (1, 2, ... in the order seen)."""
        if source not in self._sources:
            self._sources.append(source)
        return self._sources.index(source) + 1

    def _load_runs(self):
        """The runs kept next to the model by an earlier viewer (fdgen.view.store)."""
        runs, reference = store.read_runs(self.model_path)
        for r in runs:
            self.runs.append({**r, "csv": None, "keep": True, "edit": self._edit(r["source"])})
        self.reference = reference

    def _persist(self, save=None):
        """The kept runs next to the model: the results of run `save` (if kept) and the index."""
        with self._lock:
            runs = [dict(r) for r in self.runs]
            reference = self.reference
            run = next((r for r in runs if r["id"] == save and r["keep"]), None)
        with self._store:
            if run is not None and store.save_run(self.model_path, run) is None:
                return False
            return store.write_index(self.model_path, runs, reference)

    def _new_run(self, csv_path, seconds):
        """A finished simulation (or a given result file) as a run; the oldest of more than MAX_RUNS go
        (not the reference, not the runs marked to keep)."""
        source = store.source_hash(self.model_path)
        rid = 1 + max([r["id"] for r in self.runs] or [0])
        path = self.workdir / f"run_{rid}.csv"
        for attempt in range(20):  # Windows: not while the page reads the running file
            try:
                shutil.move(str(csv_path), path)
                break
            except PermissionError:
                if attempt == 19:
                    raise
                time.sleep(0.05)
        self.runs.append({"id": rid, "csv": path, "overrides": dict(self.overrides), "edit": self._edit(source),
                          "source": source, "seconds": seconds, "created": time.strftime("%Y-%m-%d %H:%M:%S"),
                          "label": "", "keep": False})
        loose = [r for r in self.runs if r["id"] not in (self.reference, rid) and not r["keep"]]
        for old in loose[:max(0, len(loose) + 1 - MAX_RUNS)]:
            self.runs.remove(old)
            if old["csv"] is not None:
                old["csv"].unlink(missing_ok=True)
        return rid, path

    def run_csv(self, rid):
        """The CSV of a run; that of a run kept from an earlier viewer is made from its .npz."""
        run = next((r for r in self.runs if r["id"] == rid), None)
        if run is None:
            return None
        if (run["csv"] is None or not run["csv"].is_file()) and run.get("npz") and run["npz"].is_file():
            run["csv"] = store.npz_to_csv(run["npz"], self.workdir / f"run_{rid}.csv")
        return run["csv"]

    def set_reference(self, rid):
        with self._lock:
            if rid is not None and not any(r["id"] == rid for r in self.runs):
                raise ValueError(f"no run {rid}")
            self.reference = rid
        self._persist()

    def mark_run(self, rid, keep=None, label=None):
        """A run kept or not, and its name ("": none; a name keeps it). Kept runs are not dropped
        as one of the oldest and are saved next to the model (fdgen.view.store)."""
        with self._lock:
            run = next((r for r in self.runs if r["id"] == rid), None)
            if run is None:
                raise ValueError(f"no run {rid}")
            if label is not None:
                run["label"] = " ".join(str(label).split())[:80]
                if run["label"]:
                    keep = True if keep is None else keep
            if keep is not None and not keep and run["keep"]:
                self.run_csv(rid)  # its results stay for this session when the saved file goes
            if keep is not None:
                run["keep"] = bool(keep)
        self._persist(rid)

    def delete_run(self, rid):
        with self._lock:
            run = next((r for r in self.runs if r["id"] == rid), None)
            if run is None or rid == self.current:
                raise ValueError(f"run {rid}: " + ("the current run stays" if run else "no such run"))
            self.runs.remove(run)
            if run["csv"] is not None:
                run["csv"].unlink(missing_ok=True)
            if self.reference == rid:
                self.reference = None
        if run["keep"]:
            self._persist()

    def partial(self):
        """The CSV of the simulation in progress, up to its last complete row (b"" if none)."""
        prog = self._progress
        if prog is None or not prog[0].is_file():
            return b""
        data = prog[0].read_bytes()
        return data[:data.rfind(b"\n") + 1]

    def progress(self):
        """{t, end} of the simulation in progress, or None."""
        prog = self._progress
        if prog is None or not prog[0].is_file():
            return None
        with open(prog[0], "rb") as f:
            f.seek(0, 2)
            size = f.tell()
            f.seek(max(0, size - 65536))
            tail = f.read().rsplit(b"\n", 2)
        try:
            t = float(tail[-2].split(b",", 1)[0]) if len(tail) >= 2 else 0.0
        except ValueError:
            t = 0.0
        return {"t": t, "end": prog[1]}

    def _follow_renames(self):
        """Elements of the model file renamed by hand since the last build (by their ids), with
        references to the old name left: offered to the person (state renames, POST api/rename)."""
        from ..rename import renamed

        if not is_model_file(self.model_path):
            return
        try:
            text = source.read(self.model_path)["text"]
        except OSError:
            return
        if self._last_text is not None and text != self._last_text:
            self.renames = renamed(self._last_text, text)
        elif self._last_text is None:
            self.renames = []
        self._last_text = text

    def _empty_file(self):
        """A YAML model file with nothing in it (empty, blanks or comments only): a new model, not an
        error (status "empty")."""
        import yaml

        if not is_model_file(self.model_path) or self.overrides:
            return False
        try:
            return yaml.safe_load(self.model_path.read_text(encoding="utf-8")) is None
        except (OSError, UnicodeDecodeError, yaml.YAMLError):
            return False

    def _rebuild(self, gen):
        from ..model import write_fdm

        self._stamps = self._watched()
        self._follow_renames()
        with self._lock:
            self.status = "simulating" if self.run else "loading"
            self.version += 1
        try:
            if self._empty_file():  # a new model: the page opens the editor with one to start from
                with self._lock:
                    self.status, self.error, self.log = "empty", "", ""
                    self.version += 1
                self._stamps = self._watched()
                return
            with self._symbolic:
                model = self.load_model()
            csv_path, log, fdm, seconds = None, "", None, 0.0
            if self.run:
                fdm = self.workdir / f"{model['model']}.fdm"
                with self._symbolic:
                    write_fdm(model, fdm)  # (compiles the plugin of a changed model: not stopped)
                if gen != self._generation:
                    raise Cancelled()
                csv_path = self.workdir / "running.csv"
                self._progress = (csv_path, self._end_time(model))
                try:
                    seconds, log = self._simulate(fdm, csv_path, gen)
                finally:
                    self._progress = None
                log += f"simulation {seconds:.2f} s\n"
            elif self.results_path:
                csv_path = self.workdir / "given.csv"
                shutil.copyfile(self.results_path, csv_path)
            results = read_results(csv_path) if csv_path else None
            s = scene(model, results, self.road_tool())
            s["checks"] = check_model(model)
            if results is not None:
                s["checks"]["findings"] += check_results(model, results)["findings"]
                s["checks"]["references"] = check_references(model, results)
            if is_model_file(self.model_path):
                attach_sources(s, self.model_path)
            meshes = []
            for b in s["bodies"] + [{"shapes": s["ground_shapes"]}]:
                for shape in b["shapes"]:
                    if shape["type"] == "mesh":
                        shape["url"] = f"api/mesh/{len(meshes)}{Path(shape['file']).suffix.lower()}"
                        meshes.append(Path(shape["file"]))
            with self._lock:
                if csv_path is not None:
                    self.current, csv_path = self._new_run(csv_path, seconds)
                self.scene, self.csv, self.meshes, self.model, self.fdm = s, csv_path, meshes, model, fdm
                self.status, self.error, self.log = "ready", "", log
                self.version += 1
        except Cancelled:
            raise
        except Exception as e:  # noqa: BLE001  (shown over the last good scene; the server keeps watching)
            with self._lock:
                self.status, self.error = "error", f"{e}"
                self.log = traceback.format_exc() if not isinstance(e, (ValueError, RuntimeError, OSError)) else ""
                self.version += 1
        self._stamps = self._watched()

    def state(self):
        with self._lock:
            runs = [{k: v for k, v in r.items() if k not in ("csv", "npz", "source")} for r in self.runs]
            return {"version": self.version, "status": self.status, "error": self.error, "log": self.log,
                    "model_file": str(self.model_path), "scene": self.scene is not None, "results": self.csv is not None,
                    "runs": runs, "current": self.current, "reference": self.reference,
                    "progress": self.progress() if self.status == "simulating" else None,
                    "overrides": self.overrides, "notes": notes.stamp(self.model_path), "agent": self.agent, "source": self.source_stamp(),
                    "renames": self.renames,
                    "sweep": None if self.sweep is None else {**self.sweep, "results": list(self.sweep["results"])},
                    "adjoint": None if self.adjoint is None else {**self.adjoint, "history": list(self.adjoint["history"])}}

    def flex_interface(self, body):
        """POST api/flex-interface {body, point, radius?, type?, axis?, remove?}: an explicit interface
        of a body meshed from its STL in the model file (fdgen.flex.edit), saved; rebuilt as after any
        save (meshing and reduction again)."""
        from ..flex.edit import set_interface

        src = source.read(self.model_path)
        text = set_interface(src["text"], str(body["body"]), body["point"], body.get("radius"), body.get("type"),
                             body.get("axis"), bool(body.get("remove")))
        try:
            source.save(self.model_path, text, src["stamp"])
        except source.Conflict as e:
            raise ValueError(f"{e}: try again") from None
        return {}

    def rename(self, body):
        """POST api/rename {old, new, section?, references_only?} with text: the edits of the rename
        for the editor's text ({changes, count, section}); without text: the model file renamed
        (the viewer's offer for an element renamed by hand), then rebuilt as after any save."""
        from ..rename import apply_changes, changes

        args = (str(body["old"]), str(body["new"]), body.get("section") or None, bool(body.get("references_only")))
        if "text" in body:
            edits, n, section = changes(str(body["text"]), *args)
            return {"changes": edits, "count": n, "section": section}
        src = source.read(self.model_path)
        edits, n, section = changes(src["text"], *args)
        try:
            source.save(self.model_path, apply_changes(src["text"], edits), src["stamp"])
        except source.Conflict as e:
            raise ValueError(f"{e}: try again") from None
        self.renames = [r for r in self.renames if (r["section"], r["old"]) != (section, args[0])]
        return {"count": n, "section": section}

    def source_stamp(self):
        """The stamp of the model file (fdgen.view.source), for the editor: changed by someone else?"""
        try:
            mtime = self.model_path.stat().st_mtime_ns
        except OSError:
            return None
        if getattr(self, "_source", (None,))[0] != mtime:
            self._source = (mtime, source.stamp(self.model_path.read_bytes()))
        return self._source[1]

    def watch(self, stop):
        while not stop.is_set():
            if self.changed():
                time.sleep(0.1)  # let the editor finish writing
                self._stamps = self._watched()
                self.request(wait=False)
            stop.wait(POLL_SECONDS)


class ViewHandler(BaseHTTPRequestHandler):
    """The routes of one View: view_get / view_post with the URL path below the viewer's root
    ("/" is the page). The app (fdgen.app) serves several views under prefixes this way."""

    view = None

    def log_message(self, *args):
        pass

    def do_GET(self):
        if not self._local():
            return self._send(b"refused", "text/plain", 403)  # (DNS rebinding)
        self.view_get(self.view, self.path)

    def do_POST(self):
        if not self._local():
            return self._send(b"refused", "text/plain", 403)
        self.view_post(self.view, self.path)

    def _local(self):
        """The request names this server by its loopback address (Host): a page of another host
        name that resolves to 127.0.0.1 (DNS rebinding) is refused. The Origin check of the POSTs
        alone does not catch that, its Origin and Host are both the other name."""
        port = self.server.server_address[1]
        return self.headers.get("Host", "") in (f"127.0.0.1:{port}", f"localhost:{port}")

    def _send(self, body, ctype, code=200):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _file(self, path):
        if not path.is_file():
            return self._send(b"not found", "text/plain", 404)
        ctype = mimetypes.guess_type(path.name)[0] or "application/octet-stream"
        if path.suffix == ".js":
            ctype = "text/javascript"
        self._send(path.read_bytes(), ctype)

    def _page(self):
        self._file(WEB / "index.html")

    def view_get(self, view, path):
        url = path.split("?", 1)[0]
        if url == "/":
            return self._page()
        if url == "/api/state":
            return self._send(json.dumps(view.state()).encode(), "application/json")
        if url == "/api/scene":
            return self._send(json.dumps(view.scene).encode(), "application/json")
        if url == "/api/results.csv":
            return self._file(view.csv) if view.csv else self._send(b"", "text/csv")
        if url == "/api/source":
            return self._send(json.dumps(source.read(view.model_path)).encode(), "application/json")
        if url == "/api/layout":
            return self._send(json.dumps(store.read_layout(view.model_path)).encode(), "application/json")
        if url == "/api/schema":
            from ..model import load_schema

            return self._send(json.dumps(load_schema()).encode(), "application/json")
        if url == "/api/notes":
            return self._send(json.dumps(notes.read_notes(view.model_path)).encode(), "application/json")
        if url.startswith("/api/notes/") and url.endswith(".png"):
            return self._file(notes.notes_dir(view.model_path) / Path(url).name)
        if url == "/api/modes":
            from urllib.parse import parse_qs

            query = parse_qs(path.partition("?")[2])
            try:
                data = view.modes(float(query.get("t", ["0"])[0]))
            except Exception as e:  # noqa: BLE001  (shown on the page)
                return self._send(json.dumps({"error": str(e)}).encode(), "application/json", 400)
            return self._send(json.dumps(data).encode(), "application/json")
        if url == "/api/running.csv":
            return self._send(view.partial(), "text/csv")
        if url.startswith("/api/sweep/") and url.endswith(".csv"):
            k = url[len("/api/sweep/"):-4]
            path = view.sweep_csv(int(k)) if k.isdigit() else None
            return self._file(path) if path else self._send(b"not found", "text/plain", 404)
        if url.startswith("/api/runs/") and url.endswith(".csv"):
            k = url[len("/api/runs/"):-4]
            path = view.run_csv(int(k)) if k.isdigit() else None
            return self._file(path) if path else self._send(b"not found", "text/plain", 404)
        if url.startswith("/api/mesh/"):
            k = url.rsplit("/", 1)[1].split(".")[0]
            meshes = view.meshes
            return self._file(meshes[int(k)]) if k.isdigit() and int(k) < len(meshes) else self._send(b"", "text/plain", 404)
        path = (WEB / url.lstrip("/")).resolve()
        if WEB not in path.parents:
            return self._send(b"not found", "text/plain", 404)
        return self._file(path)

    def view_post(self, view, path):
        url = path.split("?", 1)[0]
        n = int(self.headers.get("Content-Length") or 0)
        if n > MAX_POST or self.headers.get("Origin", "").split("//")[-1] not in ("", self.headers.get("Host")):
            return self._send(b"refused", "text/plain", 403)  # only the page of this server
        try:
            body = json.loads(self.rfile.read(n) or b"{}")
            if url == "/api/overrides":
                view.set_overrides(body, wait=False)
                out = view.state()
            elif url == "/api/modes":
                out = view.preview_modes({str(k): float(v) for k, v in (body.get("overrides") or {}).items()},
                                         float(body.get("t", 0.0)))
            elif url == "/api/sweep":
                if body.get("stop") or body.get("clear"):
                    view.stop_sweep(clear=bool(body.get("clear")))
                else:
                    view.start_sweep(str(body["path"]), body["values"])
                out = view.state()
            elif url == "/api/adjoint":
                if body.get("stop") or body.get("clear"):
                    view.stop_adjoint(clear=bool(body.get("clear")))
                else:
                    view.start_adjoint(body)
                out = view.state()
            elif url == "/api/locus":
                values = [float(v) for v in body["values"]][:41]
                out = view.locus(str(body["path"]), values, float(body.get("t", 0.0)))
            elif url.startswith("/api/runs/"):
                rid = int(url.rsplit("/", 1)[1])
                if body.get("delete"):
                    view.delete_run(rid)
                elif "keep" in body or "label" in body:
                    view.mark_run(rid, body.get("keep"), body.get("label"))
                else:
                    view.set_reference(rid if body.get("reference", True) else None)
                out = view.state()
            elif url == "/api/layout":
                if not isinstance(body, dict):
                    raise ValueError("a layout is an object")
                out = {"saved": store.write_layout(view.model_path, body)}
            elif url == "/api/source":
                try:
                    out = {"stamp": source.save(view.model_path, body["text"], body.get("stamp"))}
                except source.Conflict as e:
                    return self._send(json.dumps({"error": str(e), **source.read(view.model_path)}).encode(),
                                      "application/json", 409)
            elif url == "/api/lint":
                from ..rename import renamed

                text = str(body.get("text", ""))
                out = {"diagnostics": source.lint(text, view.model_path.parent),
                       "renames": renamed(str(body["base"]), text) if body.get("base") else []}
            elif url == "/api/rename":
                out = view.rename(body)
            elif url == "/api/flex-interface":
                out = view.flex_interface(body)
            elif url == "/api/notes":
                out = notes.add_note(view.model_path, body.get("text", ""), body.get("context"), body.get("image"))
            elif url.startswith("/api/notes/"):
                nid = int(url.rsplit("/", 1)[1])
                if body.get("delete"):
                    notes.delete_note(view.model_path, nid)
                    out = {}
                else:
                    out = notes.answer_note(view.model_path, nid, done=bool(body.get("done", True)))
            else:
                return self._send(b"not found", "text/plain", 404)
        except (ValueError, KeyError, TypeError, RuntimeError, OSError, np.linalg.LinAlgError) as e:
            return self._send(json.dumps({"error": str(e)}).encode(), "application/json", 400)
        return self._send(json.dumps(out).encode(), "application/json")


def _handler(view):
    return type("Handler", (ViewHandler,), {"view": view})


def serve(view, port=8765, open_browser=True):
    view.rebuild()
    server = ThreadingHTTPServer(("127.0.0.1", port), _handler(view))
    stop = threading.Event()
    threading.Thread(target=view.watch, args=(stop,), daemon=True).start()
    url = f"http://127.0.0.1:{server.server_address[1]}/"
    print(f"freedyn2 view: {url}  (watching {view.model_path.name}; Ctrl+C stops)", flush=True)
    if view.error:
        print(f"freedyn2 view: {view.error}", flush=True)
    if open_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        server.server_close()
        shutil.rmtree(view.workdir, ignore_errors=True)
    return 0


def _data_uri(path):
    ctype = {".svg": "image/svg+xml", ".woff2": "font/woff2"}.get(path.suffix, "application/octet-stream")
    return f"data:{ctype};base64," + base64.b64encode(path.read_bytes()).decode()


def inline_assets(html):
    """The page with its style sheets, fonts and brand images inside (for one HTML file)."""
    def sheet(m):
        css = (WEB / m.group(1)).read_text(encoding="utf-8")
        css = re.sub(r"url\(\./([\w/.-]+)\)", lambda u: f"url({_data_uri(WEB / u.group(1))})", css)
        return f"<style>\n{css}</style>"

    html = re.sub(r'<link rel="stylesheet" href="\./([\w/.-]+)">', sheet, html)
    return re.sub(r'(src|srcset|href)="\./(brand/[\w.-]+\.svg)"', lambda m: f'{m.group(1)}="{_data_uri(WEB / m.group(2))}"', html)


def export(view, path):
    """One HTML file with the viewer, three.js, the scene, the results and the meshes."""
    view.rebuild()
    if view.error:
        raise RuntimeError(view.error)
    html = inline_assets((WEB / "index.html").read_text(encoding="utf-8"))
    data = {"scene": view.scene, "csv": Path(view.csv).read_text(encoding="utf-8") if view.csv else "",
            "meshes": {f"api/mesh/{k}{m.suffix.lower()}": base64.b64encode(m.read_bytes()).decode()
                       for k, m in enumerate(view.meshes)}}
    modules = {name: (WEB / rel).read_text(encoding="utf-8") for name, rel in
               (("three", "vendor/three.module.min.js"), ("three/addons/OrbitControls.js", "vendor/OrbitControls.js"),
                ("three/addons/STLLoader.js", "vendor/STLLoader.js"), ("three/addons/OBJLoader.js", "vendor/OBJLoader.js"),
                ("fdview/channels.js", "channels.js"), ("fdview/plot.js", "plot.js"), ("fdview/panels.js", "panels.js"), ("fdview/runs.js", "runs.js"), ("fdview/fit.js", "fit.js"),
                ("./viewer.js", "viewer.js"))}
    payload = json.dumps(data).replace("</", "<\\/")
    blobs = json.dumps(modules).replace("</", "<\\/")
    boot = ("<script>window.FD_STATIC = " + payload + ";</script>\n"
            "<script>(function(){const m = " + blobs + ";const map = {};"
            "for (const k in m) map[k] = URL.createObjectURL(new Blob([m[k]], {type: 'text/javascript'}));"
            "const s = document.createElement('script'); s.type = 'importmap';"
            "s.textContent = JSON.stringify({imports: map}); document.currentScript.after(s);"
            "const v = document.createElement('script'); v.type = 'module'; v.src = map['./viewer.js'];"
            "document.body.appendChild(v);})();</script>")
    start, end = html.index("<!-- modules -->"), html.index("<!-- /modules -->") + len("<!-- /modules -->")
    Path(path).write_text(html[:start] + boot + html[end:], encoding="utf-8")
    shutil.rmtree(view.workdir, ignore_errors=True)
    return Path(path)
