"""Read and validate a YAML model, write the runtime model file (.fdm)."""

import copy
import functools
import json
import math
import re
import warnings
from pathlib import Path

import jsonschema
import numpy as np
import yaml

from . import forces
from . import joints as joint_types
from .geometry import rotation_matrix
from . import curve_forces, drivers, extensions, flex_body, formulas, hardpoints, plugin, resources, rigid_body, shapes, splines
from .flex import default_damping, load_modal, select_modes
from .measures import POSITION_MEASURES
from .errors import ModelError  # noqa: F401  (re-exported: fdgen.model.ModelError)

SCHEMA_PATH = resources.path("schema/model.schema.json")
FDM_VERSION = 1


def load_schema():
    """The JSON schema of the model file, with what the extensions add (fdgen.extensions)."""
    schema = json.loads(SCHEMA_PATH.read_text(encoding="utf-8"))
    for ext in extensions.extensions():
        ext.schema(schema)
    return schema


@functools.lru_cache(maxsize=1)
def _validator():
    """The schema's validator, made once (jsonschema.validate checks the schema itself on every call)."""
    schema = load_schema()
    cls = jsonschema.validators.validator_for(schema)
    cls.check_schema(schema)
    return cls(schema)


LOADER = getattr(yaml, "CSafeLoader", yaml.SafeLoader)  # libyaml if PyYAML has it (much faster)


def load_yaml(path):
    with open(path, encoding="utf-8") as f:
        return yaml.load(f, Loader=LOADER)


def _data_path(path, base_dir):
    path = Path(path)
    return path if path.is_absolute() else Path(base_dir or ".") / path


def _check_bodies(owner, names, bodies):
    for b in names:
        if b != "ground" and b not in bodies:
            raise ModelError(f"{owner}: unknown body {b}")


def _solver(s):
    s = dict(s)
    if "rho_inf" in s:  # generalized-alpha instead of HHT
        if "alpha" in s:
            raise ModelError("solver: alpha (HHT) and rho_inf (generalized-alpha) exclude each other")
    else:
        s.setdefault("alpha", -0.1)
    if s.get("adaptive"):
        s.setdefault("controller", "pi")
    s.setdefault("form", "arnold_bruls")
    s.setdefault("output_step", s["step"])
    s.setdefault("newton_tol", 1e-10)
    s.setdefault("max_newton", 25)
    if s.get("newton") == "fixed":
        s.setdefault("newton_iterations", 2)
    ratio = s["output_step"] / s["step"]
    # with the step size control (adaptive, .fds models) step is the largest step and the steps end
    # at the output times (exact_output), as in the importer of .fds files
    if not s.get("adaptive") and abs(ratio - round(ratio)) > 1e-9 * ratio:
        raise ModelError("solver.output_step must be an integer multiple of solver.step")
    return s


def _body(name, b, base_dir):
    b = dict(b)
    b.setdefault("position", [0.0, 0.0, 0.0])
    b.setdefault("orientation", [1.0, 0.0, 0.0, 0.0])
    b.setdefault("velocity", [0.0, 0.0, 0.0])
    b.setdefault("angular_velocity", [0.0, 0.0, 0.0])
    n = math.sqrt(sum(t * t for t in b["orientation"]))
    if n == 0:
        raise ModelError(f"body {name}: orientation must not be zero")
    if abs(n - 1) > 1e-9:
        warnings.warn(f"body {name}: orientation |theta| = {n}, normalized")
    b["orientation"] = [t / n for t in b["orientation"]]
    if "flex" in b and "material" not in b["flex"]:  # surface bodies: after the joints (fem.surface)
        _flex(name, b, base_dir)
    if "shapes" in b:
        b["shapes"] = shapes.validate_shapes(f"body {name}", b["shapes"], b, base_dir)
    return b


def _flex(name, b, base_dir):
    """Flexible body: the modal data file (absolute path), mass and principal moments from it
    (for checks, shapes and the viewer; the element uses the invariants)."""
    flex = b["flex"] = dict(b["flex"])
    if "fem" in flex:  # own FE reduction: the modal data file is made (and cached) from the mesh
        from .fem import modal_file
        fem = _data_path(flex["fem"], base_dir)
        if not fem.is_file():
            raise ModelError(f"body {name}: FE model {fem} not found")
        flex["fem"] = str(fem.resolve())
        try:
            flex["modal"] = str(modal_file(fem, flex.get("interfaces"), flex.get("modes", 20), base_dir=base_dir,
                                         name=name, flex=flex))
        except (ModelError, FileNotFoundError, ValueError) as e:
            raise ModelError(f"body {name}: {e}") from None
    path = _data_path(flex["modal"], base_dir)
    if not path.is_file():
        raise ModelError(f"body {name}: modal data file {path} not found")
    flex["modal"] = str(path.resolve())
    try:
        if "max_frequency" in flex or flex.get("exclude_modes"):  # the selected modes, as a file of their own
            flex.setdefault("modal_all", flex["modal"])
            flex["modal"] = str(select_modes(flex["modal_all"], flex.get("max_frequency"),
                                             [int(m) for m in flex.get("exclude_modes") or []]))
        data = load_modal(flex["modal"])
    except ModelError as e:
        raise ModelError(f"body {name}: {e}") from None
    if "mass" in b and abs(data.mass / b["mass"] - 1) > 0.05:
        warnings.warn(f"body {name}: flexible, its mass {data.mass:g} from the modal data differs from mass "
                      f"{b['mass']:g} (density, units?)")
    c = data.center_of_mass()
    Jc = data.I7 - data.mass * (np.dot(c, c) * np.eye(3) - np.outer(c, c))
    J, axes = np.linalg.eigh(Jc)
    if np.linalg.det(axes) < 0:
        axes[:, 2] *= -1
    b["mass"] = float(data.mass)
    b["inertia"] = [float(max(x, 1e-12 * np.trace(Jc))) for x in J]
    # where the principal inertia sits in the body frame (the center of mass is not its origin):
    # the default shape of the body, the box of its inertia (fdgen.shapes.default_shapes)
    flex["principal_frame"] = {"position": [float(x) for x in c], "orientation": shapes.euler_parameters(axes).tolist()}
    if "damping" not in flex:  # as Adams: 1 % / 10 % / 100 % below 100 Hz / below 1000 Hz / above
        flex["damping"] = default_damping(data.frequencies)
        flex["damping_default"] = True
    flex.setdefault("rotation_coupling", True)
    flex.setdefault("quadratic_inertia", True)
    if data.nm == 0:
        raise ModelError(f"body {name}: the modal data has no elastic modes")


def _warn_body_frame(bodies, measures, sensors):
    """Measures and sensors use the body frame of a flexible body (its floating reference
    frame, not a material point): the deformation is not in them."""
    flex = {b for b, body in bodies.items() if "flex" in body}
    if not flex:
        return
    for name, m in measures.items():
        used = sorted(flex & {m.get("body1"), m.get("body2"), m.get("frame")})
        if used:
            warnings.warn(f"measure {name}: on the body frame of the flexible body {', '.join(used)} (its floating "
                          "frame): the deformation is not in it")
    for sn in sensors:
        if sn["body1"] in flex:
            warnings.warn(f"sensor {sn['name']}: on the body frame of the flexible body {sn['body1']}: the "
                          "deformation is not in it")


def _joint(name, j, bodies):
    fix = joint_types.PRESETS.get(j["type"]) if j["type"] != "generic" else j.get("fix")
    if fix is None:
        raise ModelError(f"joint {name}: type generic needs a fix list")
    _check_bodies(f"joint {name}", (j["body1"], j.get("body2", "ground")), bodies)
    if j["body1"] == "ground":
        raise ModelError(f"joint {name}: body1 must be a body (body2 may be ground)")
    t = np.array(j.get("orientation", [1.0, 0.0, 0.0, 0.0]), dtype=float)
    out = {
        "name": name, "type": j["type"], "body1": j["body1"], "body2": j.get("body2", "ground"),
        "location": list(j.get("location", [0.0, 0.0, 0.0])),
        "frame": rotation_matrix(t / np.linalg.norm(t)).tolist(), "fix": list(fix),
    }
    _joint_node(out, j, bodies)
    return out


def _joint_node(out, j, bodies):
    """A joint at a node of a flexible body: the node label (checked), location defaults to the
    node position at t = 0. Flexible bodies without a node: the joint acts on the body frame."""
    flex = out["body2"] if out["body2"] != "ground" else out["body1"]
    if any("flex" in bodies[b] and "modal" not in bodies[b]["flex"] for b in (out["body1"], out["body2"])
           if b != "ground"):
        return  # a body meshed from its surface: nodes are set by fem.surface.prepare
    if "node" not in j:  # fem.surface.prepare attaches it to the interface node at its location
        return
    if "flex" not in bodies[flex]:
        raise ModelError(f"joint {out['name']}: node needs a flexible body as body2 (or body1 of a joint with the "
                         f"ground), {flex} is rigid")
    if out["body2"] != "ground" and "flex" in bodies[out["body1"]]:
        raise ModelError(f"joint {out['name']}: two flexible bodies, the node is on body2 ({flex}); body1 "
                         "would act on its body frame")
    data = load_modal(bodies[flex]["flex"]["modal"])
    try:
        k = data.node_index(j["node"])
    except KeyError as e:
        raise ModelError(f"joint {out['name']}: {e.args[0]} of body {flex}") from None
    out["node"] = int(j["node"])
    if "location" not in j:
        b = bodies[flex]
        out["location"] = (np.array(b["position"]) + rotation_matrix(np.array(b["orientation"]))
                           @ data.node_positions[k]).tolist()


_FORCE_KEYS = {"spring_damper": ["stiffness"], "torsion_spring": ["stiffness"], "force": ["vector"],
               "torque": ["vector"], "bushing": ["stiffness", "rot_stiffness"], "expression_force": ["force"],
               "curve_force": ["measure", "curve"], "curve_torque": ["measure", "curve", "axis"],
               "expression_torque": ["torque", "axis"], "tire": [], "contact": ["stiffness", "radius"]}


def _force(name, f, bodies, road, base_dir):
    f = dict(f, name=name)
    f.setdefault("body2", "ground")
    _check_bodies(f"force {name}", (f["body1"], f["body2"]), bodies)
    if f["body1"] == "ground":
        raise ModelError(f"force {name}: body1 must be a body (body2 may be ground)")
    for key in _FORCE_KEYS.get(f["type"], []):  # types of extensions check their keys themselves
        if key not in f:
            raise ModelError(f"force {name}: {f['type']} needs {key}")
    if f["type"] == "tire":
        if f["body2"] != "ground":
            raise ModelError(f"force {name}: a tire acts between a wheel and the ground")
        f["road"] = dict(road or {})
    if f["type"] in ("force", "torque") and f["body2"] != "ground":
        raise ModelError(f"force {name}: {f['type']} acts on body1 only")
    for ext in extensions.extensions():
        f = ext.validate_force(f, base_dir)
    return f


def _sensor(name, sn, bodies):
    _check_bodies(f"sensor {name}", [sn["body1"]], bodies)
    if sn["body1"] == "ground":
        raise ModelError(f"sensor {name}: body1 must be a body")
    o = np.asarray(sn.get("orientation", [1.0, 0.0, 0.0, 0.0]), dtype=float)
    if not np.linalg.norm(o) > 0:
        raise ModelError(f"sensor {name}: orientation must not be zero")
    return dict(sn, name=name, orientation=list(o / np.linalg.norm(o)))


def _measure(name, m, bodies):
    m = dict(m)
    m.setdefault("body2", "ground")
    _check_bodies(f"measure {name}", [m[k] for k in ("body1", "body2", "frame") if m.get(k) not in (None, "global")],
                  bodies)
    if m["type"] == "direction" and "vector" not in m:
        raise ModelError(f"measure {name}: direction needs vector")
    if m["type"] in ("displacement", "velocity", "direction", "angular_velocity") and "component" not in m:
        raise ModelError(f"measure {name}: {m['type']} needs component")
    return m


def _spline(name, sp, base_dir):
    sp = dict(sp)
    if "file" in sp:
        if "x" in sp or "y" in sp:
            raise ModelError(f"spline {name}: give either x / y or file")
        cols = sp.get("columns", [0, 1])
        try:
            sp["x"], sp["y"] = splines.read_table(_data_path(sp["file"], base_dir), sp.get("header_lines", 0),
                                                  cols[0], cols[1])
        except (OSError, ValueError) as e:
            raise ModelError(f"spline {name}: {e}") from None
    elif "x" not in sp or "y" not in sp:
        raise ModelError(f"spline {name}: needs x and y or file")
    try:
        splines.coefficients(sp["x"], sp["y"], sp.get("type", "akima"))
    except ValueError as e:
        raise ModelError(f"spline {name}: {e}") from None
    if len(sp["x"]) != len(sp["y"]):
        raise ModelError(f"spline {name}: x and y need the same length")
    return sp


def _road(road, base_dir):
    """Road of the tires: the analytic road (harmonics, slope, patch) or an OpenCRG file."""
    road = dict(road or {})
    if "crg" not in road:
        if "crg_friction" in road or "position" in road or "heading" in road:
            raise ModelError("road: crg_friction, position and heading belong to an OpenCRG road (crg)")
        return road
    mixed = {"harmonics", "slope", "patch"} & set(road)
    if mixed:
        raise ModelError(f"road: {sorted(mixed)} are analytic road keys, not for an OpenCRG road")
    for key in ("crg", "crg_friction"):
        if key in road:
            path = _data_path(road[key], base_dir).resolve()
            if not path.is_file():
                raise ModelError(f"road: {key} file {path} not found")
            road[key] = str(path)
    return road


def _checks(spec, base_dir):
    """References of the results (fdgen.checks); curve files absolute."""
    spec = dict(spec or {})
    curves = []
    for c in spec.get("curves", []):
        path = _data_path(c["file"], base_dir).resolve()
        if not path.is_file():
            raise ModelError(f"checks: curve file {path} not found")
        curves.append(dict(c, file=str(path)))
    if curves:
        spec["curves"] = curves
    return spec


def _driver(name, d, measures):
    if d["measure"] not in measures:
        raise ModelError(f"driver {name}: unknown measure {d['measure']}")
    if measures[d["measure"]]["type"] not in POSITION_MEASURES:
        raise ModelError(f"driver {name}: the measure must be a displacement, distance or angle")
    return dict(d)


ID_SECTIONS = ("bodies", "joints", "forces", "measures", "sensors", "drivers", "splines", "frames", "parameters",
               "inputs", "outputs", "points")
ID = re.compile(json.loads(SCHEMA_PATH.read_text(encoding="utf-8"))["$defs"]["id"]["pattern"])  # the schema's
LONG_FORM = ("parameters", "inputs", "outputs", "points")  # {value: ..., id: ...} for a value with an id


def element_ids(model):
    """{id: (section, name)} of the elements of a (raw or resolved) model with an id; shapes as
    (section, name, index) and the ground's as ("ground", None, index). An id used twice is an
    error naming both elements."""
    found = {}

    def add(i, where):
        if not isinstance(i, str) or not ID.match(i):
            raise ModelError(f"{' '.join(map(str, where[:2]))}: id {i!r}: letters, digits and _ . : / + = -, "
                             "starting with a letter or digit")
        if i in found:
            raise ModelError(f"id {i} used twice: {' '.join(map(str, found[i][:2]))} and {' '.join(map(str, where[:2]))}")
        found[i] = where

    for section in ID_SECTIONS:
        entries = model.get(section)
        for name, e in (entries.items() if isinstance(entries, dict) else ()):
            if isinstance(e, dict) and "id" in e:
                add(e["id"], (section, name))
            for k, s in enumerate(e.get("shapes") or [] if isinstance(e, dict) else []):
                if isinstance(s, dict) and "id" in s:
                    add(s["id"], (section, name, k))
    for k, s in enumerate((model.get("ground") or {}).get("shapes") or []):
        if isinstance(s, dict) and "id" in s:
            add(s["id"], ("ground", None, k))
    return found


def _short_forms(model):
    """A copy of the model with the long forms {value: ..., id: ...} of parameters, inputs,
    outputs and points replaced by their values and all ids taken out (the generator does not
    use them)."""
    model = copy.deepcopy(model)
    for section in LONG_FORM:
        entries = model.get(section)
        if not isinstance(entries, dict):
            continue
        for name, e in entries.items():
            if isinstance(e, dict) and "value" in e:
                extra = set(e) - {"value", "id"}
                if extra:
                    raise ModelError(f"{section}.{name}: the long form has value and id only, not {', '.join(sorted(extra))}")
                entries[name] = e["value"]
    _strip_ids(model)
    return model


def _strip_ids(model):
    """The ids out of the elements; in place."""
    for section in ID_SECTIONS:
        for e in (model.get(section) or {}).values():
            if isinstance(e, dict):
                e.pop("id", None)
                for s in e.get("shapes") or []:
                    s.pop("id", None)
    for s in (model.get("ground") or {}).get("shapes") or []:
        s.pop("id", None)


def _schema_check(model):
    try:
        error = jsonschema.exceptions.best_match(_validator().iter_errors(model))
        if error is not None:
            raise error
    except jsonschema.ValidationError as e:
        hint = ' (empty: a "#" in YAML starts a comment; formulas start with "=")' if e.instance is None else ""
        raise ModelError(f"schema: {e.message} at {list(e.absolute_path)}{hint}") from None


def _check_finite(node, path=()):
    """NaN and infinity (YAML .nan, .inf, 1e999) are no values of a model: the schema's bounds
    do not catch them (every comparison with NaN is false)."""
    if isinstance(node, float) and not math.isfinite(node):
        raise ModelError(f"{node} at {list(path)}: not a finite number")
    if isinstance(node, dict):
        for k, v in node.items():
            _check_finite(v, path + (k,))
    elif isinstance(node, list):
        for i, v in enumerate(node):
            _check_finite(v, path + (i,))


def validate(model, base_dir=None, prepare_flex=True):
    """Validate against the JSON schema and the model rules; fill defaults. base_dir: directory
    relative data files (spline tables, .tir files) are read from (default: the current one).
    prepare_flex: mesh and reduce the flexible bodies and attach joints and forces to their
    interface nodes (fdgen.fem.surface); False for tools that need the model before that."""
    _check_finite(model)
    try:
        ids = {i: list(where) for i, where in element_ids(model).items()} if isinstance(model, dict) else {}
        if isinstance(model, dict):
            model = _short_forms(model)  # {value: 5000, id: ...} -> 5000
        model, parameter_refs = formulas.resolve(model)  # "=k_susp" in number fields
        model, point_refs = hardpoints.resolve(model)  # "location: uca_outer" (points, frames)
    except ModelError:
        raise
    except (AttributeError, TypeError, ValueError, KeyError) as e:
        # a section or an entry of the wrong type (bodies: a string): the schema says what is wrong
        _schema_check(model)
        raise ModelError(f"invalid model: {e}") from None
    _schema_check(model)
    solver = _solver(model["solver"])
    section = lambda key: (model.get(key) or {}).items()
    bodies = {name: _body(name, b, base_dir) for name, b in model["bodies"].items()}
    ground = shapes.validate_shapes("ground", (model.get("ground") or {}).get("shapes"), None, base_dir)
    joints = [_joint(name, j, bodies) for name, j in section("joints")]
    road = _road(model.get("road"), base_dir)
    forces = [_force(name, f, bodies, road, base_dir) for name, f in section("forces")]
    if prepare_flex and any("flex" in b for b in bodies.values()):
        from .fem.surface import prepare  # rigid to flex, joints and forces at interface nodes
        prepare(bodies, joints, forces, base_dir)
    measures = {name: _measure(name, m, bodies) for name, m in section("measures")}
    sensors = [_sensor(name, sn, bodies) for name, sn in section("sensors")]
    _warn_body_frame(bodies, measures, sensors)
    parameters = dict(model.get("parameters") or {})
    inputs = {name: float(v) for name, v in (model.get("inputs") or {}).items()}
    model_splines = {name: _spline(name, sp, base_dir) for name, sp in section("splines")}
    drivers = {name: _driver(name, d, measures) for name, d in section("drivers")}
    for f in forces:  # curve forces: a measure and a spline of the model
        if f["type"] in curve_forces.CURVE_TYPES:
            if f["type"] == "curve_force" and "axis" in f:
                raise ModelError(f"force {f['name']}: a curve_force has a direction, no axis (a torque: curve_torque)")
            if f["type"] == "curve_torque" and ({"direction", "point1", "point2"} & set(f)):
                raise ModelError(f"force {f['name']}: a curve_torque has an axis, no direction or points")
            if f["measure"] not in measures:
                raise ModelError(f"force {f['name']}: measure {f['measure']!r} unknown (measures: {sorted(measures)})")
            if f["curve"] not in model_splines:
                raise ModelError(f"force {f['name']}: curve {f['curve']!r} is not a spline (splines: {sorted(model_splines)})")
    for f in forces:  # characteristic curves of springs: splines of the model
        if f["type"] in ("spring_damper", "torsion_spring"):
            for key in ("stiffness", "damping"):
                v = f.get(key)
                if isinstance(v, str) and v not in model_splines:
                    raise ModelError(f"force {f['name']}: {key} {v!r} is not a spline (splines: {sorted(model_splines)})")
                if isinstance(v, list):
                    raise ModelError(f"force {f['name']}: {key} is a number or the name of a spline")
    outputs = {name: str(e) for name, e in section("outputs")}
    taken = (set(bodies) | {j["name"] for j in joints} | {f["name"] for f in forces} | {sn["name"] for sn in sensors}
             | set(drivers))
    if set(outputs) & taken:
        raise ModelError(f"outputs: names already used by bodies, joints, forces, sensors or drivers: "
                         f"{sorted(set(outputs) & taken)}")
    names = [set(parameters), set(measures), set(inputs)]
    clash = {n for i, a in enumerate(names) for b in names[i + 1:] for n in a & b}
    clash |= {"t", "pi"} & set().union(*names)
    if clash:
        raise ModelError(f"names used twice or reserved (t, pi): {sorted(clash)}")
    return {"model": model["model"], "bodies": bodies, "joints": joints, "forces": forces,
            "parameters": parameters, "inputs": inputs, "measures": measures, "sensors": sensors, "splines": model_splines, "drivers": drivers, "outputs": outputs,
            "gravity": list(model.get("gravity", [0, 0, 0])), "solver": solver, "road": road,
            "ground_shapes": ground, "checks": _checks(model.get("checks"), base_dir),
            "parameter_refs": sorted(parameter_refs), "points": dict(model.get("points") or {}),
            "frames": dict(model.get("frames") or {}), "point_refs": point_refs, "ids": ids}


def _fmt(values):
    return " ".join(repr(float(v)) for v in values)


def _connected(names, layout):
    """coords and dofs lines of an element connecting the bodies names; their element type."""
    types = {layout[b][0] for b in names}
    return types, [
        "coords " + " ".join(str(i) for b in names for i in layout[b][1]),
        "dofs " + " ".join(str(i) for b in names for i in layout[b][2]),
    ]


def write_fdm(model, path):
    """Write the plain-text model file read by the runtime.

    Global layout: stored coordinates q (nq), x = [qdd (nv); lam (nc)]. Each element lists its
    global coordinate, velocity dof and constraint indices and its parameters p; bodies also
    their initial coordinates q and the user velocity input u that the element's generated init
    function maps to qd. Joints are written as their primitive constraint elements, which
    reference the coordinates and dofs of the connected bodies.
    """
    if model["joints"] and model["solver"].get("alpha", 0.0) == 0.0 and "rho_inf" not in model["solver"]:
        # Trapezoidal rule with index-3 constraints: a (-1)^n mode of lambda grows (docs/findings.md).
        warnings.warn(f"{model['model']}: alpha = 0 is unstable with joints, use alpha < 0 (e.g. -0.01)")
    if model["joints"] and model["solver"].get("rho_inf") == 1.0:
        warnings.warn(f"{model['model']}: rho_inf = 1 (no numerical damping) is unstable with joints, use rho_inf < 1 "
                      "(e.g. 0.9)")
    s = model["solver"]
    keys = {"form": "hht_form"}  # model key -> runtime key, where they differ
    solver = " ".join(
        f"{keys.get(k, k)} {int(s[k]) if isinstance(s[k], bool) else s[k]!r}".replace("'", "")
        for k in ("alpha", "form", "end_time", "step", "output_step", "output_begin", "newton_tol",
                  "max_newton", "newton", "newton_iterations", "adaptive", "h_min", "eps", "exact_output", "vproj_tol",
                  "error_norm", "statics", "rho_inf", "controller", "event_tol")
        if k in s
    )
    lines = [f"freedyn2_model {FDM_VERSION}", f"name {model['model']}", f"solver {solver}"]
    road = model.get("road") or {}
    if "crg" in road:  # OpenCRG road, evaluated by the runtime (fd::Road)
        place = road.get("position", [0.0, 0.0, 0.0])
        lines += [f"road_crg {road['crg']}", f"road_friction {float(road.get('friction', 1.0))!r}",
                  f"road_place {_fmt([*place, road.get('heading', 0.0)])}"]
        if "crg_friction" in road:
            lines.append(f"road_friction_crg {road['crg_friction']}")
    # runtime inputs (fd::System::set_input): name and default; each element that uses one
    # lists its offset in p ("inputs name:offset")
    lines += [f"input {name} {float(v)!r}" for name, v in (model.get("inputs") or {}).items()]
    gravity = model.get("gravity", [0.0, 0.0, 0.0])
    nq = nv = nc = 0  # stored coordinates, velocity dofs, constraints
    layout = {}  # body -> (element type, coords, dofs)
    flex_layout = {}  # flexible body -> (coords, dofs of the modal coordinates)
    for name, b in model["bodies"].items():
        if "flex" in b:  # frame (connectors see it as a Lie group rigid body), modal coordinates, terms
            flex_lines, coords, dofs, nq1, nv1 = flex_body.fdm_elements(name, b, gravity, nq, nv)
            layout[name] = ("rigid_body", coords, dofs)
            flex_layout[name] = (list(range(nq + 7, nq1)), list(range(nv + 6, nv1)))
            nq, nv = nq1, nv1
            lines += flex_lines
            continue
        element = b.get("element", "rigid_body")
        if element == "rigid_body":  # Lie group: 7 stored coordinates, 6 velocity dofs
            n_coords, n_dofs, n_cons = rigid_body.NQ, rigid_body.NV, 0
        elif element == "rigid_body_euler":  # absolute coordinates + normalization constraint
            n_coords, n_dofs, n_cons = rigid_body.NQ, rigid_body.NQ, 1
        else:
            raise ModelError(f"body {name}: unknown element type {element}")
        layout[name] = (element, list(range(nq, nq + n_coords)), list(range(nv, nv + n_dofs)))
        lines += [
            f"element {element} {name}",
            "coords " + " ".join(map(str, range(nq, nq + n_coords))),
            "dofs " + " ".join(map(str, range(nv, nv + n_dofs))),
            "cons " + " ".join(map(str, range(nc, nc + n_cons))),
            "p " + _fmt([b["mass"], *b["inertia"], *gravity]),
            "q " + _fmt([*b["position"], *b["orientation"]]),
            "u " + _fmt([*b["velocity"], *b["angular_velocity"]]),
            f"jacobian {b.get('jacobian', 'full')}",
            f"newmark {b.get('newmark', 'standard')}",
            "end",
        ]
        nq, nv, nc = nq + n_coords, nv + n_dofs, nc + n_cons

    def connector(element, name, names, p, constrained, owner, extra=()):
        """Lines of an element without coordinates of its own (joint primitive, force, driver)."""
        nonlocal nc
        types, idx = _connected(names, layout)
        if len(types) != 1:
            raise ModelError(f"{owner}: bodies of different element types")
        cons = f"cons {nc}" if constrained else "cons "
        nc += constrained
        return [f"element {element} {name}", *idx, cons, "p " + _fmt(p), *extra, "end"]

    euler = lambda names: "_euler" if {layout[b][0] for b in names} == {"rigid_body_euler"} else ""
    for joint in model.get("joints", []):
        for kind, suffix, names, p in joint_types.primitives(joint, model["bodies"]):
            con = nc
            lines += connector(kind + euler(names), f"{joint['name']}.{suffix}", names, p, True,
                               f"joint {joint['name']}")
            if "node" in joint:  # mode terms of the primitive at the node, same constraint row
                flex = names[-1]
                data = load_modal(model["bodies"][flex]["flex"]["modal"])
                k = data.node_index(joint["node"])
                ec, ed = flex_layout[flex]
                _, idx = _connected(names, layout)
                for i, (nkind, np_) in enumerate(flex_body.node_terms(kind, p, data.Phi[k], data.Psi[k])):
                    lines += [f"element {nkind} {joint['name']}.{suffix}.mode{i + 1}", f"{idx[0]} {ec[i]}",
                              f"{idx[1]} {ed[i]}", f"cons {con}", "p " + _fmt(np_), "end"]
    # model plugin: expression forces, drivers and the element types of extensions, shared types
    custom = plugin.plugin_elements(model)
    if custom:
        lib = plugin.generate_plugin(model, Path(path).parent, elements=custom)
        lines.insert(3, f"plugin {lib.name}")
    in_plugin = {pe[0]: (pe[1], pe[2], pe[3]) for pe in custom}
    input_slots = {pe[0]: getattr(pe, "inputs", {}) for pe in custom}
    spline_slots = {pe[0]: getattr(pe, "splines", ()) for pe in custom}

    def input_lines(name):
        slots = input_slots.get(name)
        lines = ["inputs " + " ".join(f"{k}:{o}" for k, o in slots.items())] if slots else []
        return lines + spline_lines(spline_slots.get(name))

    for force in model.get("forces", []):
        if force["name"] in in_plugin:
            kind, names, p = in_plugin[force["name"]]
        else:
            el = (curve_forces.element(force, model) if force["type"] in curve_forces.CURVE_TYPES
                  else forces.element(force, model["bodies"], model.get("splines")))
            kind, names, p = el
            kind += euler(names)
        # tires on the OpenCRG road: the runtime sets their road plane at this offset of p
        offset = forces.LOCAL_ROAD_OFFSET.get(kind.removesuffix("_euler"), extensions.road_offset(kind))
        extra = [f"road {offset}"] if offset is not None else []
        extra += input_lines(force["name"])
        if force["name"] not in in_plugin:
            extra += spline_lines(getattr(el, "splines", ()))
        lines += connector(kind, force["name"], names, p, False, f"force {force['name']}", extra)
    for sensor in model.get("sensors", []):
        kind, names, p = forces.sensor_element(sensor, model["bodies"], gravity)
        lines += connector(kind + euler(names), sensor["name"], names, p, False, f"sensor {sensor['name']}")
    for name, d in (model.get("drivers") or {}).items():  # prescribed motion: one constraint each
        if name in in_plugin:
            tname, names, p = in_plugin[name]
            lines += connector(tname, name, names, p, True, f"driver {name}", input_lines(name))
        else:  # along a curve of time: a library type
            el = drivers.library_driver(model, name, d)
            lines += connector(el[0], name, el[1], el[2], True, f"driver {name}", spline_lines(el.splines))
    for name in model.get("outputs") or {}:  # output channels: no loads, no constraints
        tname, names, p = in_plugin[name]
        lines += connector(tname, name, names, p, False, f"output {name}", input_lines(name))
    Path(path).write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")


def spline_lines(calls):
    """fdm lines of the spline calls of an element, in call order: the segment offset in p, the
    number of points and the table x, y, b, c, d (the runtime selects the segment)."""
    return [f"spline {seg} {tab.shape[1]} " + _fmt(tab.ravel()) for seg, tab in calls or ()]


def data_files(model_path):
    """Relative paths of the data files a model file reads (crg, crg_friction, tir, file, data, and
    of flexible bodies fem, modal, stl) that exist next to it."""
    found = []

    def walk(x):
        if isinstance(x, dict):
            for k, v in x.items():
                if k in ("crg", "crg_friction", "tir", "file", "data", "fem", "modal", "stl") and isinstance(v, str):
                    p = Path(v)
                    if not p.is_absolute() and ".." not in p.parts and (model_path.parent / p).is_file():
                        found.append(p)
                else:
                    walk(v)
        elif isinstance(x, list):
            for v in x:
                walk(v)

    try:
        walk(load_yaml(model_path))
    except (OSError, yaml.YAMLError):
        return []
    return sorted(set(found))
