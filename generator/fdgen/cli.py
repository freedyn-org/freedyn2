"""freedyn2: read a model (.fd2 or legacy .fds), build it and simulate it in one call.

  freedyn2 run model.fds [-o result.csv] [--profile v2|legacy] [--workdir DIR] [-- runtime options]
  freedyn2 view model.fd2 [result.csv] [--no-run] [--export page.html] [-- runtime options]
  freedyn2 check model.fd2 [result.csv | --run] [-- runtime options]
  freedyn2 mcp                                           (MCP server for assistants, fdgen.mcp_server)
  freedyn2 examples [name [-o dir]]                     (list the examples, copy one)
  freedyn2 gui [model ...] [--browser]                  (the app: start page and viewers, fdgen.app)
  freedyn2 update-check                                  (is there a newer release? fdgen.update)
  freedyn2 compare model.fds ... --legacy <FreeDyn>     (legacy/benchmark.py: a developer tool, in a
                                                         checkout of the repository only)
  freedyn2 setup-mcp [--client claude-desktop|claude-code|all] [--remove] [--dry-run]  (fdgen.mcp_setup)
  freedyn2 config [key [value]] | freedyn2 doctor     (fdgen.doctor)
  freedyn2 convert model.fds [-o model.fd2] [--profile v2|legacy] [--force]   (fdgen.convert)
  freedyn2 flex-export model.fd2 body [-o body.bdf]   (fdgen.fem.surface: the FE model of a meshed body)
  freedyn2 modal-stress model.fd2 body [result.csv] [-o dir]   (fdgen.flex.modal_stress: modal stresses for fatigue)
  freedyn2 flex-info file.fdflex|file.mtx [--mtx out.mtx] [--fdflex out.fdflex]   (modal data: show, convert)
  freedyn2 rename model.fd2 old new [--section bodies|joints|...]   (fdgen.rename)
  freedyn2 fmu model.fd2 [-o model.fmu] [--fmi 2|3]   (fdgen.fmu: an FMU for co-simulation)
  freedyn2 import-onshape <assembly URL> [-o model.fd2] [--no-meshes] [--force | --update]  (fdgen.onshape)

`run` imports the model, writes the runtime model file (.fdm) and, for models with expression
forces or drivers, compiles the model plugin; then it runs the runtime `freedyn2_run`. Building
(once per model) and simulating are timed separately. The runtime is found by --runtime, the
environment variable FREEDYN2_RUN, build/freedyn2_run of this repository or the PATH.
`view` shows the model and its results in the web browser (fdgen.view.server). `check` prints
the checks of the model and its results (fdgen.checks); exit status 1 on errors or failed
references.
"""

import argparse
import os
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path

from . import resources
from .files import model_files

ROOT = resources.REPOSITORY


EXE = ".exe" if sys.platform == "win32" else ""
BUILD_DIRS = [ROOT / "build", ROOT / "build" / "Release", ROOT / "build" / "RelWithDebInfo"]  # single/multi-config


def find_tool(name, path=None, env=None):
    """A runtime program (freedyn2_run, freedyn2_road): path, the environment variable env, the
    installed package (fdgen/bin), the build directory of this repository, the PATH; None if not
    found."""
    candidates = [path, os.environ.get(env) if env else None, resources.PACKAGE / "bin" / (name + EXE),
                  *(d / (name + EXE) for d in BUILD_DIRS), shutil.which(name)]
    for c in candidates:
        if c and Path(c).is_file():
            return Path(c).resolve()
    return None


def find_runtime(path=None):
    rt = find_tool("freedyn2_run", path, "FREEDYN2_RUN")
    if rt is None:
        raise FileNotFoundError("freedyn2_run not found: build it (cmake) or pass --runtime / set FREEDYN2_RUN")
    return rt


def load(path, profile="v2"):
    """Validated internal model of a .fd2 or legacy .fds file."""
    from .fds import load_fds
    from .model import load_yaml, validate

    path = Path(path)
    return load_fds(path, profile) if path.suffix.lower() == ".fds" else validate(load_yaml(path), path.parent)


def build(path, workdir, profile="v2"):
    """Import the model and write <workdir>/<model>.fdm (plus its plugin). Returns (fdm, model, seconds)."""
    from .model import write_fdm

    t0 = time.perf_counter()
    model = load(path, profile)
    fdm = Path(workdir) / f"{model['model']}.fdm"
    write_fdm(model, fdm)
    return fdm, model, time.perf_counter() - t0


def simulate(runtime, fdm, csv_path, options=(), env=None):
    """Run the runtime; returns (wall-clock seconds, stdout)."""
    t0 = time.perf_counter()
    r = subprocess.run([str(runtime), str(fdm), "-o", str(csv_path), *options], capture_output=True, text=True, env=env)
    seconds = time.perf_counter() - t0
    if r.returncode != 0:
        raise RuntimeError(f"{runtime.name} failed:\n{r.stdout}{r.stderr}")
    return seconds, r.stdout


def run(args):
    runtime = find_runtime(args.runtime)
    with tempfile.TemporaryDirectory() as tmp:
        workdir = Path(args.workdir or tmp)
        workdir.mkdir(parents=True, exist_ok=True)
        fdm, model, build_seconds = build(args.model, workdir, args.profile)
        csv_path = Path(args.output or f"{model['model']}.csv").resolve()
        sim_seconds, stdout = simulate(runtime, fdm, csv_path, args.options)
    print(stdout, end="")
    print(f"build {build_seconds:.3f} s (import, model file, plugin), simulation {sim_seconds:.3f} s")
    return 0


def view(args):
    from .view.server import View, export, serve

    try:
        runtime = find_runtime(args.runtime)  # also for freedyn2_road beside it (OpenCRG roads)
    except FileNotFoundError:
        if not (args.results or args.no_run):
            raise
        runtime = None
    v = View(args.model, args.results, run=not args.no_run, profile=args.profile, runtime=runtime,
             options=args.options)
    if args.export:
        print(f"wrote {export(v, args.export)}")
        return 0
    return serve(v, args.port, not args.no_browser)


def check(args):
    from .checks import check_model, check_results, report_text
    from .view.scene import read_results

    model = load(args.model, args.profile)
    results = None
    if args.results:
        results = read_results(args.results)
    elif args.run:
        with tempfile.TemporaryDirectory() as tmp:
            fdm, model, _ = build(args.model, tmp, args.profile)
            simulate(find_runtime(args.runtime), fdm, Path(tmp) / "r.csv", args.options)
            results = read_results(Path(tmp) / "r.csv")
    report = check_model(model)
    res = check_results(model, results) if results is not None else None
    print(report_text(report, res))
    entries = report["findings"] + (res["findings"] + res["references"] if res else report["references"])
    return 1 if any(e.get("severity") == "error" or e.get("passed") is False for e in entries) else 0


def _examples():
    """name -> path of the example models (.fd2) that come with FreeDyn (in the package or the repository)."""
    base = resources.path("examples")
    return {p.relative_to(base).with_suffix("").as_posix(): p for p in model_files(base)}


def examples(args):
    from .model import data_files

    found = _examples()
    if not args.name:
        for name, path in found.items():
            first = path.read_text(encoding="utf-8").splitlines()[0]
            print(f"{name:32s} {first.lstrip('# ') if first.startswith('#') else ''}"[:110])
        print("\nfreedyn2 examples NAME copies one into the current directory (-o DIR: there)")
        return 0
    if args.name not in found:
        raise ValueError(f"no example {args.name!r}; freedyn2 examples lists them")
    src = found[args.name]
    dest = Path(args.output or ".") / src.name
    dest.parent.mkdir(parents=True, exist_ok=True)
    if dest.exists():
        raise ValueError(f"{dest} exists")
    shutil.copyfile(src, dest)
    print(f"wrote {dest}")
    for rel in data_files(src):  # road, tire and spline files, at the same place relative to it
        target = dest.parent / rel
        if target.exists():
            print(f"kept {target}")
            continue
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(src.parent / rel, target)
        print(f"wrote {target}")
    return 0


def convert(args):
    from .convert import convert as convert_fds

    out = convert_fds(args.model, args.output, args.profile, args.force)
    print(f"wrote {out} (profile {args.profile})")
    return 0


def flex_export(args):
    from .fem.surface import export

    print(f"wrote {export(args.model, args.body, args.output)}")
    return 0


def modal_stress(args):
    from .flex.modal_stress import export
    from .view.scene import read_results

    model_path = Path(args.model)
    out = Path(args.output or model_path.parent / "modal_stress")
    if args.results:
        model = load(model_path)
        results = read_results(args.results)
    else:
        runtime = find_runtime(args.runtime)
        with tempfile.TemporaryDirectory() as tmp:
            fdm, model, _ = build(model_path, tmp)
            csv_path = Path(tmp) / "r.csv"
            simulate(runtime, fdm, csv_path, args.options)
            results = read_results(csv_path)
    paths, text = export(model, args.body, results, out)
    print(text)
    for p in paths:
        print(f"wrote {p}")
    return 0


def flex_info(args):
    import json

    from .flex import load_modal, write_fdflex, write_mtx

    d = load_modal(args.file)
    meta = getattr(d, "meta", None) or {}
    f = d.frequencies
    print(f"{args.file}: {d.nm} modes ({f.min():.4g} .. {f.max():.4g} Hz), mass {d.mass:g}, "
          f"{len(d.node_labels)} nodes kept, coupling data I5 {'yes' if d.has_I5 else 'no'}, "
          f"I9 {'yes' if d.has_I9 else 'no'}, surface for the viewer {'yes' if getattr(d, 'viz', None) else 'no'}")
    if meta:
        print(json.dumps({k: v for k, v in meta.items() if k != "frequencies_hz"}, indent=1))
    if args.mtx:
        write_mtx(d, args.mtx, title=f"from {args.file}")
        print(f"wrote {args.mtx}")
    if args.fdflex:
        write_fdflex(d, args.fdflex, {**meta, "converted_from": str(args.file)})
        print(f"wrote {args.fdflex}")
    return 0


def rename(args):
    from .rename import rename as rename_element

    n, section = rename_element(args.model, args.old, args.new, args.section)
    print(f"renamed {section} {args.old} to {args.new}: {n} place{'s' if n != 1 else ''} in {args.model}")
    return 0


def fmu(args):
    from .fmu import export

    path, v = export(args.model, args.output, args.fmi, args.profile, args.runtime)
    print(f"wrote {path}: FMI {args.fmi} co-simulation, {len(v['inputs'])} inputs, {len(v['outputs'])} outputs")
    return 0


def import_onshape(args):
    from .onshape import import_onshape as read

    report = {}
    out, warnings = read(args.url, args.output, meshes=not args.no_meshes, force=args.force, record=args.record,
                         update=args.update, report=report)
    for w in warnings:
        print(f"warning: {w}", file=sys.stderr)
    if report:
        for k in ("updated", "added", "removed", "kept"):
            if report[k]:
                print(f"{k}: {', '.join(report[k])}")
        if report["unchanged"]:
            print(f"unchanged: {len(report['unchanged'])} bodies and joints")
    print(f"{'updated' if report else 'wrote'} {out.resolve()}")
    return 0


def has_compare():
    """freedyn2 compare (legacy/benchmark.py) is there: in a checkout of the repository, not installed."""
    return (ROOT / "legacy" / "benchmark.py").is_file()


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if argv and argv[0] == "compare":
        if not has_compare():
            print("freedyn2 compare is a developer tool: it runs in a checkout of the freedyn2 repository "
                  "(its legacy/ folder) with the legacy FreeDyn solver; see legacy/README.md "
                  "(https://github.com/freedyn-org/freedyn2)", file=sys.stderr)
            return 2
        sys.path.insert(0, str(ROOT / "legacy"))
        import benchmark

        return benchmark.main(argv[1:])
    ap = argparse.ArgumentParser(prog="freedyn2", description="freedyn2: build and simulate a model")
    from . import __version__

    ap.add_argument("--version", action="version", version=f"freedyn2 {__version__}")
    sub = ap.add_subparsers(dest="command", required=True)
    r = sub.add_parser("run", help="import, build and simulate a model (.fd2 or .fds)")
    r.add_argument("model")
    r.add_argument("-o", "--output", help="result CSV (default <model>.csv)")
    r.add_argument("--profile", choices=("v2", "legacy"), default="v2",
                   help=".fds models: freedyn2 methods (default) or the legacy algorithm")
    r.add_argument("--workdir", help="keep the model file and plugin here (default: temporary)")
    r.add_argument("--runtime", help="path of freedyn2_run")
    r.epilog = "Runtime options follow after --, e.g. freedyn2 run model.fds -- --step 1e-4 --end-time 2"
    v = sub.add_parser("view", help="show a model and its results in the web browser; reloads on every save")
    v.add_argument("model")
    v.add_argument("results", nargs="?", help="result CSV to show (default: simulate the model)")
    v.add_argument("--no-run", action="store_true", help="only the model at t = 0")
    v.add_argument("--export", metavar="HTML", help="write one self-contained HTML file and exit")
    v.add_argument("--port", type=int, default=8765, help="of the local server (0: any free port)")
    v.add_argument("--no-browser", action="store_true", help="do not open the browser")
    v.add_argument("--profile", choices=("v2", "legacy"), default="v2")
    v.add_argument("--runtime", help="path of freedyn2_run")
    sub.add_parser("mcp", help="MCP server for assistants on stdio (pip install mcp)").add_argument(
        "--workdir", help="keep runs here (default: temporary)")
    c = sub.add_parser("check", help="check a model (and its results, or --run it) for plausibility and references")
    c.add_argument("model")
    c.add_argument("results", nargs="?", help="result CSV to check")
    c.add_argument("--run", action="store_true", help="simulate the model and check the results")
    c.add_argument("--profile", choices=("v2", "legacy"), default="v2")
    c.add_argument("--runtime", help="path of freedyn2_run")
    e = sub.add_parser("examples", help="list the example models, or copy one (freedyn2 examples quarter_car)")
    e.add_argument("name", nargs="?")
    e.add_argument("-o", "--output", help="directory to copy it to (default: the current one)")
    g = sub.add_parser("gui", help="the app: start page, recent models, examples; a window per model (fdgen.app)")
    g.add_argument("models", nargs="*", help="model files to open (none: the start page)")
    g.add_argument("--browser", action="store_true", help="the web browser instead of an app window")
    g.add_argument("--port", type=int, help="of the local server (default 8767, else any free one)")
    g.add_argument("--new-instance", action="store_true", help="do not hand the models to a running app")
    g.add_argument("--profile", choices=("v2", "legacy"), default="v2")
    g.add_argument("--runtime", help="path of freedyn2_run")
    sub.add_parser("update-check", help="ask GitHub whether a newer freedyn2 is released (no download)")
    if has_compare():  # a developer tool: not in the installed program
        sub.add_parser("compare", help="legacy FreeDyn against freedyn2 (developer tool; see freedyn2 compare -h)")
    s = sub.add_parser("setup-mcp", help="register the MCP server with Claude Desktop / Claude Code")
    s.add_argument("--client", choices=("claude-desktop", "claude-code", "all"), default="all")
    s.add_argument("--remove", action="store_true", help="unregister it")
    s.add_argument("--dry-run", action="store_true", help="only show what would change")
    g = sub.add_parser("config", help="show or set the user configuration (freedyn2 config compiler zig)")
    g.add_argument("key", nargs="?")
    g.add_argument("value", nargs="?")
    g.add_argument("--unset", action="store_true", help="remove the key")
    sub.add_parser("doctor", help="what this installation finds: runtime, compiler, directories, MCP")
    fx = sub.add_parser("flex-export", help="the FE model of a body meshed from its STL as Nastran bulk data "
                                            "(to change its spiders or mesh, then flex.fem)")
    fx.add_argument("model")
    fx.add_argument("body")
    fx.add_argument("-o", "--output", help="the .bdf file (default <body>.bdf next to the model)")
    ff = sub.add_parser("modal-stress", help="modal stresses (Universal file) and modal coordinates (CSV) of a flexible "
                                       "body, for fatigue by modal superposition")
    ff.add_argument("model")
    ff.add_argument("body")
    ff.add_argument("results", nargs="?", help="result CSV of a run (default: simulate the model)")
    ff.add_argument("-o", "--output", help="directory (default modal_stress/ next to the model)")
    ff.add_argument("--runtime")
    ff.epilog = "Runtime options follow after --, as for freedyn2 run"
    fi = sub.add_parser("flex-info", help="what a modal data file (.fdflex, .mtx) holds; --mtx writes it as an "
                                          "Adams MTX file, --fdflex an MTX file as .fdflex")
    fi.add_argument("file")
    fi.add_argument("--mtx", metavar="OUT", help="write the modal data as an Adams MTX file")
    fi.add_argument("--fdflex", metavar="OUT", help="write the modal data as a .fdflex file")
    cv = sub.add_parser("convert", help="write a legacy .fds model as a YAML model file")
    cv.add_argument("model", help="the .fds file")
    cv.add_argument("-o", "--output", help="YAML file or directory (default: <model>.fd2 next to the .fds)")
    cv.add_argument("--profile", choices=("v2", "legacy"), default="v2",
                    help="solver settings and bodies of freedyn2 run --profile (default v2)")
    cv.add_argument("--force", action="store_true", help="overwrite an existing YAML file")
    rn = sub.add_parser("rename", help="rename an element of a model file and every reference to it")
    rn.add_argument("model")
    rn.add_argument("old")
    rn.add_argument("new")
    rn.add_argument("--section", help="bodies, joints, ... where the old name is used by several elements")
    fm = sub.add_parser("fmu", help="write a model as an FMU for co-simulation (FMI 2.0 or 3.0)")
    fm.add_argument("model")
    fm.add_argument("-o", "--output", help="the .fmu file (default: next to the model)")
    fm.add_argument("--fmi", choices=["2", "3"], default="2", help="FMI version (default 2)")
    fm.add_argument("--profile", default="v2", choices=["v2", "legacy"], help=".fds models: the profile")
    fm.add_argument("--runtime", help="freedyn2_run (for the list of channels)")
    io = sub.add_parser("import-onshape", help="write an Onshape assembly as a YAML model file (API keys: "
                        "ONSHAPE_ACCESS_KEY, ONSHAPE_SECRET_KEY)")
    io.add_argument("url", help="the assembly's address in the browser (https://cad.onshape.com/documents/...)")
    io.add_argument("-o", "--output", help="YAML file or directory (default: <assembly name>.fd2 here)")
    io.add_argument("--no-meshes", action="store_true", help="no STL files of the parts for the viewer")
    io.add_argument("--force", action="store_true", help="overwrite an existing YAML file")
    io.add_argument("--update", action="store_true", help="import again into a file imported before: matched by the "
                    "ids, your changes (names, measures, drivers, forces, comments) kept")
    io.add_argument("--record", metavar="DIR", help="save the API responses in DIR (for bug reports)")
    k = argv.index("--") if "--" in argv else len(argv)
    args = ap.parse_args(argv[:k])
    args.options = argv[k + 1:]
    try:
        if args.command == "mcp":
            from .mcp_server import serve

            return serve(args.workdir)
        if args.command == "setup-mcp":
            from .mcp_setup import setup_mcp

            return setup_mcp(args.client, args.remove, args.dry_run)
        if args.command in ("config", "doctor"):
            from . import doctor

            return doctor.doctor() if args.command == "doctor" else doctor.config(args.key, args.value, args.unset)
        if args.command == "gui":
            from .app import run as gui

            return gui(args.models, args.browser, args.port, args.new_instance, args.profile, args.runtime)
        if args.command == "update-check":
            from .update import main as update_check

            return update_check()
        return {"view": view, "check": check, "examples": examples, "convert": convert,
                "import-onshape": import_onshape, "rename": rename, "fmu": fmu, "flex-export": flex_export, "modal-stress": modal_stress,
                "flex-info": flex_info}.get(args.command, run)(args)
    except Exception as e:  # noqa: BLE001  (command line: message, not traceback)
        print(f"freedyn2: {e}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
