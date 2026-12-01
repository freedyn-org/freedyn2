"""Derivatives for the discrete adjoint method, derived from an element type's own functions.

The discrete adjoint method (Lauss, Oberpeilsteiner, Steiner, Nachbagauer: The discrete adjoint
gradient computation for optimization problems in multibody dynamics) differentiates the
time integration scheme itself: the gradient of a cost functional of the computed solution
with respect to parameters and inputs, exact for the discrete solution. Going backwards in time
it needs, per step, a solve with the transposed iteration matrix and the transposed partial
derivatives of the residual, of the configuration update and of the output channels, each
multiplied by an adjoint vector (vector-Jacobian products, the reverse mode of CasADi).

This module derives those products from the functions every element type already has (res,
update, out): it does not change an element builder, the roles of the registry (fdgen.lagrange
ROLES) or its layout (fdgen.codegen.REGISTRY_ABI), so the forward simulation is not touched. The
adjoint functions go into C files and a registry of their own (fd_adjoint_registry), which only
the adjoint program links.

All derivatives are taken with respect to the *stored* coordinates q (for a Lie group body
position and unit quaternion), not the tangent space. The time integration computes the
configuration with the element's update function, q_n+1 = update(q_n, incr), so the chain rule
through update and res in stored coordinates is the exact derivative of the map the runtime
evaluates; the Lie group needs nothing else (dr/dq update_incr = dr/ddelta T(incr), the iteration
matrix).

Roles (all optional per element type, empty when the function they derive from is absent):

  adj_res(q, qd, qdd, lam, p, coef, incr, t, mu) -> q_bar, qd_bar, qdd_bar, lam_bar, p_bar, t_bar
      (dr/dz)^T mu for each input z of res (r: first output, the scaled residual)
  adj_ic(q, qd, qdd, lam, p, coef, incr, t, nu) -> q_bar, qd_bar, p_bar, t_bar
      (de/dz)^T nu with e = A [qdd; lam] - b, the consistent accelerations at the initial state
  adj_update(q_n, incr, w) -> q_n_bar, incr_bar
      (d update/dq_n)^T w, (d update/d incr)^T w
  adj_out(q, qd, qdd, p, t, w) -> q_bar, qd_bar, qdd_bar, p_bar, t_bar
      (dy/dz)^T w with y all output channels of out, stacked in their order (dense)

  python -m fdgen.adjoint -o DIR        C code of all library element types and the registry
"""

import argparse
from pathlib import Path

import casadi as ca

ROLES = ("adj_res", "adj_ic", "adj_update", "adj_out")
# Layout version of fd_adjoint_type (the order of ROLES); independent of FD_REGISTRY_ABI.
ADJOINT_ABI = 1


def _branches(fun):
    """Whether the function has an if_else (a choice between two expressions)."""
    return any(fun.instruction_id(k) == ca.OP_IF_ELSE_ZERO for k in range(fun.n_instructions()))


def _vjp(outputs, ins, names, w, forward=False):
    """(d outputs / d ins_k)^T w for every input k, and the output names <input>_bar.

    Reverse mode (compact code) unless forward: then the Jacobians are taken in forward mode,
    one direction per input entry. Needed for functions with an if_else (the exponential map of
    a rotation: sin(phi/2)/phi and its series near phi = 0): both branches are differentiated, and
    the branch not taken can have a partial derivative inf or nan (d phi/d psi = psi/phi at psi =
    0). Forward mode drops it (if_else of the derivatives); reverse mode multiplies it by a zero
    seed, 0 * nan = nan, at every exactly zero rotation increment (a body that does not turn)."""
    out = []
    for z in ins:
        if z.numel() == 0:
            out.append(ca.SX(0, 1))
        elif forward:
            out.append(ca.mtimes(ca.jtimes(outputs, z, ca.SX.eye(z.numel()), False).T, w))
        else:
            out.append(ca.gradient(ca.dot(w, outputs), z))
    return out, [n + "_bar" for n in names]


def adjoint_functions(name, elem):
    """{role: casadi.Function} of the adjoint roles of the element type `name` (ElementFunctions)."""
    funs = {}
    pre = f"fd_{name}_"
    res = elem.funs.get("res")
    if res is not None:
        ins = res.sx_in()
        r = res.call(ins)[0]
        mu = ca.SX.sym("mu", r.numel())
        names = res.name_in()
        keep = [k for k, n in enumerate(names) if n in ("q", "qd", "qdd", "lam", "p", "t")]
        outs, out_names = _vjp(r, [ins[k] for k in keep], [names[k] for k in keep], mu, _branches(res))
        funs["adj_res"] = ca.Function(pre + "adj_res", ins + [mu], outs, names + ["mu"], out_names)
    ic = elem.funs.get("ic")
    if ic is not None:
        # consistent accelerations A [qdd; lam] = b at the initial state: e = A x - b
        ins = ic.sx_in()
        names = ic.name_in()
        A, b = ic.call(ins)[0:2]
        x = ca.vertcat(ins[names.index("qdd")], ins[names.index("lam")])
        e = ca.mtimes(A, x) - b
        nu = ca.SX.sym("nu", e.numel())
        keep = [k for k, n in enumerate(names) if n in ("q", "qd", "p", "t")]
        outs, out_names = _vjp(e, [ins[k] for k in keep], [names[k] for k in keep], nu, _branches(ic))
        funs["adj_ic"] = ca.Function(pre + "adj_ic", ins + [nu], outs, names + ["nu"], out_names)
    upd = elem.funs.get("update")
    if upd is not None:
        ins = upd.sx_in()
        q = upd.call(ins)[0]
        w = ca.SX.sym("w", q.numel())
        outs, out_names = _vjp(q, ins, upd.name_in(), w, _branches(upd))
        funs["adj_update"] = ca.Function(pre + "adj_update", ins + [w], outs, upd.name_in() + ["w"], out_names)
    out = elem.funs.get("out")
    if out is not None and out.n_out():
        ins = out.sx_in()
        y = ca.vertcat(*[ca.densify(ca.vec(o)) for o in out.call(ins)])
        w = ca.SX.sym("w", y.numel())
        outs, out_names = _vjp(y, ins, out.name_in(), w, _branches(out))
        funs["adj_out"] = ca.Function(pre + "adj_out", ins + [w], outs, out.name_in() + ["w"], out_names)
    return funs


_REGISTRY_H = """\
/* Generated by fdgen.adjoint. Do not edit. */
#ifndef {guard}
#define {guard}

{includes}

#ifndef casadi_real
#define casadi_real double
#endif
#ifndef casadi_int
#define casadi_int long long int
#endif

/* Layout version of fd_adjoint_type and the role order. */
#define FD_ADJOINT_ABI "{abi}"

#ifdef __cplusplus
extern "C" {{
#endif

/* Function table of one CasADi-generated function (the members of fd_function of the forward
   registry, which this header does not include: a model's adjoint library is compiled without
   the forward sources). */
typedef struct {{
  const char* name;
  int (*eval)(const casadi_real** arg, casadi_real** res, casadi_int* iw, casadi_real* w, int mem);
  int (*work)(casadi_int* sz_arg, casadi_int* sz_res, casadi_int* sz_iw, casadi_int* sz_w);
  casadi_int (*n_in)(void);
  casadi_int (*n_out)(void);
  const casadi_int* (*sparsity_in)(casadi_int i);
  const casadi_int* (*sparsity_out)(casadi_int i);
  const char* (*name_out)(casadi_int i);
}} fd_adjoint_function;

/* Adjoint functions of one element type (by name, as in the forward registry); roles the type
   does not provide have eval == NULL. */
typedef struct {{
  const char* name;
  fd_adjoint_function {roles};
}} fd_adjoint_type;

{externs}

#ifdef __cplusplus
}} /* extern "C" */
#endif

#endif
"""

PLUGIN_EXPORTS = ("fd_adjoint_plugin_abi", "fd_adjoint_plugin_types,DATA", "fd_adjoint_plugin_n_types,DATA")


def write_adjoint(outdir, elements, plugin=False):
    """<type>_adj.c/.h for [(type name, ElementFunctions)] and the registry in outdir:
    fd_adjoint_registry.c/.h (fd_adjoint_types, fd_n_adjoint_types) or, for a model plugin,
    fd_adjoint_plugin.c/.h (fd_adjoint_plugin_types, fd_adjoint_plugin_n_types,
    fd_adjoint_plugin_abi()). Returns the written files."""
    from .codegen import _fun_entry

    outdir = Path(outdir)
    outdir.mkdir(parents=True, exist_ok=True)
    written, entries, headers = [], [], []
    for name, elem in elements:
        funs = adjoint_functions(name, elem)
        cg = ca.CodeGenerator(f"{name}_adj.c", {"with_header": True})
        for role in ROLES:
            if role in funs:
                cg.add(funs[role])
        cg.generate(str(outdir) + "/")
        written += [outdir / f"{name}_adj.c", outdir / f"{name}_adj.h"]
        headers.append(f'#include "{name}_adj.h"')
        cols = ",\n    ".join(_fun_entry(f"fd_{name}_{role}") if role in funs else "{0}" for role in ROLES)
        entries.append(f'  {{"{name}",\n    {cols}}}')
    stem, table, count = (("fd_adjoint_plugin", "fd_adjoint_plugin_types", "fd_adjoint_plugin_n_types") if plugin
                          else ("fd_adjoint_registry", "fd_adjoint_types", "fd_n_adjoint_types"))
    externs = f"extern const fd_adjoint_type {table}[];\nextern const int {count};"
    if plugin:
        externs += "\nconst char* fd_adjoint_plugin_abi(void);"
    abi = f"{ADJOINT_ABI} " + " ".join(ROLES)
    (outdir / f"{stem}.h").write_text(_REGISTRY_H.format(
        guard=stem.upper() + "_H", includes="\n".join(headers), abi=abi, roles=", ".join(ROLES), externs=externs),
        encoding="utf-8")
    body = ("/* Generated by fdgen.adjoint. Do not edit. */\n"
            f'#include "{stem}.h"\n\n'
            f"const fd_adjoint_type {table}[] = {{\n" + ",\n".join(entries) + "\n};\n"
            f"const int {count} = {len(entries)};\n")
    if plugin:
        body += "const char* fd_adjoint_plugin_abi(void) { return FD_ADJOINT_ABI; }\n"
    (outdir / f"{stem}.c").write_text(body, encoding="utf-8")
    return written + [outdir / f"{stem}.h", outdir / f"{stem}.c"]


def generate_adjoint(outdir):
    """Adjoint C code of all library element types (fdgen.codegen.ELEMENT_BUILDERS)."""
    from .codegen import ELEMENT_BUILDERS

    return write_adjoint(outdir, [(name, build()) for name, build in ELEMENT_BUILDERS.items()])


def adjoint_plugin_name(model):
    return f"{model['model']}_adjoint"


def generate_adjoint_plugin(model, outdir, cc=None, elements=None):
    """Compile <model>_adjoint.so (.dll) in outdir: the adjoint functions of the model plugin's
    element types (fdgen.plugin.plugin_elements), next to <model>_plugin.so, which freedyn2_adjoint
    loads from there. Built only for the adjoint; the forward simulation does not need it.
    Returns its path, None if the model has no plugin elements."""
    import shutil

    from .plugin import LIB_SUFFIX, compile_library, plugin_elements

    elems = plugin_elements(model) if elements is None else elements
    if not elems:
        return None
    outdir = Path(outdir)
    src = outdir / f"{adjoint_plugin_name(model)}_src"
    if src.exists():
        shutil.rmtree(src)
    names = list({tname: elem for _, tname, _, _, elem in elems}.items())
    write_adjoint(src, names, plugin=True)
    lib = outdir / (adjoint_plugin_name(model) + LIB_SUFFIX)
    compile_library(sorted(src.glob("*.c")), lib, cc, exports=PLUGIN_EXPORTS)
    return lib


def find_adjoint(path=None):
    """The program freedyn2_adjoint (path, FREEDYN2_ADJOINT, the package, the build directory, PATH)."""
    from .cli import find_tool

    rt = find_tool("freedyn2_adjoint", path, "FREEDYN2_ADJOINT")
    if rt is None:
        raise FileNotFoundError("freedyn2_adjoint not found: build it (cmake, FD_BUILD_ADJOINT) or set FREEDYN2_ADJOINT")
    return rt


def write_cost(path, terms):
    """The cost file of freedyn2_adjoint from terms (kind, channel, weight[, reference]): kind
    integral or final, reference a number or "file.csv:column"."""
    lines = [" ".join(str(x) for x in t) for t in terms]
    Path(path).write_text("\n".join(lines) + "\n", encoding="utf-8")
    return Path(path)


def gradient(fdm, cost, options=(), out=None, program=None):
    """Run freedyn2_adjoint on the model file fdm with the cost file cost; returns its gradient
    (the JSON: cost, parameters [{element, type, dJ_dp, free}], t, inputs, input_series, q0, qd0)."""
    import json
    import subprocess

    out = Path(out) if out else Path(fdm).with_name(Path(fdm).stem + "_gradient.json")
    r = subprocess.run([str(find_adjoint(program)), str(fdm), "--cost", str(cost), "-o", str(out), *options],
                       capture_output=True, text=True)
    if r.returncode != 0:
        raise RuntimeError(f"freedyn2_adjoint failed:\n{r.stdout}{r.stderr}")
    return json.loads(out.read_text(encoding="utf-8"))


def main(argv=None):
    ap = argparse.ArgumentParser(prog="python -m fdgen.adjoint", description=__doc__.split("\n\n")[0])
    ap.add_argument("-o", "--outdir", required=True)
    args = ap.parse_args(argv)
    generate_adjoint(args.outdir)


if __name__ == "__main__":
    main()
