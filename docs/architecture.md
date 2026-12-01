# freedyn2 architecture and reading guide

freedyn2 splits multibody simulation into two programs with one narrow interface between
them:

- the **generator** (Python, `generator/fdgen`) knows the physics: it derives every equation
  and every derivative symbolically with CasADi and writes plain C;
- the **runtime** (C++, `runtime/`) knows nothing about physics: it assembles generated element
  functions into a sparse system and integrates it with HHT.

Everything model-specific is generated; everything the runtime does is generic. That is why the
whole program is small (generator 3,500 lines including two tire models and the linearization,
runtime 1,650 lines, plus 1,400 lines of legacy tooling and 2,700 lines of tests) and why a new element type is a few lines of physics, not a
change to the solver.

## Data flow

```
 model.fd2 ──┐                         generator (Python, CasADi)                runtime (C++)
              ├─> internal model ──┬──> library element types ──> C ──────┐
 model.fds ───┘   (dict, validated)│    (rigid body, joints, forces)       ├──> freedyn2_run ──> result.csv
   fdgen.fds      fdgen.model      │                                       │    model.cpp: read .fdm
                                   ├──> model plugin: expression forces,   │    system.cpp: elements,
                                   │    drivers ──> C ──> <model>_plugin.so┤      scatter assembly
                                   │    (fdgen.plugin)                     │    hht.cpp: HHT, Newton,
                                   └──> <model>.fdm (plain text: elements, ┘      step size control
                                        indices, parameters, solver)
```

- **Library element types** (rigid bodies, joint primitives, library forces) are generated
  once, at build time (CMake runs `python -m fdgen`), and compiled into `freedyn2_run`.
- **Model plugin**: force laws and prescribed motions written as expressions belong to the
  model; they become element types of their own, compiled into `<model>_plugin.so` and loaded
  with `dlopen`. Constants stay parameters, so changing a value needs no recompilation.
- **`.fdm`** lists element instances: element type, global indices (coordinates, velocity
  dofs, constraint rows), parameters `p`, initial state, solver settings.
- `freedyn2 run model.fds` (`fdgen/cli.py`) does all three steps in one call; from Python,
  `freedyn2.run` (`generator/freedyn2`).

## Reading guide

Read in this order; each stop builds on the previous one.

1. **One element, end to end.** `generator/fdgen/lagrange.py`: `ElementFunctions` (the set of
   functions every element type provides) and `lagrange_element` (residual, iteration matrix
   and initial-condition functions from `T`, `V`, `Q`, `Phi`, all by CasADi). Then
   `rigid_body.py`, `build()`: the Lie group rigid body via `group_element`.
2. **From element functions to C.** `codegen.py`: `ELEMENT_BUILDERS` (all library types),
   `generate_elements` and `write_registry` (the table the runtime looks types up in).
3. **The runtime.** `runtime/include/freedyn2/system.hpp` (state layout, element instances),
   `runtime/src/system.cpp`: `residual` and `iteration_matrix` (gather local inputs, call the
   generated function, scatter-add), `scatter.cpp` (CSR pattern and value map built once),
   `hht.cpp`: `step` (predictor, Newton loop, update on the Lie group), `LegacyTimeStepper`
   (step size control). `runtime/app/main.cpp` is the command line.
4. **Connecting bodies.** `kinematics.py`: `Body`/`Ground` (points, axes and their velocities of
   a body) and `Connector` (an element without coordinates of its own; generalized forces by
   virtual power, constraint rows, exact time derivatives `rate`). Then `joints.py`
   (constraint primitives and the joint presets) and `forces.py` (`loads()`: each library
   force law in a few lines).
5. **Model-specific laws.** `expressions.py` (safe expression language to CasADi),
   `measures.py` (measures as expressions; continuous angles with element state),
   `custom_element.py` (an element from expressions), `expression_forces.py`, `drivers.py`,
   `plugin.py` (compile and cache the plugin), `runtime/src/plugin.cpp` (load it).
6. **Model input.** `model.py` (`validate` the YAML against `schema/model.schema.json`,
   `write_fdm`), `fds/` (legacy `.fds` importer: `blocks` parser, `bodies`, `loads`,
   `solver` settings and profiles).
7. **Verification.** `tests/python`, `tests/cpp` and `legacy/` (next section).
8. **Viewer.** `shapes.py` (geometry in the body frames, default shapes), `view/scene.py` (the
   scene: bodies, joint frames, force points, road grid), `view/server.py` (`freedyn2 view`:
   local server, rebuild on save, export to one HTML file), `view/web/` (three.js page).

## Module map

| module | role |
|---|---|
| `fdgen/lagrange.py` | element function set; Lagrange elements (vector space) and Lie group elements |
| `fdgen/rigid_body.py` | rigid body: Lie group R³×SO(3) (default), Euler parameters (legacy profile), Shabana Eq. 2.13 |
| `fdgen/flex_body.py` | flexible body (floating frame, modal coordinates), split into element types of fixed size (frame, mode, pair); joint primitives at a node; parameters from the modal data |
| `fdgen/flex/` | modal data (`modal.py`: inertia invariants), Adams MTX reader and writer (`mtx.py`) |
| `fdgen/fem/` | linear FEM of a part: Nastran bulk data (`nastran.py`), elements (`elements.py`), assembly with RBE2 / RBE3 (`assemble.py`), Craig-Bampton and invariants (`reduce.py`) with `freedyn2_modal` (`runtime/app/modal.cpp`) |
| `fdgen/kinematics.py` | `Body`, `Ground`, `Connector`: kinematics of connected bodies, virtual power, exact rates |
| `fdgen/joints.py` | translational / rotational constraint primitives; presets fixed, spherical, revolute, cylindrical, prismatic |
| `fdgen/forces.py` | library forces: spring-damper, force, torque, torsion spring, bushing, tires (one function per law) |
| `fdgen/tire.py` | Magic Formula tire on an analytic road (harmonics, slope, friction patch) |
| `fdgen/extensions.py` | extensions: element types, schema keys, checks from other packages (entry points) |
| `fdgen/crg.py` | write OpenCRG road files (examples, tests) |
| `runtime/third_party/opencrg` | ASAM OpenCRG C library (reads and evaluates road files) |
| `fdgen/geometry.py` | numpy geometry of the initial configuration (rotation matrix, local points and axes) |
| `fdgen/expressions.py` | expression language (parsed with `ast`, nothing executed), legacy `step` |
| `fdgen/sweep.py` | parameter sweeps: one number of a model over several values, built one after the other, simulated in parallel; key figures |
| `fdgen/formulas.py` | formulas in number fields (`=k_susp`): evaluated with the parameters before the schema check |
| `fdgen/splines.py` | Akima and zero-clamped cubic splines with the legacy coefficients; table files |
| `fdgen/measures.py` | measures (displacement, distance, angle, rates, ...) as CasADi expressions |
| `fdgen/custom_element.py`, `expression_forces.py`, `drivers.py` | element types built from model expressions |
| `fdgen/plugin.py` | generate, compile (parallel, cached) the model plugin |
| `fdgen/codegen.py` | C code of the library element types and the registry |
| `fdgen/model.py`, `schema/` | YAML validation, `.fdm` writer |
| `fdgen/fds/` | legacy `.fds` importer and solver profiles |
| `fdgen/convert.py` | `freedyn2 convert`: an imported `.fds` model written as YAML, read back and compared |
| `fdgen/cli.py` | `freedyn2 run` (import, build, simulate), `view`, `check`, `mcp` |
| `freedyn2/` (`generator/freedyn2`) | Python API: `load`, `run`, `check`, `sweep` (`Model`, `Result`, `Report`) over `fdgen.cli`, `fdgen.sweep`, `fdgen.checks`; the runtime in a subprocess |
| `fdgen/checks.py` | checks of a model and its results; references (`checks` section) |
| `fdgen/mcp_server.py` | `freedyn2 mcp`: tools for assistants (`Session`), MCP registration |
| `fdgen/resources.py` | data files (schema, examples, runtime programs) in the installed package or the repository |
| `tools/build_deps.py`, `pyproject.toml` | Eigen and KLU for a build without system packages; the wheel (scikit-build-core, cibuildwheel) |
| `fdgen/shapes.py` | shapes of bodies and the ground for the viewer, in the body frame; default shapes |
| `fdgen/view/` | viewer: `scene.py` (model and results as viewer data), `server.py` (local server, reload, runs, cancelling, export, tuned values, eigenmodes), `notes.py` (notes to the assistant), `source.py` (the editor: read, save with a conflict check, lint), `web/` (page: `viewer.js` 3D, checks, force arrows, eigenmode animation; `plot.js` plots; `channels.js` units and formulas; `panels.js` tuning and compute state, notes, eigenmode list, report; `runs.js` run strip; `editor.js` the model file in CodeMirror 6, loaded when opened; three.js r170 and CodeMirror vendored) |
| `fdgen/linearize.py` | linearization about a steady motion from the iteration matrices; eigenvalues |
| `fdgen/adjoint.py` | discrete adjoint: vector-Jacobian products of res, ic, update, out as C with a registry of their own (`fd_adjoint_registry`), the adjoint plugin of a model, `gradient` (runs `freedyn2_adjoint`); runtime: `runtime/src/adjoint.cpp` (recording, backward sweep), `runtime/app/adjoint.cpp` ([Discrete adjoint](#discrete-adjoint)) |
| `fdgen/identify.py` | parameter identification: numbers of the model file to the element parameters and initial state (differences of two builds), cost and gradient by `freedyn2_adjoint`, projected L-BFGS (`minimize`); `freedyn2.identify`, `freedyn2.gradient` |
| `fdgen/control.py` | optimal control: runtime inputs linear over a time grid as unknowns, cost and gradient by `freedyn2_adjoint` (the gradient for the rows of the inputs file), regularization (effort, smoothness, exact for piecewise linear controls); `freedyn2.optimal_control` |
| `runtime/` | `model` (.fdm reader), `system` (state, elements, assembly), `scatter`, `linear_solver`, `hht`, `plugin`, `generated_function`, `crg` (OpenCRG roads); tools `freedyn2_run`, `freedyn2_road` |
| `legacy/` | Linux build of legacy FreeDyn, result readers, comparisons (`compare.py`, `benchmark.py`), independent references (`references/`) |

## Adding an element type

A new library force is a function of the connector `c` (the connected bodies and the
parameters `c.p`) in `fdgen/forces.py`, entered in `_LAWS`: it returns the loads
`(body, F, u, M)` (force `F` at body point `u`, torque `M`) or `(None, s, rate)` (generalized
force `s` conjugate to a scalar measure with this rate), and named outputs. Add its parameter
count to `KINDS`, its YAML parametrization (a function in `_ELEMENTS` that maps the YAML force
to the parameters from the geometry at t = 0) and the schema, and its type name to
`FD_ELEMENT_TYPES` in `CMakeLists.txt`. Generalized forces, all derivatives for the
iteration matrix, the Lie group and Euler-parameter variants and the C code follow. A joint
works the same way with constraint rows (`joints.constraint`).

## Verification

- `tests/python`: generator (symbolic properties: Shabana matrix, Lie group derivatives against
  finite differences, conservation, every force law against independent numpy code), importer,
  schema, command line.
- `tests/cpp` (`fd_tests`): runtime against analytic solutions (free body: momentum, energy,
  precession; pendulum period from the elliptic integral; forces against closed-form
  solutions), with the achieved error and its tolerance printed per check.
- `legacy/compare.py` with two levels: **exact** (legacy profile: same steps, same Newton
  iterations, results equal to round-off with legacy FreeDyn) and **physics** (both programs
  against independent references in `legacy/references`).
- `freedyn2 compare` (`legacy/benchmark.py`): both programs on the same `.fds`, accuracy against
  a converged solution both programs compute themselves, timing split into build and simulation.

## Design

**Element functions.** One set of generated functions per element type; instances differ only by
parameters `p` and their global indices. Local unknowns are `x = [vd; lam]` (accelerations of the
velocity dofs), local residual rows are `[dynamics; constraints]`, so rows and columns share one
local-to-global map; stored coordinates have their own map (`coords`). Vector-space element types
are built by `fdgen.lagrange.lagrange_element`, Lie group types by `group_element`, which derives
all derivatives with respect to configuration perturbations `q o exp(delta)` and the tangent
operator of the exponential map.

| function | inputs | outputs |
|---|---|---|
| `fd_<type>_res` | q, qd, qdd, lam, p, coef, incr, t | `r` (scaled HHT residual), `f = h + Phi_q^T lam - Q` |
| `fd_<type>_iter` | q, qd, qdd, lam, p, coef, incr, t | `J = [dr/dqdd + gamma h dr/dqd + beta h^2 dr/dq, dr/dlam]` |
| `fd_<type>_iter_noqv` | q, qd, qdd, lam, p, coef, incr, t | same without the derivatives of `h` (legacy option) |
| `fd_<type>_ic` | q, qd, …, p, …, t | `[M Phi_q^T; Phi_q 0]`, `[Q - h; -(Phi_q qd)_q qd]`, `Phi`, `Phi_q qd` |
| `fd_<type>_update` | q_n, incr | `q_n o exp(incr)` (vector space: `q_n + incr`) |
| `fd_<type>_scale` | q | magnitude per velocity dof, relative part of the error weights (step size control) |
| `fd_<type>_mn_qd`, `_jac_qd` | … | legacy modified Newmark formulas and `dr/dqd` (`rigid_body_euler`) |
| `fd_<type>_init` | q, u, p | `qd` from user velocities `u` |
| `fd_<type>_post` | q, qd, p, t | new parameters `p` after each accepted step (element state, e.g. the reference of a continuous angle) |
| `fd_<type>_out` | q, qd, p, t | named output channels |

`coef = [alpha, beta, gamma, h]`. `M = d2T/dqd2` and all derivatives by CasADi. For the rigid
body the quadratic velocity vector is the legacy form `h_theta = 2 Gbar^T (omega_bar x J omega_bar)`
(otherwise `h = (d2L/dqd dq) qd - dL/dq`); on `|theta| = 1`, `theta.thetadot = 0` both differ only
along `theta`, but the discrete solutions differ by ~5e-7 in the example, so the legacy form is
required for identical results. The Lie group body uses Euler's equations directly:
`M = diag(m I, J)`, `h = [0; omega_bar x J omega_bar]`, iteration matrix
`J = dr/dvd + gamma' h dr/dv + beta' h^2 (dr/ddelta) T(incr)`.
All outputs keep their structural sparsity (8x8 iteration matrix of a rigid body: 27 nonzeros).

**Chain rule through intermediates** (`fdgen.lagrange.Chain`). Elements without coordinates of
their own (joints, forces, plugin elements) are written in intermediate symbols: the rotation
matrix `A_k` of each connected Lie group body, with its known derivative
`dA/ddelta_i = A skew(e_i)`, and, in plugin elements, every measure and the value of the force
law. Derivatives (iteration matrix, constraint Jacobian, rates, initial-condition terms) go
through the chain rule `dr/dS dS/dx`, each intermediate differentiated once, never through the
quaternion-to-matrix map; the symbols are replaced by their expressions at the end. Without it a
law that depends on a few measures is differentiated once per row of the residual. Iteration
matrix of the car model of `examples/scaling`: gear coupling of 5 bodies 40,800 -> 6,000
instructions, rotation primitive between two bodies 3,450 -> 1,400.

**Shared plugin element types.** Plugin elements whose generated code is the same up to the type
name (the same law on other bodies or with other parameter values; constants are parameters)
share one element type (`fdgen.plugin.plugin_elements`): 8 copies of the car compile 11 types
instead of 128 (the 4 tire types differ by their road profile literals).

**Joints** are elements without coordinates of their own (no `init`, `update`, `scale`): they
reference the coordinates and velocity dofs of the connected bodies and add one constraint row
each. Their iteration matrix block is `[B T(incr); B^T lam terms]` with `B = dPhi/ddelta` from the
same configuration perturbation as the bodies, so the scatter assembly needs nothing new. The
velocity projection at the initial conditions (`vproj_tol`) makes `Phi_q qd = 0` consistent.

**Forces** are elements of the same kind without constraint rows (`fdgen.kinematics.Connector`):
their generalized force follows from virtual power, `Q = sum (dv_P/dv)^T F + (domega/dv)^T M`
(or `s (dmdot/dv)^T` for a force conjugate to a scalar measure `m`, the torsion spring), and enters
`r` and, through CasADi, the iteration matrix (`dQ/dv`, `dQ/ddelta`). Library types are fixed force
laws with parameters. **Model-specific force laws** (`expression_force`, `expression_torque`):
`fdgen.expression_forces` builds one element type per force from its expression of measures, parameters and
`t` (`fdgen.expressions`, a safe subset of Python syntax plus the legacy `step`), generates C and
`fdgen.plugin` compiles `<model>_plugin.so` next to the `.fdm` (`plugin` line), which the runtime loads with
`dlopen` after checking the registry layout (`FD_REGISTRY_ABI`). Constants are element parameters,
so other parameter values need no recompilation. Measures: displacement, velocity, distance and its
rate, angle (continuous: it counts revolutions through element state, `angle = r + 2 pi
round((ref - r) / 2 pi)` with `r = atan2(...)` and `ref` the last accepted value, updated by
`post`; or ranges (-pi, pi], [0, 2 pi)), angular rate, angular velocity. Splines (`akima`, `zcc`,
`fdgen.splines`) are called like functions, with the coefficients of the legacy splines; the
table [x, y, b, c, d] is in p, the generated function `spline` gives the argument of each call,
the runtime selects its segment by binary search before res / ic / out and writes the segment's
coefficients to p (`fd::System::update_splines`, nested calls in order), the element evaluates
one cubic per call. Spline
data come inline (`x`, `y`) or from a text table (`file`, `header_lines`, `columns`; read as the
legacy `IO_TableDataReader`: space-separated, columns from 0, relative to the model file). The
legacy kernel evaluates such expressions with
an interpreter and differentiates them numerically; here they are compiled and exact.

**Drivers** (prescribed motion, `drivers` in YAML, legacy `Constraint TimeMotion`): a
constraint `Phi = m(q) - f(t)` per driver, `m` a position measure (displacement, distance or a
continuous angle), `f` an expression of `t`, parameters and splines, built in the model plugin.
With `ramp = Ta > 0` the legacy activation polynomial (7th order, from the initial measure
value at rest, joining `f` C2 at `Ta`) replaces `f` for `t < Ta`. The time derivatives
`Phi_t`, `Phi_tt` enter the consistent initial conditions and the velocity projection
(`phid = B v + Phi_t`, `gamma = -d/dt(B) v - 2 (B v)_t - Phi_tt`), derived by CasADi for any
element; the multiplier is the driving force or torque.

**Events** (contacts). An element type may have an `event` function, switching functions of
`(q, qd, p, t)` (a contact's penetration). `HhtIntegrator::try_step_to_event` does not accept a
step in which one changes sign: it locates the time of the sign change by regula falsi with the
Illinois modification on probe steps from the last accepted state (each a full step of another
length, never accepted), to `event_tol`, and accepts the step to just past it. So no step is
shorter than needed for the location, and an impact starts with no penetration. The PI controller
takes such a step as ended early (the next one is not shortened), the fixed step continues to its
grid point (a crossing in the last percent of a grid step keeps the full step). With `newton fixed`
(real time) events are not located. The contact law itself is smooth (`fmax`, regularized
friction), so no restart of the integrator is needed at an event.

**Initial state** (`HhtIntegrator::initialize`). Redundant constraints are found on the
constraint Jacobian B at the given positions (`System::find_redundant_constraints`: columns
equilibrated, rows of unit length, modified Gram-Schmidt in model order, a row whose part
orthogonal to the earlier ones is below 1e-8 is redundant) and deactivated
(`System::deactivate_constraints`: residual row `lam_c`, unit row in the iteration and the
initial-condition matrix, so the pattern grows by those diagonal entries and nothing else
changes). Redundancy of a position is told from that of the structure
(`HhtIntegrator::classify_redundant`): the mechanism is moved by 1e-3 along a motion it can make
(the null space of the active B, from the initial-condition matrix) and assembled there exactly;
rows independent there are redundant in this position only. They are checked after every
accepted step and made active again when their orthogonal part exceeds 1e-3 (a hysteresis
against the 1e-8 of the detection), with `System::activate_constraints` (the pattern keeps their
diagonal, so the linear solvers keep their analysis); only while one is off does a step pay for
the check. The rank is checked again (1e-6) after the static equilibrium, which can end in a
singular position (a stretched linkage hanging; integrated with the nearly dependent row active,
HHT went unstable there), and after a step that fails in Newton or the linear solver (then the
step is tried once more). A singular position as such rarely makes a step fail: the linear solver
takes the nearly singular, consistent system. Positions that violate the active constraints are
assembled by Newton's method with
the initial-condition matrix, `[M B^T; B 0] [delta; mu] = [0; -Phi]` (the smallest correction in
the mass metric), applied as `q o exp(delta)`. With `statics` the static equilibrium follows,
by pseudo-transient continuation (Kelley and Keyes 1998) with the generated iteration matrix at
the coefficients `(0, beta, 0, 1)`: its rows are `[M + beta K T, B^T; B, 0]`, i.e. Newton's method
regularized by `M / beta`; beta follows the switched evolution relaxation rule on the merit
`|a|_M`, the acceleration at rest from the initial-condition system, and the positions are
projected onto `Phi = 0` after every step. No generated function is added for any of it.

**HHT**, with `beta = (1-alpha)^2/4` and `gamma = 1/2 - alpha`, in two forms. Default
`arnold_bruls`: equations of motion at `t_{n+1}`, `alpha` only in the Newmark pseudo-acceleration
`a_{n+1} = (1+alpha) qdd_{n+1} - alpha qdd_n` (second order). `negrut` (legacy profile):
`r_dyn = M qdd/(1+alpha) + f_{n+1} - alpha/(1+alpha) f_n`. Constraint rows are scaled by the
inverse of the position sensitivity in both forms. Both forms use the same generated
functions, only with other coefficients: `(alpha, beta, gamma, h)` for Negrut,
`(0, (1+alpha) beta, (1+alpha) gamma, h)` for Arnold–Bruls. Arnold–Bruls runs on the Lie group
(Bruls, Cardona, Arnold 2012): `q_{n+1} = q_n o exp(incr)` with
`incr = h (v_n + h (1/2 - beta) a_n + h beta a_{n+1})`, Newmark on the velocities.
**Generalized-alpha** (`rho_inf`, Chung and Hulbert 1993, in this form Arnold and Bruls 2007) is
the same scheme with `alpha_m = (2 rho - 1)/(rho + 1)`, `alpha_f = rho/(rho + 1)`,
`gamma = 1/2 + alpha_f - alpha_m`, `beta = (gamma + 1/2)^2/4` and the pseudo-acceleration
`(1 - alpha_m) a_{n+1} + alpha_m a_n = (1 - alpha_f) qdd_{n+1} + alpha_f qdd_n`, i.e.
`a_{n+1} = c1 qdd_{n+1} + c2 qdd_n + c3 a_n`; the generated functions get `(0, c1 beta, c1 gamma, h)`.
HHT is the case `alpha_m = 0`, `alpha_f = -alpha` (and keeps its own expressions, so its results
are the same to the last bit). The test `integrator.spectral_radius` measures the spectral radius
of the runtime on a stiff linear oscillator (a recurrence fitted to the run) against the
amplification matrix of the textbook method. Newton stops by the legacy rule
(`newton legacy`, profile `legacy`) or when the last correction changes the velocities by less
than `newton_tol` (`newton velocity`, YAML and profile `v2`): `gamma h |dx| <= tol (1 + |qd|)`. A
criterion directly on `x` cannot go below the round-off floor `eps/(beta h^2)` of the scaled
constraint rows.

**Step size control** (only with `adaptive`; models without it, and real-time use, run with a
fixed step). Two controllers (`controller`):

- `pi` (YAML default): the PI controller of Gustafsson (1991), as in Hairer and Wanner, Solving
  ODEs II, IV.8 (`PiTimeStepper`): `h_new = h 0.9 err_n^(-0.7/3) err_{n-1}^(0.4/3)` with
  `err = sqrt(theta)`, the factor within [0.2, 5] and not above 1 after a rejection, a quarter
  after a Newton failure. Steps end exactly at the output times (`k output_step`, with a step
  split in two equal ones rather than a long and a very short one); a step shortened for an
  output does not shorten the next. On the pendulum it takes about as many steps as the legacy
  controller for the same error, with 6 to 10 times fewer rejected steps.
- `legacy` (`.fds` models, both profiles): the controller of legacy FreeDyn
  (`LegacyTimeStepper`: `SOL_SimTimeManagerHHT`, `SIM_SimulationObject`): step factor
  `0.9 theta^(-1/6)`, halving after a rejected step, output time handling.

The local error is the Newmark truncation term `C h^2 (qdd - qdd_n)` per velocity dof, in the RMS
norm with weights `eps w_i`; `theta <= 1` accepts. Negrut et al. (2007) Eq. 37a,
`C = beta - 1/(6(1+alpha))`, belongs to the force-weighted form and is kept for HHT with the
legacy controller. For the equations at `t_{n+1}` (Arnold-Bruls HHT with `pi`, generalized-alpha)
the position increment with `a_n = qdd(t_n + (alpha_m - alpha_f) h)` for accelerations linear in
time leaves `C = beta + (alpha_m - alpha_f)/2 - 1/6` (Newmark: `beta - 1/6`). Estimators of this
kind for Newmark schemes: Zienkiewicz and Xie (1991), Zeng, Wiberg, Li and Xie (1993), Earthquake
Eng. Struct. Dyn. 21, 555-571. The global error follows `eps` as `eps^(2/3)` (local `O(h^3)`,
global `O(h^2)`; test `integrator.pi_controller`). Only the weights differ by profile
(`error_norm`):

- `legacy` (profile `legacy`): `w_i = max(1, largest |s_i| so far)` (Negrut Eq. 35b, as
  legacy FreeDyn): once a coordinate has been large, its tolerance stays loose for the rest
  of the run.
- `mixed` (profile `v2`): absolute and relative tolerance `eps`, `w_i = 1 + max(|s_i,n|,
  |s_i,n+1|)` at the last accepted and the trial state, the standard weights of Hairer,
  Norsett and Wanner, Solving ODEs I, Sec. II.4. `s` is the element `scale` function: `|R|` for
  the translations; rotations of Lie group bodies have no magnitude to be relative to (`s = 0`,
  absolute tolerance only), Euler parameters `|theta|`.

No estimator specific to the Lie group form is used: the error analysis of Arnold, Bruls and
Cardona (2015), Numer. Math. 129, 149-179, gives its leading error term, but an estimator built
on it is not established in the literature. In the examples of this repository both weights
give the same steps (all results byte-identical); they differ when a coordinate has been larger
earlier in the run than it is now (a body that passes far from the origin and comes back).

**Scatter assembly.** At setup the global CSR pattern is built from the generated sparsity
patterns, plus the CSR value index of every local nonzero of every element. Per update the value
array is zeroed and local values are added through that map.

**Linear solver** behind `fd::LinearSolver` (`factorize`, `solve`). SuiteSparse KLU (default when
found: symbolic analysis once, then numerical refactorization with the kept pivot order, full
factorization when the pivot quality degrades), Eigen `SparseLU` (pattern analyzed once) and a
dense LU are provided; MKL Pardiso is meant to go behind the same interface. Multibody iteration
matrices are small and very sparse; there KLU is about 2.5x faster than `SparseLU` (pendulum, car model), whose
supernodal kernels pay off only for larger fill-in.

## Roads from OpenCRG files

A road given as data cannot be part of the generated code (the generated functions have no
table lookups), so the tires on such a road (`tire_local`, and the tire elements of extensions
with a road offset, chosen by the generator when `road.crg` is set) take the road as a local tangent plane in their parameters,
`p[road .. road+5] = (x0, y0, h0, gx, gy, mu)`. `System::update_roads` sets it from
`fd::Road` at the wheel center `(x0, y0)` before every residual, initial-condition and output
evaluation; the iteration matrix is evaluated at the state of the preceding residual. The
residual is exact at the wheel center; the Jacobian has the road gradient but not its curvature,
which Newton tolerates (same iteration counts as on the analytic road). A tire whose contact
point lies beside the wheel center takes the tangent-plane value there.

`fd::Road` (`runtime/src/crg.cpp`) reads and evaluates the files with the official ASAM OpenCRG C
library (`runtime/third_party/opencrg`, the unmodified `c-api/baselib` of OpenCRG 2.0.0,
Apache-2.0): one OpenCRG contact point per wheel (search history), z from `crgEvalxy2z`, the
gradient by central differences over +-1e-4 m (exact inside a grid cell; the bilinear surface
has kinks at cell edges). Modifiers follow section 6.4.6 of the standard: a file with a
modifiers section gets exactly those; otherwise freedyn2's defaults apply. They keep the file's
coordinates and fill NaN grid values with the last valid one. The library's own defaults would
move the reference point to the origin. A failed `crgCheck` (e.g. reference line curvature
above the file's warning limits) is reported and the data are used, as in the OpenCRG tools.
Relative include-file paths inside a CRG file are resolved by the library against the working
directory.

An own implementation of the format, written first without access to the specification, was
compared with the library on the sample roads of the OpenCRG repository. It matched on straight
and gently curved roads but differed elsewhere:
- the integration of the heading channel (the library uses the heading at the end of each
  segment, blended with a backward integration when the end point is given);
- default lateral positions of numbered long sections;
- the default modifiers;
- the curve mapping.

It was replaced by the library.

## Real-time mode

`solver.newton: fixed` (YAML; `freedyn2_run --newton-fixed N`) makes every step the same work:
exactly `newton_iterations` Newton corrections from the predictor (default 2), no convergence
test, no step size control (fixed step), and the linear solver keeps the pivot order of its
first factorization (KLU: numerical refactorization only, also when the pivot quality estimate
degrades; a new pivot order only if the refactorization is singular). After the last
correction the residual is not evaluated (with the Arnold-Bruls form no `f_n` term needs it),
and the element scales of the error estimate are not computed. `StepResult::correction`, the
velocity change of the last correction relative to `1 + |qd|`, is what to monitor;
`freedyn2_run` prints its largest value.

How far one or two corrections are from converged Newton (`newton velocity`, tolerance 1e-10)
at h = 1 ms, against the discretization error of that step (converged run against h = 0.1 ms);
largest deviation of the angular velocities over the run [rad/s]:

| model | discretization error | N = 1 | N = 2 |
|---|---|---|---|
| car on the dynamometer (`examples/scaling`, 5 s) | 8.0e-4 | 7.0e-9 | 1.1e-11 |
| vehicle with tires on a rough road (10 s) | 2.2e-3 | 2.4e-7 | 1.0e-10 |

The Newton error is 50 (N = 1) to 10^7 (N = 2) times smaller than the error of the step itself:
the predictor is close to the solution at 1 ms. Median time per step (one core, Xeon 2.1 GHz):

| model | converged (2-4 iterations) | N = 1 | N = 2 |
|---|---|---|---|
| car | 175 us | 81 us | 164 us |
| vehicle with tires | 297 us | 125 us | 231 us |

N = 2 is the default: the margin against strongly nonlinear events (tire lift-off, impacts) at
twice the cost of N = 1, which fits budgets that are tight.

**Determinism.** Counted instructions per step of a vehicle model (callgrind) in two phases of
a maneuver (straight running, then cornering) differ by about 3 % with N fixed (4 %
converged), and the whole difference is in the math library (`sin`, `cos`, `atan`: their cost
depends on the argument); the KLU refactorization and all generated code execute the same
number of instructions in every step. The generated element functions are straight-line code
(`if_else` and `step` are arithmetic blends of all cases; the spline segment lookup is a
binary search in the runtime, its cost grows with the log of the number of points), a time step
allocates no memory (work buffers are allocated with the system; exceptions only on failure),
and the scatter assembly visits the same nonzeros every step.

The tails of the wall-clock distribution (`--timing`: min, median, p99, p99.9, max; `--timing-log`
per step, with the CPU time of the thread and the new pivot orders) come from the machine: on
the shared cloud machine of these measurements the slow steps of two identical runs are
different steps (2 of 88 in common for the car). On the target, pin the thread to a core of its
own and run it at high priority. Not deterministic: result output (CSV formatting) at output
steps, the legacy modified Newmark option (allocates).

## Runtime inputs

A program that runs a model in a loop with the outside world (a simulator, a hardware-in-the-
loop rig) changes the model's [inputs](reference/model-file.md#runtime-inputs) between steps:

```cpp
fd::Model model = fd::load_model("bike.fdm");
fd::System sys(model);
fd::HhtIntegrator hht(sys, model.solver, "klu");
const int steer = sys.input_index("T_steer");   // -1: the model has no such input
hht.initialize();
for (;;) {
  sys.set_input(steer, read_rider_torque());     // held over the next step
  hht.step();
  sys.outputs(y);                                // channels by name: sys.output_index("...")
}
```

The generator gives an input a slot in the parameters p of every element whose law uses it
(`inputs name:offset` in the model file) and writes its default (`input name value`).
`set_input` writes the value into those slots; the generated functions read p on every call,
so the next residual and iteration matrix see it. Nothing is rebuilt and nothing is
allocated: setting an input costs a few stores, and the real-time properties above hold.
The slots survive the element state update of `post_step`, which passes untouched entries
of p through.

## Discrete adjoint

`freedyn2_adjoint` computes the gradient of a cost functional of a simulated motion with respect
to the element parameters, the runtime inputs at every accepted step (and the rows of an inputs
file) and the initial state, by the discrete adjoint method (Lauss, Oberpeilsteiner, Steiner,
Nachbagauer: the time integration scheme itself is differentiated, so the gradient is exact for the
discrete solution). It is the basis of parameter identification and optimal control.

**Kept apart from the forward simulation.** The adjoint functions of the element types are
generated by `fdgen.adjoint` from each type's own `res`, `ic`, `update` and `out` (no element
builder, forward role or `FD_REGISTRY_ABI` changes), into C files and a registry of their own
(`fd_adjoint_registry`, CMake target `fd_adjoint_generated`, option `FD_BUILD_ADJOINT`); for a
model plugin `fdgen.adjoint.generate_adjoint_plugin` compiles `<model>_adjoint.so` next to
`<model>_plugin.so`, only when asked. `freedyn2_run`, the FMU and `freedyn2_runtime` do not link any
of it. The forward code has three hooks: `HhtIntegrator::set_accept_hook` (called after the initial
state and every accepted step; empty by default: one test per step), the read-only
`HhtIntegrator::scheme` and `pseudo_acceleration`, and `System` naming `Adjoint` and `Trajectory`
friends (they read the element instances). Results of `freedyn2_run` are byte-identical to those
before the adjoint existed, and the time per step is the same (tests: `test_adjoint.py`).

**Roles** (`fdgen.adjoint.ROLES`, vector-Jacobian products): `adj_res` ((dr/dz)^T mu for z = q, qd,
qdd, lam, p, t), `adj_ic` (of `A [qdd; lam] - b` at the initial state), `adj_update` (of `q_n o
exp(incr)` for q_n and incr), `adj_out` (of all output channels). Derivatives are taken in the
*stored* coordinates: the integrator computes q_n+1 = update(q_n, incr), so the chain rule through
update and res is the exact derivative on the Lie group, without tangent-space operators
(`dr/dq update_incr = dr/ddelta T(incr)`, the iteration matrix). Reverse mode, except for functions
with an `if_else` (the exponential map): forward mode there, since reverse mode multiplies the
derivative of the branch not taken (nan at a zero rotation) by a zero seed.

**Backward sweep** (`fd::Adjoint::gradient`, `runtime/src/adjoint.cpp`; the reference in numpy is
`gradient` in `tests/python/test_adjoint.py`). A `Trajectory` records every accepted state (q, qd,
qdd, the pseudo-acceleration a, incr, inputs, the element state of post functions, the inactive
constraints). Per step, from the last: the cotangents g of (q, qd, qdd, a, lam)_n+1 from the cost
(trapezoidal rule over the states) and the later steps give `J^T mu = -(d s_n+1/dx)^T g` with the
iteration matrix J of the step (assembled by `System::iteration_matrix`, transposed, its own
`LinearSolver`), then `e = g + (dR/d(q, qd))^T mu` and the cotangents of state n through the Newmark
relations (`a_n+1 = c1 qdd_n+1 + c2 qdd_n + c3 a_n`, HHT and generalized-alpha) and `adj_update`;
`(dR/dp)^T mu` adds to the parameters and to the inputs of that step. At the start `A^T nu = -g` with
the initial-condition matrix A. Rows of inactive constraints are `lam_c = 0` and carry no element
derivative. Not differentiated (held as computed): the step sizes (also those ended at an event),
the assembly of the initial positions and the projection of the initial velocities (exact for a
consistent initial state; a joint parameter that moves the assembly is not), the static
equilibrium (refused), switches of redundant constraints, element state (continuous angles),
spline segments. Refused: the Negrut form, legacy modified Newmark, `jacobian no_qvv`, `newton fixed`.

**Free end time** (`fd::Cost::end_channel`, time-optimal control). The cost ends where a channel
first crosses a value: between the recorded states e-1 and e at `t_end = t_e-1 + theta h`, `theta =
g_e-1 / (g_e-1 - g_e)` with `g = y - value`. Integral terms run to `t_end` (the part theta of the last
interval with the integrand linear in it), final terms are interpolated there, `time_weight t_end`
adds the time. `dJ/dtheta = h (time weight + integrand at t_end) + sum of the final terms' (dS/dy)
(y_e - y_e-1)` goes to the channel at the two states through `d theta / d g`: the discrete form of
the transversality condition of the continuous adjoint (Eichmair et al., Eq. 14, 16). The sweep starts
at state e. `penalty` terms (zero in a band, quadratic, then linear outside) are state constraints.

## Viewer

The viewer is a page in the browser, served by `freedyn2 view` on localhost. Python prepares
everything that needs the model (`fdgen.view.scene`): shapes and joint frames in body
coordinates, spring and bushing points on their bodies, the road as a grid with friction
(the analytic road with the formulas of `fdgen.tire` around the tire contact points of the
results; an OpenCRG road sampled over its whole length by `freedyn2_road --grid`, so with the
runtime's library and placement). The page only places each body by its `R` and `theta`
columns of the result CSV per output time, so it needs no model knowledge and works on any
result file with these columns. Shapes never reach the `.fdm` file: the golden manifest is
unchanged by them.

The server polls the modification times of the model, its meshes and the given result file;
a change rebuilds (and re-simulates) in the background and raises the version the page polls.
`--export` writes the page, three.js, scene, results and meshes into one HTML file (the
modules as blob URLs of an import map), to pass a result on without freedyn2.

Every simulation is a run (`View.runs`, the last 20 and the reference): the page loads the
runs it compares (`/api/runs/<id>.csv`), and while a simulation runs it draws
`/api/running.csv`, the rows written so far (the runtime flushes its CSV every 0.25 s). A new
request raises a generation counter; the rebuild of an older one kills its `freedyn2_run` and
leaves no run, so the page never waits for values that are no longer wanted.

The page also talks back (`web/panels.js`; POST requests only from the page of the server
itself): tuned numbers go to `/api/overrides`, which the server applies to the YAML data before
validation (`apply_overrides`, paths like `forces.spring.stiffness`) on every rebuild, without
touching the file; `/api/modes` linearizes about a result row with the iteration matrices of
the elements (`fdgen.linearize.modes`), for other tuned values (live, root locus) with the
constraint forces recomputed from the elements' `ic` functions in that state
(`consistent_lambda`), since those of the run belong to the model before; notes are files next to the model
(`fdgen.view.notes`), so the person and the assistant share them without a running server.
Force arrows are drawn from the force outputs alone (vectors in their frames), no model code
in the page.

The editor (`web/editor.js`, `fdgen.view.source`) writes the model file itself (`/api/source`),
so a save takes the same path as one from any other editor: the file watch rebuilds. A save
carries the stamp (a hash) of the text it was made from and is refused while the file on disk
has another one, so the editor never overwrites a change of the assistant it has not seen.
`/api/lint` checks a text that is not saved yet: YAML, then every schema error, then the model
rules of `validate`, each at a line (the node of the error's path; for model errors the element
the message names). Completion and hover help come from the JSON schema (`/api/schema`) and an
outline of the text by indentation (sections and their names), so they work on text that does
not parse yet.

## Checks and assistants

The intended way of working: an assistant writes and changes the model file, a person checks
and decides. That only works if checking is cheaper than modelling, hence `fdgen.checks`
(plausibility findings and references, plain functions on the validated model and the result
columns), used by the command line (`freedyn2 check`), the viewer (Checks panel, inspector,
runs to compare) and the MCP server. The MCP tools are methods of `fdgen.mcp_server.Session`,
testable without the SDK; `serve` only registers them. Runs live in the session's work
directory, so an assistant compares a change with the run before (`compare`) the same way the
person does in the viewer.

## Conventions

- Rigid body (`rigid_body`, default): Lie group R^3 x SO(3). Configuration `q = [R; theta]`
  (stored), velocity `v = [Rdot; omega_bar]` (6 dofs: global velocity of the center of mass,
  body-frame angular velocity). `theta = [theta0..theta3]` is a unit quaternion (Euler
  parameters, `theta0` scalar part) that only stores the rotation; the configuration is updated
  by the exponential map, so there is no normalization constraint.
- Legacy rigid body (`rigid_body_euler`, `legacy` profile only): absolute coordinates
  `q = [R; theta]`, `qd = dq/dt`, normalization constraint `theta.theta = 1`, as the legacy kernel.
- Rotation matrix exactly Shabana 2005, Eq. 2.13. `omega = 2 G thetadot` (global),
  `omega_bar = 2 Gbar thetadot` (body frame), `A = G Gbar^T` on `|theta| = 1`.
- Input `velocity` and `angular_velocity` are in **global** components. The initial
  `thetadot = 1/2 G^T omega` satisfies `theta . thetadot = 0`.
- `inertia` are the principal moments about the center of mass in the body frame.
- Output (CSV) per body: `R`, `theta`, `Rdot`, `omega` (global), `omega_body`, `T`, `H`
  (global angular momentum about the center of mass `A J omega_bar`), `theta_norm`, `Rddot`,
  `omegadot`, `omegadot_body` (from the solved accelerations `qdd`: every output function takes
  `(q, qd, qdd, p, t)`, `fdgen.kinematics.OUT_INPUTS`); per sensor (library element `sensor`,
  no load) the motion of a point in a frame fixed in its body; per joint
  primitive `<joint>.<dx|dy|dz|ax|ay|az>.lambda` (Lagrange multiplier of the scaled constraint).
- `gravity` (global acceleration) acts at the center of mass of every body, `Q = [m g; 0]`.
- Joints connect `body1` (a body) with `body2` (a body or `ground`, the default). `location`
  (global) and `orientation` (Euler parameters of the joint frame K, global) are given in the
  initial configuration; the joint frame moves with `body1` and, for body-body joints, its copy
  with `body2`. `type` selects which relative motions are fixed in K: `fixed` (all six),
  `spherical` (dx, dy, dz), `revolute` (all but az: free rotation about the K z axis),
  `cylindrical` (dx, dy, ax, ay), `prismatic` (all but dz) or `generic` with an explicit `fix`
  list, the same set as the legacy `Constraint Generic`.
- Each fixed direction is one scalar primitive constraint element, as in the legacy kernel:
  translation to the ground `n.(R1 + A1 u1) = c` (K axis `n` global), body-body
  `(R2 + A2 u2 - R1).(A1 n1) = c` (K axis carried by body1), rotation `(A1 b1).(A2 b2) = c` for
  the pairs of K axes (ax: y, z; ay: x, z; az: x, y; `A2 = I` for the ground). The constants `c`
  are the initial values, so every primitive is zero in the initial configuration. `transfix_ground`, `rotfix_ground`, `transfix_bb`, `rotfix_bb`
  (Lie group) and `*_euler` (legacy profile).
