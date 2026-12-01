"""Discrete adjoint method (fdgen.adjoint): the generated vector-Jacobian products, and the
gradient of a cost functional of a whole simulation against finite differences.

The end-to-end test integrates a spatial double pendulum of Lie group bodies (spherical joints to
the ground and between the bodies, a spring-damper, a force that changes in every step: a
control) with the Arnold-Bruls HHT and generalized-alpha steps of the runtime (fd::HhtIntegrator,
fixed step), written here in numpy on the generated element functions. Its backward sweep is the
reference for the runtime's adjoint: the gradient of the cost with respect to parameters,
including their effect on the consistent initial accelerations, and with respect to the control
in every step must agree with central differences of the whole simulation.
"""

from pathlib import Path

import casadi as ca
import numpy as np
import pytest

from fdgen import codegen, forces, joints, rigid_body
from fdgen.adjoint import ROLES, adjoint_functions


def _arr(x):
    return np.array(ca.DM(x), dtype=float)


def _vec(x):
    return _arr(x).ravel()


# --- the generated products against the Jacobians of the element functions ----------------------

def _random_inputs(fun, rng):
    """Random dense values of the inputs of fun; unit quaternions are not needed (all products
    are plain derivatives in the stored coordinates)."""
    return [rng.normal(size=fun.size1_in(k)) * 0.5 + (1.0 if fun.name_in(k) == "p" else 0.0)
            for k in range(fun.n_in())]


def _check_vjp(fwd, adj, outputs, rng):
    """adj(ins, w) = (d y/d z)^T w for the inputs z named in adj's outputs, y = outputs(fwd(ins))."""
    ins = _random_inputs(fwd, rng)
    sym = fwd.sx_in()
    y = outputs(fwd.call(sym))
    w = rng.normal(size=y.numel())
    got = adj.call(ins + [w])
    for k, name in enumerate(adj.name_out()):
        z = sym[fwd.name_in().index(name[:-len("_bar")])]
        if z.numel() == 0:
            continue
        jac = ca.Function("dydz", sym, [ca.jacobian(y, z)])
        ref = _arr(jac.call(ins)[0]).T @ w
        np.testing.assert_allclose(_vec(got[k]), ref, rtol=1e-10, atol=1e-10 * (1 + np.max(np.abs(ref))))


@pytest.mark.parametrize("name", ["rigid_body", "rigid_body_euler", "transfix_ground", "rotfix_bb", "transfix_bb",
                                  "spring_damper_bb", "bushing_ground", "torsion_bb", "force_body",
                                  "contact_sphere_plane_bb", "flex_frame", "flex_mode"])
def test_products_are_transposed_jacobians(name, rng):
    elem = codegen.ELEMENT_BUILDERS[name]()
    adj = adjoint_functions(name, elem)
    assert set(adj) <= set(ROLES)
    _check_vjp(elem.res, adj["adj_res"], lambda o: o[0], rng)
    names = elem.ic.name_in()
    # adj_ic: e = A [qdd; lam] - b
    sym = elem.ic.sx_in()
    A, b = elem.ic.call(sym)[0:2]
    e = ca.Function("e", sym, [ca.mtimes(A, ca.vertcat(sym[names.index("qdd")], sym[names.index("lam")])) - b],
                    names, ["e"])
    _check_vjp(e, adj["adj_ic"], lambda o: o[0], rng)
    if "update" in elem.funs:
        _check_vjp(elem.update, adj["adj_update"], lambda o: o[0], rng)
    else:
        assert "adj_update" not in adj
    if "out" in elem.funs and elem.out.n_out():
        _check_vjp(elem.out, adj["adj_out"], lambda o: ca.vertcat(*[ca.densify(ca.vec(x)) for x in o]), rng)


def test_products_finite_without_rotation():
    """A body that does not turn (rotation increment exactly zero, a prismatic joint): the
    products of the exponential map stay finite (reverse mode gave 0 * nan there)."""
    lie = rigid_body.build()
    adj = adjoint_functions("rigid_body", lie)["adj_update"]
    o = adj(np.r_[0, 0, 0, 1, 0, 0, 0.0], np.zeros(6), np.ones(7))
    np.testing.assert_allclose(_vec(o[1]), [1, 1, 1, 0.5, 0.5, 0.5])
    assert np.all(np.isfinite(_vec(o[0])))


def test_every_library_type_gets_its_roles():
    """Every type with res gets adj_res and adj_ic; owners of coordinates adj_update."""
    for name, build in codegen.ELEMENT_BUILDERS.items():
        elem = build()
        adj = adjoint_functions(name, elem)
        assert "adj_res" in adj and "adj_ic" in adj, name
        assert ("adj_update" in adj) == ("update" in elem.funs), name


def test_forward_roles_unchanged():
    """The adjoint does not add roles to the registry of the forward simulation."""
    from fdgen.lagrange import ROLES as FORWARD
    assert not set(ROLES) & set(FORWARD)
    assert codegen.REGISTRY_ABI == 4


# --- end to end: a whole simulation ----------------------------------------------------------------

class Element:
    def __init__(self, funs, coords, dofs, cons, p, nv):
        self.f, self.adj = funs, adjoint_functions("e", funs)
        self.coords, self.dofs, self.cons = list(coords), list(dofs), list(cons)
        self.map = self.dofs + [nv + c for c in self.cons]
        self.p = np.asarray(p, dtype=float)

    def local(self, q, v, qdd, lam, incr):
        return q[self.coords], v[self.dofs], qdd[self.dofs], lam[self.cons], incr[self.dofs]


class Pendulum:
    """Spatial double pendulum: body 1 hangs at the origin by a spherical joint, body 2 at the
    tip of body 1; a spring-damper from the tip of body 2 to a ground point; a global force at
    the tip of body 2 whose components are the control U[n] in step n (U[0]: initial state)."""

    nq, nv, nc = 14, 12, 6

    def __init__(self, theta):
        k, d, m2 = theta
        lie = rigid_body.build()
        nv = self.nv
        b1 = list(range(7)), list(range(6))
        b2 = list(range(7, 14)), list(range(6, 12))
        e = np.eye(3)
        self.bodies = [Element(lie, *b1, [], [1.0, 0.01, 0.08, 0.08, 0, 0, -9.81], nv),
                       Element(lie, *b2, [], [m2, 0.02, 0.1, 0.1, 0, 0, -9.81], nv)]
        tg, tb = joints.build("transfix_ground"), joints.build("transfix_bb")
        self.joints = [Element(tg, *b1, [i], [*e[i], -0.5, 0, 0, 0.0], nv) for i in range(3)]
        self.joints += [Element(tb, b1[0] + b2[0], b1[1] + b2[1], [3 + i], [*e[i], 0.5, 0, 0, -0.5, 0, 0, 0.5 * e[i][0]], nv)
                        for i in range(3)]
        self.spring = Element(forces.build("spring_damper_ground"), *b2, [], [0.5, 0, 0, 2.0, 0.5, 0.3, k, d, 0.4, 0.0], nv)
        self.force = Element(forces.build("force_global"), *b2, [], [0.5, 0, 0, 0, 0, 0], nv)
        self.elems = self.bodies + self.joints + [self.spring, self.force]
        self.q0 = np.r_[0.5, 0, 0, 1, 0, 0, 0, 1.5, 0, 0, 1, 0, 0, 0]
        # theta -> (element, slot) and the control slots
        self.theta_slots = [(self.spring, 6), (self.spring, 7), (self.bodies[1], 0)]
        self.out_offsets = np.cumsum([0] + [lie.out.size1_out(i) * lie.out.size2_out(i) for i in range(lie.out.n_out())])
        self.out_names = lie.out.name_out()

    def set_control(self, u):
        self.force.p[3:6] = u

    def residual(self, q, v, qdd, lam, coef, incr, t):
        r = np.zeros(self.nv + self.nc)
        for e in self.elems:
            r[e.map] += _vec(e.f.res(*e.local(q, v, qdd, lam, incr)[:4], e.p, coef, incr[e.dofs], t)[0])
        return r

    def iteration_matrix(self, q, v, qdd, lam, coef, incr, t):
        n = self.nv + self.nc
        J = np.zeros((n, n))
        for e in self.elems:
            J[np.ix_(e.map, e.map)] += _arr(e.f.iter(*e.local(q, v, qdd, lam, incr)[:4], e.p, coef, incr[e.dofs], t))
        return J

    def ic(self, q, v, t):
        n = self.nv + self.nc
        A, b = np.zeros((n, n)), np.zeros(n)
        z = np.zeros(self.nv)
        for e in self.elems:
            o = e.f.ic(q[e.coords], v[e.dofs], z[e.dofs], np.zeros(len(e.cons)), e.p, np.zeros(4), z[e.dofs], t)
            A[np.ix_(e.map, e.map)] += _arr(o[0])
            b[e.map] += _vec(o[1])
        return A, b

    def update(self, q_n, incr):
        q = q_n.copy()
        for e in self.bodies:
            q[e.coords] = _vec(e.f.update(q_n[e.coords], incr[e.dofs]))
        return q

    def output(self, q, v, qdd, name, body=1):
        e = self.bodies[body]
        y = e.f.out(q[e.coords], v[e.dofs], qdd[e.dofs], e.p, 0.0)
        return _vec(y[self.out_names.index(name)])


SCHEMES = {"hht": dict(alpha=-0.1), "generalized_alpha": dict(rho_inf=0.6)}


def coefficients(alpha=None, rho_inf=None):
    """beta, gamma, c1, c2, c3 of fd::HhtIntegrator (Arnold-Bruls form): a_n+1 = c1 qdd_n+1 +
    c2 qdd_n + c3 a_n."""
    if rho_inf is None:
        return 0.25 * (1 - alpha) ** 2, 0.5 - alpha, 1 + alpha, -alpha, 0.0
    am, af = (2 * rho_inf - 1) / (rho_inf + 1), rho_inf / (rho_inf + 1)
    gamma = 0.5 + af - am
    return 0.25 * (gamma + 0.5) ** 2, gamma, (1 - af) / (1 - am), af / (1 - am), -am / (1 - am)


H, N = 0.01, 60
W_ACC, W_LAM = 1e-3, 1e-4


def target(t):
    return np.array([1.2, 0.4 * np.sin(3 * t), -0.6])


def cost_terms(m, s, t):
    """phi of one state and its gradient with respect to the body-2 outputs R, Rddot and lam."""
    R, Rdd = m.output(s["q"], s["v"], s["qdd"], "R"), m.output(s["q"], s["v"], s["qdd"], "Rddot")
    d = R - target(t)
    phi = 0.5 * d @ d + 0.5 * W_ACC * Rdd @ Rdd + 0.5 * W_LAM * s["lam"] @ s["lam"]
    return phi, d, W_ACC * Rdd, W_LAM * s["lam"]


def simulate(theta, U, scheme):
    """Fixed-step integration as fd::HhtIntegrator (Arnold-Bruls); returns the states and the cost
    J = sum_{n=1..N} h phi_n."""
    beta, gamma, c1, c2, c3 = coefficients(**SCHEMES[scheme])
    coef = np.array([0.0, c1 * beta, c1 * gamma, H])
    m = Pendulum(theta)
    q, v = m.q0.copy(), np.zeros(m.nv)
    m.set_control(U[0])
    A, b = m.ic(q, v, 0.0)
    x = np.linalg.solve(A, b)
    states = [dict(q=q, v=v, qdd=x[:m.nv], lam=x[m.nv:], a=x[:m.nv].copy(), incr=np.zeros(m.nv))]
    J = 0.0
    for n in range(N):
        s, t = states[-1], (n + 1) * H
        m.set_control(U[n + 1])
        x = np.r_[s["qdd"], s["lam"]]

        def state(x):
            a = c1 * x[:m.nv] + c2 * s["qdd"] + c3 * s["a"]
            incr = H * s["v"] + H * H * ((0.5 - beta) * s["a"] + beta * a)
            return m.update(s["q"], incr), s["v"] + H * ((1 - gamma) * s["a"] + gamma * a), a, incr

        for _ in range(30):
            q, v, a, incr = state(x)
            r = m.residual(q, v, x[:m.nv], x[m.nv:], coef, incr, t)
            dx = np.linalg.solve(m.iteration_matrix(q, v, x[:m.nv], x[m.nv:], coef, incr, t), -r)
            x = x + dx
            if np.max(np.abs(dx)) < 1e-13 * (1 + np.max(np.abs(x))):
                break
        q, v, a, incr = state(x)
        states.append(dict(q=q, v=v, qdd=x[:m.nv], lam=x[m.nv:], a=a, incr=incr))
        J += H * cost_terms(m, states[-1], t)[0]
    return states, J


def gradient(theta, U, scheme, states):
    """The discrete adjoint sweep (reference for the runtime): dJ/dtheta and dJ/dU."""
    beta, gamma, c1, c2, c3 = coefficients(**SCHEMES[scheme])
    coef = np.array([0.0, c1 * beta, c1 * gamma, H])
    m = Pendulum(theta)
    nv = m.nv
    gq, gv, gqdd, ga, glam = np.zeros(m.nq), np.zeros(nv), np.zeros(nv), np.zeros(nv), np.zeros(m.nc)
    g_theta, g_U = np.zeros(len(theta)), np.zeros_like(U)
    body2 = m.bodies[1]

    def collect_p(pbar):
        """Parameter cotangents per element -> theta and the control of this step."""
        for k, (e, slot) in enumerate(m.theta_slots):
            g_theta[k] += pbar.get(id(e), np.zeros(len(e.p)))[slot]
        return pbar.get(id(m.force), np.zeros(6))[3:6]

    def update_adj(q_n, incr, w):
        uq, uincr = np.zeros(m.nq), np.zeros(nv)
        for e in m.bodies:
            o = e.adj["adj_update"](q_n[e.coords], incr[e.dofs], w[e.coords])
            uq[e.coords], uincr[e.dofs] = _vec(o[0]), _vec(o[1])
        return uq, uincr

    for n in range(N, 0, -1):
        s, s0, t = states[n], states[n - 1], n * H
        m.set_control(U[n])
        # cost at step n: phi of the outputs R, Rddot of body 2 (adj_out) and of lam
        _, dR, dRdd, dlam = cost_terms(m, s, t)
        w = np.zeros(m.out_offsets[-1])
        w[m.out_offsets[0]:m.out_offsets[0] + 3] = H * dR
        k = m.out_names.index("Rddot")
        w[m.out_offsets[k]:m.out_offsets[k] + 3] = H * dRdd
        o = body2.adj["adj_out"](s["q"][body2.coords], s["v"][body2.dofs], s["qdd"][body2.dofs], body2.p, t, w)
        gq[body2.coords] += _vec(o[0])
        gv[body2.dofs] += _vec(o[1])
        gqdd[body2.dofs] += _vec(o[2])
        pbar = {id(body2): _vec(o[3])}
        glam += H * dlam
        # step n-1 -> n: J^T mu = -(d state_n / d x)^T g
        _, gincr = update_adj(s0["q"], s["incr"], gq)
        g_a = ga + H * H * beta * gincr + H * gamma * gv
        gx = np.r_[gqdd + c1 * g_a, glam]
        Jm = m.iteration_matrix(s["q"], s["v"], s["qdd"], s["lam"], coef, s["incr"], t)
        mu = np.linalg.solve(Jm.T, -gx)
        eq, ev = gq.copy(), gv.copy()
        for e in m.elems:
            o = e.adj["adj_res"](*e.local(s["q"], s["v"], s["qdd"], s["lam"], s["incr"])[:4], e.p, coef,
                                 s["incr"][e.dofs], t, mu[e.map])
            eq[e.coords] += _vec(o[0])
            ev[e.dofs] += _vec(o[1])
            pbar[id(e)] = pbar.get(id(e), 0) + _vec(o[4])
        g_U[n] += collect_p(pbar)
        # cotangents of state n-1
        uq, uincr = update_adj(s0["q"], s["incr"], eq)
        ea = ga + H * H * beta * uincr + H * gamma * ev
        gq, gv = uq, ev + H * uincr
        ga, gqdd, glam = H * H * (0.5 - beta) * uincr + H * (1 - gamma) * ev + c3 * ea, c2 * ea, np.zeros(m.nc)
    # initial state: A [qdd0; lam0] = b with a0 = qdd0
    s = states[0]
    m.set_control(U[0])
    A, _ = m.ic(s["q"], s["v"], 0.0)
    nu = np.linalg.solve(A.T, -np.r_[gqdd + ga, glam])
    pbar = {}
    z = np.zeros(nv)
    for e in m.elems:
        o = e.adj["adj_ic"](s["q"][e.coords], s["v"][e.dofs], s["qdd"][e.dofs], s["lam"][e.cons], e.p, np.zeros(4),
                            z[e.dofs], 0.0, nu[e.map])
        pbar[id(e)] = _vec(o[2])
    g_U[0] += collect_p(pbar)
    return g_theta, g_U


@pytest.mark.parametrize("scheme", list(SCHEMES))
def test_gradient_of_a_simulation_against_finite_differences(scheme):
    rng = np.random.default_rng(7)
    theta = np.array([40.0, 1.5, 0.8])  # spring stiffness, damping, mass of body 2
    U = rng.normal(size=(N + 1, 3)) * 2.0
    states, J = simulate(theta, U, scheme)
    assert np.isfinite(J) and J > 0
    g_theta, g_U = gradient(theta, U, scheme, states)

    def fd(perturb, eps):
        return (simulate(*perturb(eps), scheme)[1] - simulate(*perturb(-eps), scheme)[1]) / (2 * eps)

    for k in range(len(theta)):
        eps = 1e-5 * max(1.0, abs(theta[k]))
        ref = fd(lambda e: (theta + e * np.eye(len(theta))[k], U), eps)
        assert abs(g_theta[k] - ref) <= 1e-6 * abs(ref) + 1e-8, (k, g_theta[k], ref)
    # the control: first and last step, and some between
    for n, i in [(0, 1), (1, 0), (17, 2), (N // 2, 1), (N - 1, 2), (N, 1)]:
        def perturb(e, n=n, i=i):
            V = U.copy()
            V[n, i] += e
            return theta, V
        ref = fd(perturb, 1e-5)
        assert abs(g_U[n, i] - ref) <= 1e-6 * abs(ref) + 1e-8, (n, i, g_U[n, i], ref)


# --- the runtime (freedyn2_adjoint) ----------------------------------------------------------------

def _program():
    from fdgen import adjoint
    try:
        return adjoint.find_adjoint()
    except FileNotFoundError:
        pytest.skip("freedyn2_adjoint not built")


def _with_p(fdm_text, element, slot, delta):
    """The model file with p[slot] of the element changed by delta."""
    out, inside = [], False
    for line in fdm_text.splitlines():
        if line.startswith("element "):
            inside = line.split()[2] == element
        if inside and line.startswith("p "):
            v = line.split()[1:]
            v[slot] = repr(float(v[slot]) + delta)
            line = "p " + " ".join(v)
        out.append(line)
    return "\n".join(out) + "\n"


@pytest.fixture(scope="module")
def oscillator(tmp_path_factory):
    """examples/input_oscillator (an expression force with the input F, a driver with the input
    z_set) with its adjoint plugin, Newton converged to round-off (for the finite differences),
    an inputs file and a cost with a reference curve."""
    from fdgen import adjoint, cli
    _program()
    d = tmp_path_factory.mktemp("oscillator")
    root = Path(__file__).resolve().parents[2]
    fdm, model, _ = cli.build(root / "examples" / "input_oscillator.yaml", d)
    assert adjoint.generate_adjoint_plugin(model, d).is_file()
    fdm.write_text(fdm.read_text().replace("newton_tol 1e-10", "newton_tol 1e-15"))
    t = np.linspace(0, 1, 11)
    np.savetxt(d / "u.csv", np.c_[t, 5 * np.sin(4 * t) + 1, 0.1 * t], delimiter=",", header="t,F,z_set", comments="")
    tr = np.linspace(0, 1, 51)
    np.savetxt(d / "ref.csv", np.c_[tr, 20 * np.sin(6 * tr)], delimiter=",", header="t,z", comments="")
    cost = adjoint.write_cost(d / "cost.txt", [("integral", "z_mm.value", 1.0, "ref.csv:z"),
                                               ("integral", "force.value", 0.01), ("final", "position.lambda", 0.5, 0.2)])
    return d, fdm, cost


OSC_OPTIONS = ["--end-time", "1", "--step", "0.005"]


def test_runtime_gradient_against_finite_differences(oscillator):
    """freedyn2_adjoint: the gradient with respect to element parameters (a body, the expression
    force of a plugin) and to the rows of the inputs file equals central differences."""
    from fdgen import adjoint
    d, fdm, cost = oscillator
    opts = OSC_OPTIONS + ["--inputs", str(d / "u.csv")]
    g = adjoint.gradient(fdm, cost, opts, out=d / "g.json")
    base = fdm.read_text()

    def J(text=None, inputs=None):
        f = d / "pert.fdm"  # next to the plugins it names
        f.write_text(text or base)
        o = list(OSC_OPTIONS) + ["--inputs", str(inputs or d / "u.csv")]
        return adjoint.gradient(f, cost, o, out=d / "gp.json")["cost"]

    params = {e["element"]: e for e in g["parameters"]}
    for element, slot in [("mass", 0), ("drive", 0), ("drive", 1)]:  # mass; k, d of the force law
        assert params[element]["free"][slot]
        eps = 1e-5
        fd = (J(_with_p(base, element, slot, eps)) - J(_with_p(base, element, slot, -eps))) / (2 * eps)
        assert abs(params[element]["dJ_dp"][slot] - fd) <= 1e-6 * abs(fd), (element, slot)
    u = np.loadtxt(d / "u.csv", delimiter=",", skiprows=1)
    for row in (0, 4, 10):
        def with_u(delta):
            v = u.copy()
            v[row, 1] += delta
            np.savetxt(d / "up.csv", v, delimiter=",", header="t,F,z_set", comments="")
            return J(inputs=d / "up.csv")
        fd = (with_u(1e-4) - with_u(-1e-4)) / 2e-4
        assert abs(g["input_series"]["F"][row] - fd) <= 1e-7 * abs(fd) + 1e-9, row
    # the input slot of the force law is not a parameter: its gradient is that of the input
    assert not params["drive"]["free"][2]


def test_runtime_recording_leaves_the_simulation_unchanged(oscillator):
    """The forward simulation of freedyn2_adjoint (recording every accepted step) gives the
    results of freedyn2_run to the last bit."""
    import subprocess
    from fdgen import adjoint, cli
    d, fdm, cost = oscillator
    opts = OSC_OPTIONS + ["--inputs", str(d / "u.csv")]
    subprocess.run([str(cli.find_runtime()), str(fdm), "-o", str(d / "run.csv"), *opts], check=True, capture_output=True)
    subprocess.run([str(adjoint.find_adjoint()), str(fdm), "--cost", str(cost), "--result", str(d / "adj.csv"),
                    "-o", str(d / "g2.json"), *opts], check=True, capture_output=True)
    a = np.loadtxt(d / "run.csv", delimiter=",", skiprows=1)
    b = np.loadtxt(d / "adj.csv", delimiter=",", skiprows=1)
    assert a.shape == b.shape
    np.testing.assert_allclose(a[:, 0], b[:, 0], rtol=1e-9)  # t: printed with 10 digits by freedyn2_run
    np.testing.assert_array_equal(a[:, 1:], b[:, 1:])
