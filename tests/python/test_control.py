"""Optimal control (fdgen.control, freedyn2.optimal_control): the regularization, the gradient with
respect to the control values against finite differences, and the overhead crane of Lauss et al.
(examples/overhead_crane.fd2): the load along a path in 3 s, the controls against the exact ones
of the inverse dynamics (the crane is flat: the load's path gives cart force and rope force)."""

import numpy as np
import pytest

from fdgen import control

TF = 3.0


def P(s):
    return 70 * s**9 - 315 * s**8 + 540 * s**7 - 420 * s**6 + 126 * s**5


def ddP(s):
    return (5040 * s**7 - 17640 * s**6 + 22680 * s**5 - 12600 * s**4 + 2520 * s**3) / TF**2


def test_regularization_gradient():
    rng = np.random.default_rng(3)
    t = np.cumsum(rng.uniform(0.1, 0.3, 9))
    U = rng.normal(size=(9, 2))
    R, G = control.regularization(t, U, [0.7, 0.0], [0.3, 1.1])
    eps = 1e-6
    for k in range(9):
        for i in range(2):
            V = U.copy()
            V[k, i] += eps
            Rp = control.regularization(t, V, [0.7, 0.0], [0.3, 1.1])[0]
            V[k, i] -= 2 * eps
            Rm = control.regularization(t, V, [0.7, 0.0], [0.3, 1.1])[0]
            assert abs(G[k, i] - (Rp - Rm) / (2 * eps)) < 1e-8
    # the integral of a piecewise linear u^2 is exact: u = t on [0, 1] gives 1/3
    R, _ = control.regularization(np.array([0.0, 0.5, 1.0]), np.array([[0.0], [0.5], [1.0]]), [2.0], [0.0])
    assert R == pytest.approx(1 / 3)


@pytest.fixture(scope="module")
def crane(tmp_path_factory):
    """The path of the load (Lauss et al., Eq. 57; z upwards) as accelerations, and the exact
    controls of the inverse dynamics at the grid points."""
    import freedyn2
    from fdgen import adjoint
    try:
        adjoint.find_adjoint()
    except FileNotFoundError:
        pytest.skip("freedyn2_adjoint not built")
    d = tmp_path_factory.mktemp("crane")
    t = np.linspace(0, TF, 601)
    s = t / TF
    x, z, ax, az = 5 * P(s), -(4 - 3 * P(s)), 5 * ddP(s), 3 * ddP(s)
    np.savetxt(d / "path.csv", np.c_[t, ax, az], delimiter=",", header="t,ax,az", comments="")
    m, mc, g = 100.0, 10.0, 9.81
    Tv = np.c_[m * ax, m * (az + g)]  # rope force on the load, towards the cart
    T = np.hypot(*Tv.T)
    cart = x - z * Tv[:, 0] / Tv[:, 1]
    F = mc * np.gradient(np.gradient(cart, t), t) + m * ax
    return freedyn2.example_path("overhead_crane"), d, t, F, T


def _cost(d):
    ref = str(d / "path.csv")
    return [("integral", "load.Rddot_x", 2.0, ref + ":ax"), ("integral", "load.Rddot_z", 2.0, ref + ":az"),
            ("final", "load.Rddot_x", 0.2, ref + ":ax"), ("final", "load.Rddot_z", 0.2, ref + ":az")]


def test_gradient_against_finite_differences(crane):
    path, d, *_ = crane
    oc = control.OptimalControl(path, {"F": {}, "T": {}}, _cost(d), np.linspace(0, TF, 31), effort=1e-6,
                                smoothness={"F": 1e-4}, workdir=d / "fd")
    U = oc.start + np.random.default_rng(5).normal(size=oc.start.shape) * 20
    J, G = oc.evaluate(U)
    for k, i in [(0, 1), (7, 0), (15, 1), (29, 0), (30, 1)]:
        eps = 1e-3
        V = U.copy()
        V[k, i] += eps
        Jp = oc.evaluate(V)[0]
        V[k, i] -= 2 * eps
        Jm = oc.evaluate(V)[0]
        fd = (Jp - Jm) / (2 * eps)
        assert abs(G[k, i] - fd) <= 1e-6 * abs(fd) + 1e-9, (k, i, G[k, i], fd)


def test_overhead_crane_finds_the_controls_of_the_path(crane):
    """From F = 0 and T = m g (the load at rest) to the controls that move the load along the
    path: the cost falls by five orders, and between the ends of the time interval the controls
    are those of the inverse dynamics, as far as controls linear over 0.1 s can be (1.5 % of the
    largest cart force, 0.4 % of the rope force)."""
    import freedyn2
    path, d, t, F, T = crane
    grid = np.linspace(0, TF, 31)
    r = freedyn2.optimal_control(path, {"F": {"scale": 100.0}, "T": {"scale": 100.0}}, cost=_cost(d), grid=grid,
                                 max_iter=150, workdir=d / "opt")
    assert r.cost < 1e-5 * r.start_cost
    assert r.start["T"][0] == pytest.approx(981.0)
    inner = slice(2, -2)
    Fe, Te = np.interp(grid, t, F), np.interp(grid, t, T)
    assert np.max(np.abs(r.controls["F"] - Fe)[inner]) < 0.015 * np.max(np.abs(Fe))
    assert np.max(np.abs(r.controls["T"] - Te)[inner]) < 0.004 * np.max(Te)
    data = np.loadtxt(r.inputs_file, delimiter=",", skiprows=1)
    np.testing.assert_allclose(data[:, 1], r.controls["F"])


def test_bounds_hold(crane):
    """An upper bound of the cart force below what the path needs: the control stays within it and
    reaches it (the path cannot be followed exactly then)."""
    import freedyn2
    path, d, *_ = crane
    r = freedyn2.optimal_control(path, {"F": {"upper": 300.0, "scale": 100.0}, "T": {"scale": 100.0}}, cost=_cost(d),
                                 points=31, max_iter=40, workdir=d / "bound")
    assert np.max(r.controls["F"]) <= 300.0
    assert np.max(r.controls["F"]) == pytest.approx(300.0)
    assert r.cost < 0.1 * r.start_cost
