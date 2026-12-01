"""Parameter identification (fdgen.identify, freedyn2.identify / gradient): the optimizer, the
gradient with respect to numbers of the model file against finite differences (through formulas,
a plugin force law, the position of a body), and the fit of the quarter car to measurements made
with known values."""

import subprocess

import numpy as np
import pytest

from fdgen import identify


def rosenbrock(x):
    a, b = x
    return (1 - a) ** 2 + 100 * (b - a * a) ** 2, np.array([-2 * (1 - a) - 400 * a * (b - a * a), 200 * (b - a * a)])


def test_minimize_rosenbrock():
    r = identify.minimize(rosenbrock, [-1.2, 1.0], [-np.inf] * 2, [np.inf] * 2, max_iter=200, gtol=1e-10)
    assert r["converged"], r["message"]
    np.testing.assert_allclose(r["x"], [1, 1], atol=1e-6)


def test_minimize_stops_at_a_bound():
    r = identify.minimize(rosenbrock, [0.0, 0.0], [-np.inf, -np.inf], [0.5, np.inf], max_iter=200, gtol=1e-10)
    assert r["converged"], r["message"]
    np.testing.assert_allclose(r["x"], [0.5, 0.25], atol=1e-6)  # the minimum along a = 0.5


def test_failed_evaluation_is_a_too_long_step():
    def f(x):
        if x[0] > 2.0:
            raise RuntimeError("simulation failed")
        return (x[0] - 1.9) ** 2, np.array([2 * (x[0] - 1.9)])
    r = identify.minimize(f, [0.0], [-np.inf], [np.inf], max_iter=100, gtol=1e-12)
    assert abs(r["x"][0] - 1.9) < 1e-6


# --- with the runtime ------------------------------------------------------------------------------

@pytest.fixture(scope="module")
def quarter_car(tmp_path_factory):
    """The quarter car (examples/quarter_car.yaml, 1.5 s) and measurements of it made with
    k_spring = 30000, c_damper = 1500, written at every step (no interpolation error)."""
    import freedyn2
    from fdgen import adjoint, cli
    try:
        adjoint.find_adjoint()
    except FileNotFoundError:
        pytest.skip("freedyn2_adjoint not built")
    d = tmp_path_factory.mktemp("quarter_car")
    path = freedyn2.example_path("quarter_car")
    truth = freedyn2.load(path, params={"k_spring": 30000.0, "c_damper": 1500.0})
    fdm = truth.build(d / "truth")
    subprocess.run([str(cli.find_runtime()), str(fdm), "-o", str(d / "truth.csv"), "--end-time", "1.5",
                    "--output-step", "0.001"], check=True, capture_output=True)
    header = (d / "truth.csv").read_text().splitlines()[0].split(",")
    data = np.loadtxt(d / "truth.csv", delimiter=",", skiprows=1)
    cols = [header.index("body.R_z"), header.index("wheel.R_z")]
    np.savetxt(d / "measured.csv", np.c_[data[:, 0], data[:, cols]], delimiter=",", header="t,z_body,z_wheel",
               comments="")
    measurements = {"body.R_z": f"{d / 'measured.csv'}:z_body", "wheel.R_z": f"{d / 'measured.csv'}:z_wheel"}
    return path, measurements, d


def test_gradient_of_model_numbers_against_finite_differences(quarter_car):
    """d cost/d value through the build: a parameter in formulas of a body, a library force and a
    plugin force law (m_body), one of a plugin law only (k_tire), the position of a body."""
    import freedyn2
    path, measurements, d = quarter_car
    names = ["m_body", "k_tire", "bodies.body.position.2"]
    J, g = freedyn2.gradient(path, names, measurements, weight=1e4, end_time=1.5, workdir=d / "g")
    base = freedyn2.load(path)
    for name in names:
        v = base.data["parameters"][name] if "." not in name else 0.65
        eps = 1e-6 * max(1.0, abs(v))
        Jp, _ = freedyn2.gradient(base.with_parameters({name: v + eps}), names[:1], measurements, weight=1e4,
                                  end_time=1.5, workdir=d / "p")
        Jm, _ = freedyn2.gradient(base.with_parameters({name: v - eps}), names[:1], measurements, weight=1e4,
                                  end_time=1.5, workdir=d / "m")
        fd = (Jp - Jm) / (2 * eps)
        assert abs(g[name] - fd) <= 1e-5 * abs(fd) + 1e-12, (name, g[name], fd)


def test_identify_finds_the_values_of_the_measurement(quarter_car):
    import freedyn2
    path, measurements, d = quarter_car
    fit = freedyn2.identify(path, {"k_spring": (1000, None), "c_damper": (10, None)}, measurements, weight=1e4,
                            end_time=1.5, workdir=d / "fit")
    assert fit.converged, fit.message
    assert fit.start == {"k_spring": 25000.0, "c_damper": 1800.0}
    assert abs(fit.values["k_spring"] / 30000 - 1) < 1e-5
    assert abs(fit.values["c_damper"] / 1500 - 1) < 1e-5
    assert fit.cost < 1e-9 * fit.start_cost
    assert fit.evaluations < 30
    assert fit.model.parameters["k_spring"] == pytest.approx(fit.values["k_spring"])
