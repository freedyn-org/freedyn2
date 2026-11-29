"""FMUs of freedyn2 models (fdgen.fmu, runtime/fmu): FMI 2.0 and 3.0 co-simulation, checked with
FMPy (validation of the modelDescription.xml, simulation) against the runtime itself."""

import csv
import shutil
import subprocess
from pathlib import Path

import numpy as np
import pytest

fmpy = pytest.importorskip("fmpy")
from fmpy.validation import validate_fmu  # noqa: E402

from fdgen import cli, fmu  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]


@pytest.fixture(scope="module")
def tools():
    try:
        return cli.find_runtime(), fmu.find_library()
    except FileNotFoundError as e:
        pytest.skip(str(e))


def run(tools, tmp_path, model, *options):
    """Results of freedyn2_run (Eigen's SparseLU, as in the FMU) by channel."""
    work = tmp_path / "run"
    work.mkdir(exist_ok=True)
    fdm, _, _ = cli.build(ROOT / "examples" / f"{model}.yaml", work)
    out = work / f"{model}.csv"
    subprocess.run([str(tools[0]), str(fdm), "-o", str(out), "--linear-solver", "sparselu", *options], check=True,
                   capture_output=True)
    rows = list(csv.DictReader(open(out)))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}


@pytest.mark.parametrize("fmi", ["2", "3"])
def test_fmu_is_the_model(tools, tmp_path, fmi):
    """input_oscillator (a model plugin, runtime inputs, a driver): the FMU passes FMPy's
    validation, and with constant inputs its outputs at the communication points are those of
    freedyn2_run (the same steps: to round-off)."""
    path, v = fmu.export(ROOT / "examples" / "input_oscillator.yaml", tmp_path / "osc.fmu", fmi)
    assert validate_fmu(str(path)) == []
    assert v["inputs"] == ["F", "z_set"] and "mass.R_z" in v["outputs"]
    md = fmpy.read_model_description(str(path))
    assert md.fmiVersion == f"{fmi}.0" and md.coSimulation.modelIdentifier == "input_oscillator"
    names = ["mass.R_z", "force.value", "position.lambda"]
    r = fmpy.simulate_fmu(str(path), stop_time=3.0, output_interval=0.01, start_values={"F": 1.5, "z_set": 0.02},
                          output=names)
    ref = run(tools, tmp_path, "input_oscillator", "--input", "F=1.5", "--input", "z_set=0.02")
    np.testing.assert_allclose(r["time"], ref["t"], atol=1e-12)
    for n in names:
        np.testing.assert_allclose(r[n], ref[n], rtol=1e-9, atol=1e-12 * np.abs(ref[n]).max())


def test_inputs_drive_the_fmu(tmp_path, tools):
    """An input signal from the master: the force F steps from 0 to 1.5 N at t = 1 s; the mass
    (k = 200 N/m, lightly damped) settles at F / k."""
    path, _ = fmu.export(ROOT / "examples" / "input_oscillator.yaml", tmp_path / "osc.fmu", "3")
    signal = np.array([(0.0, 0.0), (1.0, 0.0), (1.0, 1.5), (12.0, 1.5)], dtype=[("time", float), ("F", float)])
    r = fmpy.simulate_fmu(str(path), stop_time=12.0, output_interval=0.01, input=signal, output=["mass.R_z"])
    z, t = r["mass.R_z"], r["time"]
    assert np.abs(z[t <= 1.0]).max() < 1e-12
    assert z[-1] == pytest.approx(1.5 / 200.0, rel=1e-3)


def _slave(path):
    """FMI 2.0 slave of an FMU, initialized at t = 0 with the default inputs, and its value references."""
    from fmpy.fmi2 import FMU2Slave

    md = fmpy.read_model_description(str(path))
    s = FMU2Slave(guid=md.guid, unzipDirectory=fmpy.extract(str(path)), modelIdentifier=md.coSimulation.modelIdentifier)
    s.instantiate()
    s.setupExperiment(startTime=0.0)
    s.enterInitializationMode()
    s.exitInitializationMode()
    return s, {v.name: v.valueReference for v in md.modelVariables}


def test_input_changed_between_steps_restarts(tmp_path, tools):
    """Inputs the master changes between two communication steps restart the integrator there
    (consistent accelerations for the new input): an input set only after the initialization
    gives the results of a run that had it from the start, and a zero-order-hold input signal
    is followed to second order in the model's step (it was first order: the step after each
    change started from the accelerations of the old input)."""
    path, _ = fmu.export(ROOT / "examples" / "input_oscillator.yaml", tmp_path / "osc.fmu", "2")
    s, vr = _slave(path)
    z = []
    for i in range(300):
        s.setReal([vr["F"]], [1.5])
        s.doStep(i * 0.01, 0.01)
        z.append(s.getReal([vr["mass.R_z"]])[0])
    s.terminate()
    s.freeInstance()
    ref = run(tools, tmp_path, "input_oscillator", "--input", "F=1.5")
    np.testing.assert_allclose(z, ref["mass.R_z"][1:], rtol=1e-9, atol=1e-12 * np.abs(ref["mass.R_z"]).max())

    # m z'' + d z' + k z = F (m 2, d 4, k 200), F held over each communication step H: exact
    H = 0.01
    F = 10 * np.sin(2 * np.pi * 1.7 * H * np.arange(200))
    A = np.array([[0, 1, 0], [-100.0, -2.0, 0.5], [0, 0, 0]])
    w, V = np.linalg.eig(A * H)  # distinct eigenvalues: exp(A H) = V exp(w) V^-1
    E = (V @ np.diag(np.exp(w)) @ np.linalg.inv(V)).real
    x, exact = np.zeros(2), []
    for f in F:
        x = E[:2, :2] @ x + E[:2, 2] * f
        exact.append(x[0])
    s, vr = _slave(path)
    z = []
    for i, f in enumerate(F):
        s.setReal([vr["F"]], [f])
        s.doStep(i * H, H)
        z.append(s.getReal([vr["mass.R_z"]])[0])
    s.terminate()
    s.freeInstance()
    # the model's step 1e-3: 1.6e-4 relative (5.4e-3 without the restart)
    assert np.abs(np.array(z) - exact).max() < 3e-4 * np.abs(exact).max()


@pytest.mark.parametrize("fmi", ["2", "3"])
def test_reset(tmp_path, tools, fmi):
    """fmi2Reset / fmi3Reset: back to the state after the instantiation (inputs at their start
    values, time 0); a second run after the reset is that of a new instance."""
    from fmpy.fmi2 import FMU2Slave
    from fmpy.fmi3 import FMU3Slave

    path, _ = fmu.export(ROOT / "examples" / "input_oscillator.yaml", tmp_path / "osc.fmu", fmi)
    md = fmpy.read_model_description(str(path))
    vr = {v.name: v.valueReference for v in md.modelVariables}
    unzipped = fmpy.extract(str(path))
    s = None  # a new FMPy slave per instance: freeInstance unloads its library
    if fmi == "2":
        new = lambda: FMU2Slave(guid=md.guid, unzipDirectory=unzipped, modelIdentifier=md.coSimulation.modelIdentifier)
        get, put = (lambda n: s.getReal([vr[n]])[0]), (lambda n, x: s.setReal([vr[n]], [x]))

        def start(t0):
            s.setupExperiment(startTime=t0)
            s.enterInitializationMode()
            s.exitInitializationMode()
    else:
        new = lambda: FMU3Slave(guid=md.instantiationToken, unzipDirectory=unzipped,
                                modelIdentifier=md.coSimulation.modelIdentifier)
        get, put = (lambda n: s.getFloat64([vr[n]])[0]), (lambda n, x: s.setFloat64([vr[n]], [x]))

        def start(t0):
            s.enterInitializationMode(startTime=t0)
            s.exitInitializationMode()

    def simulate(F, t0):
        start(t0)
        put("F", F)
        z = []
        for i in range(100):
            s.doStep(t0 + i * 0.01, 0.01)
            z.append(get("mass.R_z"))
        return z

    s = new()
    s.instantiate()
    fresh = simulate(-3.0, 0.0)
    s.terminate()
    s.freeInstance()

    s = new()
    s.instantiate()
    first = simulate(5.0, 2.0)
    s.terminate()
    s.reset()
    assert get("F") == 0.0  # the start value again
    assert simulate(-3.0, 0.0) == fresh
    assert first != fresh
    s.terminate()
    s.freeInstance()


def test_contact_fmu(tmp_path, tools):
    """bouncing_ball: events within the communication steps. After an event the FMU goes on with
    full steps from it (freedyn2_run with the rest of its grid step), so the steps differ; both
    are as close to a run at a ten times smaller step."""
    path, _ = fmu.export(ROOT / "examples" / "bouncing_ball.yaml", tmp_path / "ball.fmu", "2")
    z = fmpy.simulate_fmu(str(path), stop_time=1.0, output_interval=1e-3, output=["ball.R_z"])["ball.R_z"]
    run_z = run(tools, tmp_path, "bouncing_ball", "--end-time", "1")["ball.R_z"]
    fine_z = run(tools, tmp_path, "bouncing_ball", "--end-time", "1", "--step", "1e-5")["ball.R_z"]
    assert np.abs(z - fine_z).max() <= np.abs(run_z - fine_z).max()
    assert z.min() > 0.04  # it bounces, it does not fall through the floor


def test_road_file_in_the_fmu(tmp_path, tools):
    """car_on_crg: the OpenCRG road file goes into the resources of the FMU and is found there."""
    path, _ = fmu.export(ROOT / "examples" / "car_on_crg.yaml", tmp_path / "car.fmu", "3")
    names = ["chassis.R_z", "chassis.Rdot_x"]
    r = fmpy.simulate_fmu(str(path), stop_time=0.3, output_interval=0.02, output=names)
    ref = run(tools, tmp_path, "car_on_crg", "--end-time", "0.3")
    for n in names:
        np.testing.assert_allclose(r[n], ref[n][::2], rtol=1e-7, atol=1e-9)  # the run writes every 0.01 s


def test_errors_of_the_fmu(tmp_path, tools):
    """A step from another time than the slave is at (no rollback) is an error, logged."""
    from fmpy.fmi3 import FMU3Slave

    path, _ = fmu.export(ROOT / "examples" / "pendulum.yaml", tmp_path / "p.fmu", "3")
    md = fmpy.read_model_description(str(path))
    unzipped = fmpy.extract(str(path), unzipdir=str(tmp_path / "unzipped"))
    messages = []
    slave = FMU3Slave(guid=md.guid, unzipDirectory=unzipped, modelIdentifier=md.coSimulation.modelIdentifier,
                      instanceName="p")
    slave.instantiate(logMessage=lambda *a: messages.append(a))
    slave.enterInitializationMode()
    slave.exitInitializationMode()
    slave.doStep(0.0, 0.01)
    with pytest.raises(Exception):
        slave.doStep(0.5, 0.01)
    assert any(b"no rollback" in (m[-1] if isinstance(m[-1], bytes) else str(m[-1]).encode()) for m in messages)
    slave.terminate()
    slave.freeInstance()
    shutil.rmtree(unzipped, ignore_errors=True)
