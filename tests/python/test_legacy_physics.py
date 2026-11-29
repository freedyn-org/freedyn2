"""Physical comparison: freedyn2 with its own defaults and legacy FreeDyn, each against an
independent reference (legacy/references: RK4 on Euler's equations for free bodies, on the
minimal-coordinate equations of motion for revolute joint chains).

freedyn2 may use other methods than the legacy kernel (Arnold-Bruls instead of the Negrut
HHT form); both must solve the same physics, and freedyn2 must be at least as accurate.
The comparison with legacy FreeDyn is skipped without its build (FREEDYN_LEGACY_BIN); freedyn2
against the reference runs wherever freedyn2_run is built (FREEDYN2_RUN).
"""

import os
import sys
from pathlib import Path

import numpy as np
import pytest

from conftest import ROOT

sys.path.insert(0, str(ROOT / "legacy"))
import compare  # noqa: E402
from fdgen.fds import load_fds  # noqa: E402

LEGACY = Path(os.environ.get("FREEDYN_LEGACY_BIN", ROOT / "build/legacy/build/FreeDyn"))
V2 = Path(os.environ.get("FREEDYN2_RUN", ROOT / "build/freedyn2_run"))
MODELS = sorted((ROOT / "examples" / "compare").glob("*.fds"))

# Relative omega error bound for freedyn2 (about 5x its measured discretization error, second
# order) and a sanity bound for legacy FreeDyn, whose Negrut form is first order with alpha < 0
# (measured omega 2.4e-3 ... 1.3e-1, A up to 0.34 for step_control: alpha = -0.2, 40 rad of
# fast rotation): both solve the same problem.
V2_TOL = {"free_body": 5e-6, "rotated_gui_defaults": 1e-4, "step_control": 2e-4, "dzhanibekov": 5e-5,
          "fast_rotor": 2e-2, "fast_rotor_modified": 2e-2, "pendulum": 5e-4, "double_pendulum": 1e-3,
          "forced_oscillator": 2e-5, "spring_chain": 1e-3, "torsion_disks": 5e-4, "spline_spring": 5e-5,
          "driven_base": 5e-5, "driven_rotor": 2e-4}
LEGACY_SANITY = 0.5
# Fast rotor without ModifyNewmark: the legacy kernel loses ~28 % of the spin in 1 s and the
# orientation is completely wrong (A error ~2): the saturation problem of Euler parameters with
# HHT damping. Shown in the comparison, not bounded.
LEGACY_SANITY_EXEMPT = {"fast_rotor"}

needs_legacy = pytest.mark.skipif(not (LEGACY.exists() and V2.exists()),
                                  reason="legacy FreeDyn build or freedyn2_run not available")


STORED = ROOT / "tests" / "data" / "references"


def stored_reference(model, t):
    """The reference of a comparison model at the times t, from tests/data/references (RK4 at
    small steps is slow in Python: 46 s for spring_chain); computed and stored again when the
    file is missing or its times differ (delete the file after changing a reference)."""
    path = STORED / f"{model['model']}.npz"
    if path.exists():
        d = np.load(path)
        if d["t"].shape == t.shape and np.array_equal(d["t"], t):
            n = len([k for k in d.files if k.startswith("w")])
            return [(d[f"w{i}"], d[f"A{i}"], d[f"R{i}"]) for i in range(n)]
    out = compare.reference(model, t)
    STORED.mkdir(parents=True, exist_ok=True)
    arrays = {"t": t}
    for i, (w, A, R) in enumerate(out):
        arrays.update({f"w{i}": w, f"A{i}": A, f"R{i}": R})
    np.savez_compressed(path, **arrays)
    return out


@pytest.mark.skipif(not V2.exists(), reason="freedyn2_run not built")
@pytest.mark.parametrize("model", MODELS, ids=lambda p: p.stem)
def test_physics_against_the_reference(model, tmp_path):
    """freedyn2 alone (no legacy build needed) within its bounds of the independent reference
    (stored: stored_reference)."""
    _, _, res = compare.run_v2(V2.resolve(), model.resolve(), tmp_path, 1, "v2")
    V = compare.reference_errors(model, {"v2": res}, ref=stored_reference)["v2"]
    assert V["omega_rel"] <= V2_TOL[model.stem], V
    m = load_fds(model)
    if m["joints"] or m["forces"]:
        assert V["R_rel"] <= V2_TOL[model.stem], V
    else:
        assert V["R_rel"] < 1e-12, V  # free flight: R exact


@needs_legacy
@pytest.mark.parametrize("model", MODELS, ids=lambda p: p.stem)
def test_same_physics_as_legacy(model):
    d = compare.main([str(model), "--level", "physics", "--legacy", str(LEGACY), "--v2", str(V2),
                      "--repeat", "1"])[0]
    L, V = d["legacy"], d["v2"]
    if model.stem not in LEGACY_SANITY_EXEMPT:
        assert L["omega_rel"] < LEGACY_SANITY and L["A"] < LEGACY_SANITY
    assert V["omega_rel"] <= V2_TOL[model.stem], V
    assert V["omega_rel"] <= L["omega_rel"] and V["A"] <= L["A"]
    m = load_fds(model)
    if m["joints"] or m["forces"]:
        # Positions carry the integration error. Pure translation (forced_oscillator): both forms
        # are second order for constant mass, equal up to a few percent.
        assert V["R_rel"] <= V2_TOL[model.stem] and V["R_rel"] <= 1.1 * L["R_rel"]
    else:
        assert V["R_rel"] < 1e-12 and L["R_rel"] < 1e-12  # free flight: R exact in both
