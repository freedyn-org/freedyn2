import copy

import pytest

from conftest import ROOT
from fdgen.model import ModelError, load_yaml, validate, write_fdm

EXAMPLES = sorted((ROOT / "examples").glob("*.yaml"))


@pytest.fixture
def base():
    return load_yaml(ROOT / "examples" / "free_body.yaml")


@pytest.mark.parametrize("path", EXAMPLES, ids=lambda p: p.name)
def test_examples_validate(path):
    validate(load_yaml(path), path.parent)


def test_defaults_filled(base):
    del base["bodies"]["body1"]["orientation"], base["solver"]["alpha"]
    m = validate(base)
    assert m["bodies"]["body1"]["orientation"] == [1.0, 0.0, 0.0, 0.0]
    assert m["solver"]["alpha"] == -0.1


@pytest.mark.parametrize(
    "mutate",
    [
        lambda m: m["bodies"]["body1"].pop("mass"),
        lambda m: m["bodies"]["body1"].update(mass=-1.0),
        lambda m: m["bodies"]["body1"].update(inertia=[0.1, 0.2]),
        lambda m: m["bodies"]["body1"].update(colour="red"),
        lambda m: m["solver"].update(alpha=-0.5),
        lambda m: m["solver"].update(type="RK4"),
        lambda m: m["solver"].update(output_step=1.5e-3),
        lambda m: m.update(joints={"j": {"type": "revolute", "body1": "nobody"}}),
        lambda m: m.update(joints={"j": {"type": "revolute", "body1": "ground", "body2": "body1"}}),
        lambda m: m.update(joints={"j": {"type": "generic", "body1": "body1"}}),
        lambda m: m.update(joints={"j": {"type": "hinge", "body1": "body1"}}),
        lambda m: m["bodies"]["body1"].update(orientation=[0, 0, 0, 0]),
    ],
)
def test_invalid_rejected(base, mutate):
    m = copy.deepcopy(base)
    mutate(m)
    with pytest.raises(ModelError):
        validate(m)


def test_orientation_normalized(base):
    base["bodies"]["body1"]["orientation"] = [2.0, 0.0, 0.0, 0.0]
    with pytest.warns(UserWarning):
        m = validate(base)
    assert m["bodies"]["body1"]["orientation"] == [1.0, 0.0, 0.0, 0.0]


def test_fdm_file(base, tmp_path):
    write_fdm(validate(base), tmp_path / "m.fdm")
    lines = (tmp_path / "m.fdm").read_text().splitlines()
    assert lines[0] == "freedyn2_model 1"
    assert "coords 0 1 2 3 4 5 6" in lines and "dofs 0 1 2 3 4 5" in lines and "cons " in lines
    assert "u 0.1 0.0 0.0 0.5 2.0 0.1" in lines


@pytest.mark.parametrize(
    "mutate, message",
    [
        # sections and entries of the wrong type, before the schema (ids, short forms, points)
        (lambda m: m.update(bodies="abc"), "schema"),
        (lambda m: m.update(ground="abc"), "schema"),
        (lambda m: m["bodies"]["body1"].update(shapes="abc"), "schema"),
        (lambda m: m["bodies"]["body1"].update(shapes=[[]]), "schema"),
        (lambda m: m.update(points={"p": [[1], 2, 3]}, joints={"j": {"type": "spherical", "body1": "body1",
                                                                       "location": "p"}}), "not a point"),
        # a name where a point or a frame is expected, in a model without points
        (lambda m: m["bodies"]["body1"].update(position="abc"), "unknown point 'abc'"),
        (lambda m: m["bodies"]["body1"].update(orientation="abc"), "unknown frame 'abc'"),
        # NaN and infinity: every comparison with NaN is false, the schema's bounds miss them
        (lambda m: m["solver"].update(step=float("nan")), "not a finite number"),
        (lambda m: m["solver"].update(end_time=float("inf")), "not a finite number"),
        (lambda m: m["bodies"]["body1"].update(mass=float("nan")), "not a finite number"),
        (lambda m: m["bodies"]["body1"].update(position=[0, float("inf"), 0]), "not a finite number"),
        # a string where a bushing has numbers; a division by zero in a formula
        (lambda m: m.update(forces={"b": {"type": "bushing", "body1": "body1", "stiffness": "abc",
                                                 "rot_stiffness": 1.0}}),
         "number or 3 numbers"),
        (lambda m: m.update(parameters={"k": 0.0, "z0": "=1 / k"}), "division by zero"),
    ],
)
def test_malformed_models_are_model_errors(base, tmp_path, mutate, message):
    """Models a fuzzer made of the examples (wrong types, NaN, unknown names): a ModelError that
    says what is wrong, not an AttributeError or a run on NaN."""
    import yaml
    from fdgen import cli

    m = copy.deepcopy(base)
    mutate(m)
    path = tmp_path / "m.yaml"
    path.write_text(yaml.safe_dump(m))
    with pytest.raises(ModelError, match=message):
        cli.build(path, tmp_path)  # as freedyn2 run: validation and the elements
