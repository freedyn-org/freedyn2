"""Model files end in .fd2; .yaml and .yml of the release candidates are still read and edited."""

import shutil
from pathlib import Path

import pytest

import freedyn2
from fdgen import files, resources
from fdgen.view import source

EXAMPLES = resources.path("examples")


def test_examples_are_fd2_and_only_fd2(tmp_path):
    shipped = list(EXAMPLES.glob("*.yaml")) + list(EXAMPLES.glob("*.yml"))
    assert not shipped, "examples are .fd2 files"
    found = freedyn2.examples()
    assert found and all(p.suffix == ".fd2" for p in found.values())
    (tmp_path / "a.fd2").write_text("")
    (tmp_path / "ci.yaml").write_text("on: push\n")  # other YAML files are not models
    assert files.model_files(tmp_path) == [tmp_path / "a.fd2"]


@pytest.mark.parametrize("suffix", [".fd2", ".FD2", ".yaml", ".yml"])
def test_yaml_model_files_of_any_suffix(tmp_path, suffix):
    path = tmp_path / ("pendulum" + suffix)
    shutil.copyfile(EXAMPLES / "pendulum.fd2", path)
    assert files.is_model_file(path)
    m = freedyn2.load(path)
    assert not m.is_fds and "rod" in m.bodies
    assert m.with_parameters({"bodies.rod.mass": 2.0}).data  # values set: YAML models only
    assert source.read(path)["editable"]


def test_fds_is_not_a_yaml_model():
    assert not files.is_model_file(Path("car.fds"))
    assert ".fds" in files.MODEL_SUFFIXES


def test_convert_and_onshape_write_fd2(tmp_path):
    fds = next(EXAMPLES.glob("compare/pendulum.fds"))
    out = freedyn2.convert(fds, tmp_path)
    assert out == tmp_path / "pendulum.fd2" and freedyn2.load(out).bodies


def test_new_model_is_fd2(tmp_path):
    from fdgen.app import server

    assert server.new_model("my_model", tmp_path) == tmp_path / "my_model.fd2"
