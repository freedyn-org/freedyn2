"""File names of model files: .fd2 (YAML), earlier .yaml or .yml, the legacy .fds."""

from pathlib import Path

MODEL_SUFFIX = ".fd2"                               # a model file: YAML, written as <name>.fd2
EDITABLE_SUFFIXES = (MODEL_SUFFIX, ".yaml", ".yml")  # read as model files (.yaml, .yml: before 0.1.0)
MODEL_SUFFIXES = EDITABLE_SUFFIXES + (".fds",)      # what freedyn2 opens (.fds: legacy FreeDyn)


def is_model_file(path):
    """A model file in YAML (.fd2, or .yaml or .yml of earlier versions), not a legacy .fds."""
    return Path(path).suffix.lower() in EDITABLE_SUFFIXES


def model_files(base):
    """The model files below base (.fd2), sorted."""
    return sorted(Path(base).rglob("*" + MODEL_SUFFIX))
