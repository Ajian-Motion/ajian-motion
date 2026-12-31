"""Load the numerical parameters distributed with the standalone generator."""

from functools import lru_cache
from pathlib import Path

import numpy as np

MODEL = Path(__file__).resolve().parents[2] / "model/stride-v1.npz"


@lru_cache(maxsize=1)
def _groups():
    if not MODEL.is_file():
        raise FileNotFoundError("Missing model/stride-v1.npz. Extract the entire Ajian Motion kit.")
    groups = {}
    with np.load(MODEL, allow_pickle=False) as archive:
        for name in archive.files:
            group, field = name.split("/", 1)
            value = archive[name]
            value.flags.writeable = False
            groups.setdefault(group, {})[field] = value
    return groups


def group(name):
    """Get a named group of weights. No data files other than the bundled model are read."""
    return _groups()[name]
