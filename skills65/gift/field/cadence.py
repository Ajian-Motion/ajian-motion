"""Independent, phase-conditioned bicycle skill fields. Pure NumPy.
Commands use SI units except for cadence in revolutions/minute. There is
no animation file, timestamp table or label-to-clip mapping at inference.
"""
from __future__ import annotations
import numpy as np
from dataclasses import dataclass
from pathlib import Path
from functools import lru_cache
HERE=Path(__file__).resolve().parent
WEIGHTS=HERE/'weights'
TAU=2*np.pi
def unit(a):return a/np.maximum(np.linalg.norm(a,axis=-1,keepdims=True),1.e-8)
@dataclass(frozen=True)
class Contact:
    """Requested layout measured from the crank, in the calibration rig."""
    halfbar:float=.260
    height:float=.649
    reach:float=.449
    pelvis:float=.626
    setback:float=.12
@lru_cache(1)
def weights(task):
    if task!='handle':
        raise ValueError('expected hand calibration')
    with np.load(WEIGHTS/'handle.npz',allow_pickle=False) as g:
        return dict(g.items())
