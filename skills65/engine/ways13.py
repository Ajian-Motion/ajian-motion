"""Parameter-only 12.4 locomotion family. No library, study database, or viewer input."""
from __future__ import annotations
import os
from pathlib import Path
import numpy as np
from functools import lru_cache
from kin12 import fixq
from corner13 import Corner,corner
from cut13 import Redirect
from sweep13 import Sweep
from direction13 import change_direction
from push_off13 import turn_exit,round_exit
from bank_lift13 import loaded_cut,loaded_arc
from roundstep13 import arc
from strike13 import Hold,steady_stop
from restart13 import relaunch
from course12 import course
from dataclasses import replace,asdict
@lru_cache(2)
def weights_at(root=None):
    model_dir=Path(root)if root is not None else Path(os.environ['AM12_MODELS'])
    def table(key):
        with np.load(model_dir/key,allow_pickle=False)as z:return dict(z)
    bend=tuple(table('M8/'+k+'.npz')for k in ('support','upper','lift'))
    return dict(bend=bend,cut=table('M9/transition.npz'),check=table('M10/restart.npz'))

def perform(mode,cfg,models=None):
    if models is None:models=weights_at()
    q=dict(cfg)
    if not isinstance(q.get('hz'),int)or not isinstance(q.get('seed'),int)or q['seed']<0:raise ValueError('Invalid clock or seed')
    if mode=='Turn':
        x,a=turn_exit(Redirect(**q),True,model=models['cut'])
        notes=a.events
    elif mode=='Arc':
        x,a=round_exit(Sweep(**q),True,models=models['bend'])
        notes=a.events
    elif mode=='Corner':
        x,a=corner(Corner(**q),True,models=models['bend'])
        notes=a.events
    elif mode=='Check':
        h=Hold(**q)
        x,a=steady_stop(h,True,model=models['check'])
        notes=[]
        for s in a.stops:
            if not(s.before and s.after):continue
            notes+=[['减速承重',s.before.tm],['站稳'if h.pause_type=='wait'else '换重心',s.at],['再出发',s.after.tm]]
        a.events=notes
    else:raise KeyError(mode)
    data=np.asarray(x,dtype=np.float64)
    if data.shape[1]!=207 or not np.isfinite(data).all():raise ArithmeticError('invalid AC02 frames')
    return data,a,[[str(label),float(t)]for label,t in notes]
