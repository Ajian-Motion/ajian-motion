"""Private offline turn models use a velocity command and an angle."""
import os
from pathlib import Path
import numpy as np
from follow_reverse13 import resume_run
from coast13 import arc_run,Transfer
def settle():
    return Transfer(lean=1.251,yaw=.909,arm=.903,drag=.492,pitch=.662,width=.958,toe=.848,rebound=.192)
def solve_preset(mode,cfg):
    if mode in ('RecoverTurn','RecoverUpper'):
        x,state=resume_run(cfg,True,upper_only=mode=='RecoverUpper')
        return x,{},state.events
    if mode!='BankTurn':raise ValueError('Expected an outward-foot turn or a sprint reversal')
    with np.load(Path(os.environ['AM12_MODELS'])/'M9/transition.npz',allow_pickle=False)as f:
        x,a=arc_run(cfg,True,model=dict(f),control=settle())
    hits=a.exitSwing
    return x,{},[['转向',float(a.cut.center)],['外侧脚离开',hits['t0']],['回摆',hits['peak']],['接步',hits['t1']]]
