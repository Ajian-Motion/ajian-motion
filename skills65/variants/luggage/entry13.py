import os
from luggage13 import *
from case_plan13 import plan_case
from pathlib import Path
def optimize_case(c,profile=None,net=None):
 if net is None:
  with np.load(Path(os.environ['AM12_MODELS'])/'Grip23/stance.npz',allow_pickle=False)as f:net=dict(f)
 a,d=prepare_case(c,profile);p=a.p;a.stance_net=net
 plan_case(a,p.side,(a.t0,a.t1),a.grips,p.fill,.5*c.width)
 y=desired(a,d,1.)
 draft=copy.copy(a);draft.root=a.root.copy();draft.r=a.r.copy();draft.feet=[w.copy()for w in a.feet]
 trial=contact19(draft,y)
 error=settle(draft,p.side,(a.t0,a.t1),trial,c.weight)
 a.root+=mv(a.R,error)
 return dress_case(a,contact19(a,y),c)
def solve_preset(mode,cfg):
 if mode!='LuggageSupport':raise ValueError(mode)
 x,a=optimize_case(Luggage(**cfg));return x,object_tracks(a.scene,a.hz,len(x)),a.events
