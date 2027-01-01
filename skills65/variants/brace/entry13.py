from entry_pail13 import *
from support_load13 import hinge,settle
def supported(cfg,model=None):
 cfg=dict(cfg);gain=cfg.pop('balance',1.)
 p=Pail(**cfg).check()
 a=layout(p);d=predict(p,model)
 one_side(a,d,gain)
 hinge(a,p.side,(a.t0,a.t1),a.grips,p.fill,p.radius)
 y=desired(a,d,gain)
 # Settle once against the predicted limb locations, restore the unsolved arm
 # and resolve against the same world handle, keeping foot anchors intact.
 import copy
 draft=copy.copy(a)
 draft.root=a.root.copy();draft.r=a.r.copy();draft.feet=[f.copy()for f in a.feet]
 probe=contact19(draft,y)
 correction=settle(draft,p.side,(a.t0,a.t1),probe,.023+.177*p.fill)
 a.root+=mv(a.R,correction)
 a.balance_offset=correction
 grip=contact19(a,y)
 arc,surface=dynamics(a,grip)
 a.arc=arc
 return assemble(a,grip,arc,surface)
def solve_preset(mode,cfg):
 if mode!='PailSupport':raise ValueError(mode)
 x,a=supported(cfg)
 return x,object_tracks(a.scene,a.hz,len(x)),a.events