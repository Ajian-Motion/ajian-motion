"""Keep the object and its local grasp coordinates on the same clock
as the character's bones. This matters even with identical finger angles,
because a cup's local axis varies slightly with forearm inclination.
"""
from kin12 import *
def coupled_frame(old,new,at,width):
    weight=smoother(new.t,at,at+width)
    past=new.t<=at
    index0={f.idx:f for f in old.trips}
    for after in new.trips:
        before=index0.get(after.idx)
        if before is None or before.command is None or after.command is None:continue
        if before.s!=after.s or before.item.kind!=after.item.kind:continue
        x=before.command;y=after.command
        for key in ('origin','axis','digits','spread'):
            p=getattr(x.shape,key);q=getattr(y.shape,key)
            count=(1,)*(q.ndim-1)
            v=p+(q-p)*weight.reshape((-1,)+count)
            if key=='axis':v=unit(v)
            v[past]=p[past]
            setattr(y.shape,key,v)
        for key in ('close','flex','hold','yaw','tip'):
            setattr(y,key,mix(getattr(x,key),getattr(y,key),weight))
