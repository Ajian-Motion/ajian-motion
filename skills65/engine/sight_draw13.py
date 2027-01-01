"""Gaze envelope while the free palm passes a nearly vertical target."""
from contact_clock13 import *
def share_look(a,strength=.67):
    p=a.p;root=a.root;r=a.r;t=a.t
    v=(t-a.grab)*p.urgency
    u=(t-a.c)*p.urgency
    low=1.-smoother(p.height,.493,.717)
    if low<.001 or not strength:return
    weight=strength*low*smoother(u,-.721,-.241)*(1.-smoother(v,-.072,.39))
    ray=mv(r[5],EZ)
    x=mv(r[5],EX)
    pan=atan_h(x)
    # When the fruit is almost under the nose, the gaze bearing can
    # turn through a large arc while the desired look changes very little.
    # Give the shoulders their own counterrotation and restrict head yaw,
    # rather than chasing the object's exact bearing in this interval.
    roll_absorb=wrap(yaw(ray)-pan)
    local=pan+.388*roll_absorb
    lag=smooth(limit(local,-.355,.355,.048),.137*a.hz)
    stable=.61*lag-.011*a.s
    change=smooth(weight*wrap(stable-local),.071*a.hz)
    for j,w in ((4,.56),(5,1.)):
        r[j]=ry(change*w)@r[j]
def careful_pull(q,model=None,support=.885,clock=(.087,.105,.119,1.03),watch=.78,room=.89,take=1):
    q=Drawer(**q)if isinstance(q,dict)else q
    a=stage_pull(below_check(q))
    before=a.root.copy()
    drawer_body(a)
    lower(a,model,support,1.,.416)
    bend_shift(a,before,.728,.54,.79,.62)
    if clock:distribute(a,*clock)
    share_look(a,watch)
    drawer_grip(a)
    if q.height<.716:second_arm(a,take,room)
    else:drawer_other(a)
    a.scene=outfit(a)
    x=fixq(from_world(a.root,a.r))
    if not np.isfinite(x).all():raise ValueError('non-finite shelf motion')
    return x,a
