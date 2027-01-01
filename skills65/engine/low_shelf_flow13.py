"""Evaluate the bend over the last approaching step and the departure.
The drawer and both hands keep their assignment and exact event times.
The carrying arm can come away before the standing posture has returned.
"""
from floorpull13 import *
from kin12 import *
def bend_shift(a,before,strength=.85,sit=.57,watch=.58,open_knee=.0):
    q=a.p;h=a.hz;t=a.t;z=a.zero
    low=1.-smoother(q.height,.352,.706)
    if low<=.001:return
    u=(t-a.c)*q.urgency;v=(t-a.grab)*q.urgency
    form=envelope_at(u,-1.12,-.58,(a.grab-a.c)*q.urgency+.536,(a.grab-a.c)*q.urgency+1.129)
    # Let the preparation borrow time from the last approaching stride,
    # and carry part of the rise into the first step away. Do not remap
    # shoe or prop times.
    early=smoother(u,-1.1,-.689)*(1.-smoother(u,-.568,-.054))
    late=smoother(v,.036,.433)*(1.-smoother(v,.617,1.048))
    shift=(.149*early-.123*late)*strength*low
    local=t+shift
    base=a.root.copy();old=a.r.copy()
    s=a.s;limit_z=smoother(.53-q.height,.009,.148)
    move=envelope_at(u,-.11,.349,(a.grab-a.c)*q.urgency+.173,(a.grab-a.c)*q.urgency+.678)
    # Reserve space for the drawer where it passes the knee. Use only
    # horizontal clearance on the low side, capped to avoid overreaching.
    nearest=1.-smoother(q.reach-q.slide,.14,.338)
    back=(.016+.054*nearest)*sit*limit_z
    dy=base[:,1]-before[:,1]
    next_y=np.interp(local,t,dy)
    a.root[:,1]+=next_y-dy
    a.root[:,2]-=back*move
    a.root[:,1]-=.19*back*move
    vx=mv(a.r[3],EZ)
    # Change the gross inclination while leaving axial turn with the
    # original controller, so the head can still lead around the corner.
    theta=a.lean
    turn=np.interp(local,t,theta)-theta
    turn+=.46*back*move
    for j,amp in ((1,.695),(2,1.014),(3,1.011),(6,1.011),(32,1.011),(4,.649),(5,.129)):
        a.r[j]=xyz(turn*amp,z,z)@a.r[j]
    if open_knee:
        # Let the legs face slightly out as the drawer reaches the knees,
        # then give back the yaw control when the first step starts.
        close=(.47+.53*nearest)*limit_z*open_knee
        free=close*envelope_at(u,-.371,.214,(a.grab-a.c)*q.urgency+.11,(a.grab-a.c)*q.urgency+.52)
        passback=close*envelope_at(v,-.244,.126,.325,.677)
        a.root-=EZ*(.046*passback)[:,None]
        for foot in a.feet:
            foot['pole']=foot['pole']+foot['s']*(.293*free+.163*passback)
    charge=legs_from_anchors(a.root,a.r,a.feet,a.hz,min_angle=.095,soft=.052,heading=a.h)
    a.root=combine(base,a.root,form)
    for j in (69,70,71,72,83,84,85,86):
        a.r[j]=blend(old[j],a.r[j],form)
    a.pay+=charge*form
    a.lean+=turn
    if watch:
        # The fruit moves along the guide before lift-off. Let the sight
        # line follow that moving position, then go with the walking turn.
        open_item=a.tray+(a.fruit-a.tray[-1])
        intent=combine(a.handle,open_item,smoother(u,-.113,.331))
        eye=estimate(a.root,a.r,5)+mv(a.r[5],V(.0,.017,.029))
        fwd=unit(intent-eye);curr=mv(a.r[5],EZ)
        gaze=align(curr,fwd)
        active=watch*np.power(low,.43)*envelope_at(u,-.603,-.109,(a.grab-a.c)*q.urgency-.129,(a.grab-a.c)*q.urgency+.265)
        # Relative to the existing orientation; protect the head at release.
        for j,w in ((4,.44),(5,.813)):
            a.r[j]=blend(a.r[j],soften(gaze@a.r[j],.079*h),active*w)
    a.cueShift=shift
def drawer_flow(q,law,model_gain=.88,aim_gain=1.,reach_span=.415,hand=1,advance=.85,sit=.57,watch=.58,open_knee=.0):
    q=Drawer(**q) if isinstance(q,dict)else q
    a=stage_pull(below_check(q));before=a.root.copy()
    drawer_body(a)
    lower(a,law,model_gain,aim_gain,reach_span)
    bend_shift(a,before,advance,sit,watch,open_knee)
    drawer_grip(a)
    if hand and q.height<.716:second_arm(a,hand)
    else:drawer_other(a)
    a.scene=outfit(a)
    x=fixq(from_world(a.root,a.r))
    if not np.isfinite(x).all():raise ValueError('non-finite shelf')
    return x,a
