"""Timed support in a reach, using the feet as the constraint, not the arm.
Separate the sagittal tilt response from the vertical hip displacement.
Do not time-warp a step, a hand grip, a turn, or a moving object.
"""
from low_shelf_flow13 import *
def distribute(a,hip=.047,thorax=.105,look=.057,prepare=.86):
    p=a.p;t=a.t;r=a.r;h=a.hz
    fac=1.-smoother(p.height,.549,.718)
    if fac<=0. or max(hip,thorax,look)<=.0:return
    u=(t-a.c)*p.urgency;w=(t-a.grab)*p.urgency
    # On the way in the upper body anticipates the final step. On the
    # way out keep the torso inclined until the lower body starts to rise.
    start=smoother(u,-1.116,-.657)*(1.-smoother(u,-.379,-.072))
    up=smoother(w,-.054,.257)*(1.-smoother(w,.502,1.071))
    unwind=smoother(w,-.047,.456)*(1.-smoother(w,.643,1.219))
    look_hold=smoother(w,-.103,.271)*(1.-smoother(w,.536,.917))
    # Skip the weight correction for the standing-to-standing case.
    factor=fac/p.urgency
    body=factor*(unwind-.781*prepare*start)
    keep=factor*(up-1.36*prepare*start)
    rate=factor*(look_hold-.473*prepare*start)
    previous=a.root.copy();initial=a.r.copy()
    floor=previous[:,1]
    # Sample a fractional time while keeping the start and end fixed.
    def delta(series,q):
        return smooth(np.interp(t+q,t,series)-series,.043*h)
    if hip:
        a.root[:,1]+=delta(floor,hip*keep)
    sh=.5*(estimate(previous,r,7)+estimate(previous,r,33))
    slope=unit(sh-previous)
    dy=atan_h(r[3]@EX)
    level=np.arctan2(mv(ry(-dy),slope)[:,2],slope[:,1])
    tilt=delta(level,-thorax*body)
    # A fraction of the torso rotation reaches the pelvis, and so the leg
    # roots. Arms are left to the handle solver.
    for j,k in ((1,.51),(2,1.),(3,1.19),(6,1.19),(32,1.19)):
        r[j]=ry(dy)@xyz(tilt*k,.0,.0)@ry(-dy)@r[j]
    for j,k in ((4,.54),(5,.0)):
        gaze=mv(r[j],EZ)
        turn=yaw(gaze)
        angle=np.arcsin(-gaze[:,1].clip(-1.,1.))
        wait=delta(angle,-rate*look)
        extra=.483*tilt*k+wait*(1.-k*.46)
        r[j]=ry(turn)@xyz(extra,.0,.0)@ry(-turn)@r[j]
    # Preserve the trajectory of the planted ankle.
    balance=legs_from_anchors(a.root,r,a.feet,h,min_angle=.095,soft=.052,heading=a.h)
    weight=smoother(u,-1.27,-1.)*(1.-smoother(w,.88,1.31))
    for j in (69,70,71,72,83,84,85,86):
        r[j]=blend(initial[j],r[j],weight)
    a.root=combine(previous,a.root,weight)
    a.pay+=balance*weight
    a.lean+=tilt
def flow_below(q,model=None,support=.885,clock=(.047,.105,.057,.86)):
    q=Drawer(**q)if isinstance(q,dict)else q
    a=stage_pull(below_check(q))
    before=a.root.copy()
    drawer_body(a)
    lower(a,model,support,1.,.416)
    bend_shift(a,before,.728,.54,.79,.62)
    if clock:distribute(a,*clock)
    drawer_grip(a)
    if q.height<.716:second_arm(a,1)
    else:drawer_other(a)
    a.scene=outfit(a)
    x=fixq(from_world(a.root,a.r))
    if not np.isfinite(x).all():raise ValueError('non-finite drawer pose')
    return x,a
