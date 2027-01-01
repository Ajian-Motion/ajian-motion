"""Support placement, wrist alignment and non-intersecting knee sweep for S8.
The clearance responds to estimated AC02 reach, not to a particular clip.
"""
from vault12 import *
def set_clearance(a):
    p=a.p
    if a.idx!=2 or p.exchange:return
    # Angle the free knee past the near corner. Locate the obstacle
    # under the raised leg rather than pressing the shin through it.
    edge=max(a.travel*.505,.631+.578*p.depth)
    edge=min(edge,.541*a.travel+.179)
    carry=max(.0,edge+.588+.365*p.depth-a.travel)
    a.z=edge
    a.travel+=carry
    a.l.root[:,2]+=carry
    for f in a.l.feet.values():f['ank'][:,2]+=carry

def seat_angle(a):
    if a.idx!=2 or a.p.exchange:return
    u=a.u
    w=smoother(u,.085,.308)*(1.-smoother(u,.45,.787))
    turn=.568+.092*ease(a.p.depth,.14,.324)+.033*ease(a.p.height,.721,.943)
    for j,alpha in [(83,turn),(69,-.122)]:
        rot=ry(alpha*w)
        for k in range(j,j+4):a.r[k]=rot@a.r[k]

def measure_shoulder(a):
    """Best approach of the shoulder over the full wall area. Direction
    and gap are computed from the same virtual edge as the arm constraint."""
    idx=a.idx;p=a.p
    x=[.272,.238,.185][idx]
    z=a.z+[-.004,.022,.025][idx]
    if p.exchange:z=a.z-.352*p.depth;x=.192
    delta=estimate(a.root,a.r,33)-V(x,p.height+.009,z)
    sample=np.where((a.u>=.155)&(a.u<.625))[0]
    score=length(delta)
    loc=sample[np.argmin(score[sample])]
    return float(score[loc]),float(a.u[loc]),delta[loc].copy()

def pressure_path(a,response=1.,share=.314):
    p=a.p;u=a.u;r=a.r;idx=a.idx
    v=a.catchV
    gap,at,delta=measure_shoulder(a)
    # Keep the support arm inside its useful extension. A small amount
    # of freedom remains for the elbow as the hip flies over the edge.
    ideal=[.372,.348,.384][idx]
    extra=max(.0,gap-ideal)
    high=.067 if idx==1 else .151
    reach=min(high,extra*response)
    on=min(.2,at-.13);off=max(.54,at+.103)
    transfer=smoother(u,-.211,on)*(1.-smoother(u,off,1.151))
    if p.exchange:transfer*=1.-.67*smoother(u,.398,.677)
    lower=reach*(1.-share)*transfer
    # The unilateral tilt makes part of the reach available without
    # taking height from the clearing knee. Keep head and free arm open.
    side=np.minimum(.158,share*reach/.271)*transfer
    if idx==1:side=side*.22
    pitch=side*(.331 if idx==0 else .238)
    for j,c,b in [(2,1.08,.75),(3,1.18,1.01),(6,.65,.53),(32,1.52,.94),(4,.52,.48),(5,.21,.24)]:
        r[j]=xyz(pitch*b,.0,-side*c)@r[j]
    # A single bell envelope spans the take-off and the release. End the
    # main adjustment before the ankle takes load.
    start=-.173 if idx!=2 else -.123
    end=(.328 if idx==2 else .407)
    move=reach*(1.-share)*smoother(u,start,end)*(1.-smoother(u,.53,1.053))
    relax=move+reach*(1.-share)*.23*smoother(u,-.18,.073)*(1.-smoother(u,.089,.38))
    a.root[:,1]-=relax
    a.payment=relax
    a.prior_reach=gap
    a.later_reach=measure_shoulder(a)[0]
