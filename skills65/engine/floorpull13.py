"""Low drawer reach. Keep the slide, outgoing foot trajectory and destination.
Lower and incline into the work before either wrist needs to close the gap.
"""
from drawer12 import *
from floor_hand13 import second_arm
from dataclasses import replace
from support_below13 import support_aim
from kin12 import *
from scipy.ndimage import maximum_filter1d
def below_check(q):
    # The original clearance rules remain in force for every other dimension.
    if not .315<=q.height<=1.106:raise ValueError('handle height outside current range')
    if q.height<.612:
        replace(q,height=.612).closed()
    else:q.closed()
    return q
def ease_cap(z,lo,hi,r=.012):
    return limit(z,lo,hi,r)
def low_target(a,learned):
    q=a.p;k=int(round(a.c*a.hz))
    l,r=(v['ank'][k]for v in a.feet)
    foot=(l+r)*.5;step=abs(l-r)
    offset=a.handle[k]-foot
    h0=float(np.interp(a.c-.571,a.t,a.root[:,1]))
    values=[q.height,offset[2],offset[0]*a.s,step[0],step[2],h0]
    return support_aim(*values,learned)
def lower(a,law=None,predict=1.,aim=1.,reach_span=.419):
    q=a.p;h=a.hz;t=a.t
    weight=float(1.-smoother(q.height,.482,.712))
    if not weight:return
    u=(t-a.c)*q.urgency;v=(t-a.grab)*q.urgency
    openbar=smoother(u,-.796,-.028)*(1.-smoother(v,.027,.673))
    reach=smoother(u,-.691,-.022)*(1.-smoother(v,.035,.676))
    # Separate the low task from a full kneel. A drawer front also travels
    # toward the knees, so an unconstrained one-hand pickup is a prior only.
    current=np.interp(a.c,t,a.lean)
    level=float(np.interp(a.c,t,a.root[:,1]))
    deficit=float(smoother(.612-q.height,-.016,.307))
    if predict>0.:
        hc,tilt,depth,height,leg,arm=low_target(a,law)
        bend=np.clip(tilt*RAD-current,.0,.549)
        crouch=np.clip(level-hc,-.025,.17)
    else:bend=crouch=.0
    # With a fixed drawer guide, keep a reserve of upper arm reach for the
    # free hand. Both shoulders follow the torso; the neck still aims down.
    work=reach*weight
    theta=predict*(.633+.157*deficit)*bend*work
    drop=predict*(.53*max(-.007,crouch)+.013*deficit)*work
    fall=-.008*work-.021*work*deficit
    original=a.r.copy();initial=a.root.copy()
    def orient(d):
        for j,w in ((1,.767),(2,1.014),(3,1.081),(6,1.064),(32,1.064),(4,.614),(5,.184)):
            a.r[j]=xyz(w*d,.0,.0)@original[j]
    orient(theta)
    root=initial+V(a.zero,-drop,fall)
    if aim:
        # A reach envelope on both hands contributes a smooth correction,
        # not an instantaneous waist snap at the request frame.
        enter=smoother(u,-.19,-.015)*(1.-smoother(v,.0,.129))
        approach=smoother(v,-.279,-.01)*(1.-smoother(v,.0,.109))
        for _ in range(3):
            problems=[]
            for side,target,radius,mask in ((a.s,a.handle,reach_span,enter),
                  (a.k,a.fruit,reach_span-.012,approach)):
                origin=estimate(root,a.r,wrist(side)-2)
                vec=origin-target
                extra=length(vec)-radius
                problems.append(np.maximum(extra,.0)*mask)
            need=np.maximum(*problems)
            n=maximum_filter1d(need,max(3,int(.31*h)),mode='nearest')
            peak=.65*smooth(n,.101*h)+.35*smooth(maximum_filter1d(n,max(3,int(.39*h))),.096*h)
            spend=np.minimum(peak*aim,.148)*openbar*min(1.,weight*1.57)
            theta+=np.minimum(spend*.769,.124)
            theta=np.minimum(theta,.506)
            orient(theta)
            root[:,1]-=.739*spend
            push=smoother(u,.0,.297)
            root[:,2]+=spend*(.156-.219*push)
    # Keep the lower body in the same support family, including through the exit.
    a.root=root
    fee=legs_from_anchors(a.root,a.r,a.feet,h,min_angle=.095,soft=.052,heading=a.h)
    used=smoother(u,-.997,-.675)*(1.-smoother(v,.64,.91))
    a.root=combine(initial,a.root,used)
    for j in (69,70,71,72,83,84,85,86):
        a.r[j]=blend(original[j],a.r[j],used)
    a.pay+=fee*used
    a.lean+=theta
    a.heave=drop
def low_drawer(q,law=None,predict=1.,aim=1.,reach_span=.419,hand=0):
    q=Drawer(**q) if isinstance(q,dict)else q
    a=stage_pull(below_check(q))
    drawer_body(a)
    lower(a,law,predict,aim,reach_span)
    drawer_grip(a)
    if hand and q.height<.716:second_arm(a,hand)
    else:drawer_other(a)
    a.scene=outfit(a)
    x=fixq(from_world(a.root,a.r))
    if not np.isfinite(x).all():raise ValueError('non-finite pose')
    return x,a
