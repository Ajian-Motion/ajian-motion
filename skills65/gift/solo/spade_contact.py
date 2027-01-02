"""Resolve the global power-grip branch and the handle clearance.
Score candidates as *entire* strokes, preserving the same grip through time.
"""
from spade import *
from am import angle,rotvec
from reach12 import palm_directions
def lift_handle(err,weight):
    a=.009*np.logaddexp(.0,err/.009)
    return weight*.152*np.tanh(a/.152)
def clear_cadence(a,u,goal,direction):
    p=a.at(1);w=a.at(3)
    side=mv(ry(u.hip_yaw),EX)
    front=mv(ry(u.hip_yaw),EZ)
    # The handle generally stays to the actor's right. A soft preference
    # for a positive lateral offset prevents a jump between clearance sides.
    hint=unit(side*.864+front*.712)
    k=(p-w)
    h=length(k)
    g=u.fit.get('avoid',1.)
    tail=.0 if u.c.grip=='cross'else -.054
    start=goal+tail*direction
    axis=unit(w-p)
    d0=np.clip(dot(start-p,axis),.0,h)
    nearest=p+axis*d0[:,None]
    residual=start-nearest
    ray=unit(hint*.087+residual)
    # Project the first part of the handle against a capsule along the
    # trunk. Stay clear of the load-side thigh when withdrawing.
    dist=length(residual)
    need=.009*np.logaddexp(.0,(.145-dist)/.009)
    knee=a.at(84);upper=a.at(83)
    f=unit(knee-upper)
    thigh=upper+f*np.clip(dot(start-upper,f),.0,length(knee-upper))[:,None]
    res2=start-thigh
    arm=.009*np.logaddexp(.0,(u.fit.get('thigh',.103)-length(res2))/.009)
    action=unit(hint*.138+res2)
    vector=ray*need[:,None]+action*arm[:,None]
    if u.fit.get('radius',0.):
        guide=u.radial
        opening=dot(guide,residual)
        # The hand should stay in the half-space estimated from the
        # loading pattern. Correct side selection before distance.
        collision=1.-smoother(dist,.137,.211)
        reserve=lift_handle(.122-opening,u.fit.get('radius',.0))
        desired=guide*(reserve*collision)[:,None]
        vector=vector+.91*(desired-ray*need[:,None])
        # Preserve clearance on the thigh on the same side as the hand.
        direction=unit(action+.74*guide)
        vector+=(direction-action)*arm[:,None]
    return smooth(vector,.046*HZ)*g
def shoulder(a,u,r,rod):
    """Reach with the shoulder girdle before locking an elbow. The
    clavicle turns about its origin; the upper-arm length is unchanged.
    """
    cue=u.fit.get('extend',1.)
    c=u.c
    for j,target in ((6,r+rod*c.spacing),(32,r)):
        left=target-a.at(j+1)
        axis=unit(left)
        offset=mv(a.r[j],L[j+1])
        norm=length(offset)
        cos=dot(axis,unit(offset))
        sine=np.sqrt(np.maximum(.0001,1.-cos*cos))
        excess=.008*np.logaddexp(.0,(length(left)-u.fit.get('sleeve',.431))/.008)
        delta=np.minimum(.623,np.maximum(.0,excess/(norm*np.maximum(.55,sine))))
        delta=np.minimum(.91*np.arccos(cos.clip(-1.,1.)),delta)
        from am import expv
        swing=unit(cross(offset,axis))*delta[:,None]
        add=expv(smooth(swing,.092*HZ)*cue)
        a.r[j]=add@a.r[j]
def fit_hand(a,u,s,bar,guide,inward,point):
    name='铲柄前手' if s<0 else '铲柄后手'
    j=7 if s<0 else 33
    def solve(aim,normal):
        a.hold(s,point,on=1.,close=.961,kind='shaft',axis=bar,inward=normal,
              radius=.022,pole=aim,axis_mode='power',name=name)
    solve(guide,inward)
def grade(a,s,bar,prior):
    # Compare the actual angle after palm capping. Roll error at the
    # rear hand and high angular rates take priority over a small pose loss.
    j=7 if s<0 else 33
    contact=a.contacts[s]
    aim=mv(a.r[j+2],contact.local_rod)
    e=angle(aim,bar)/RAD
    cost=0.
    for i in [j,j+1,j+2]:
        v=tr(a.r[i-1])@a.r[i]
        d=rotvec(tr(v[:-1])@v[1:])/RAD
        cost=max(cost,float(np.max(length(d))))
    pose=angle(prior,a.at(j+1)-a.at(j))/RAD
    wrist=angle(a.at(j+2)-a.at(j+1),palm_directions(s,a.r[j+2])[0])/RAD
    roll=float(np.max(e))
    miss=1000.*float(np.max(length(a.at(j+2)+mv(a.r[j+2],contact.origin)-contact.goal)))
    value=pose.mean()*.096+cost*.34+max(.0,cost-4.2)*1.16+.21*roll+max(.0,roll-7.)*.73+.11*miss+.17*max(.0,wrist.max()-26.)
    return float(value),cost,roll,miss
def select_arm(a,u,s,bar,guide,inward,point):
    j=7 if s<0 else 33
    if (s<0 or u.c.grip=='cross')and not u.fit.get('try_all',False):
        fit_hand(a,u,s,bar,guide,inward,point)
        return
    saved=a.r.copy();old=a.contact_masks[s].copy()
    src=u.get('front_limb' if s<0 else 'back_limb')
    perpendicular=unit(cross(unit(point-a.at(j)),bar))
    options=[.0,2.4,-1.13]
    count=len(a.targets)
    best=None
    for i,bias in enumerate(options):
        a.r=saved.copy()
        a.targets=a.targets[:count]
        a.contact_masks[s]=old.copy()
        aim=unit(guide+perpendicular*bias)
        fit_hand(a,u,s,bar,aim,inward,point)
        score=grade(a,s,bar,src)
        if best is None or score[0]<best[0][0]:best=(score,i,a.r.copy(),a.contacts[s])
        if not i and score[1]<4.65 and score[2]<6.3 and score[3]<5.6:break
    score,i,a.r,contact=best
    a.targets=a.targets[:count]+[contact];a.contacts[s]=contact
    u.arm[s]['choice']=i
    u.arm[s]['cost']=score
