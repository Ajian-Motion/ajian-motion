"""I9 | Full-body delivery. The carrier approaches with the legs, turns
while leaving the pickup, and uses the last walking step to place.
"""
from haul_steps13 import *
def with_legs(a,q):
    # In I9 a turn can go beyond a right angle. The knee twist should
    # respond to the angle *relative to the body*, including after a U-turn.
    feet=[dict(f,pole=wrap(f['pole']-a.h))for f in a.feet]
    cost=legs_from_anchors(q,a.r,feet,a.hz,.16,.073,heading=a.h)
    a.root=q
    return cost
def moving_support(a):
    if not a.walking:
        supports(a)
        return
    # Use the continuous unencumbered foot clock. The load layer is
    # conditioned on stance; no separate walking clip is inserted.
    post=clone_state(a)
    post.pick=False;post.put=False
    supports(post)
    for field in ['r','step','adj','baseq','lean','spin','bob','low','high','settle','offer','weight','press']:
        setattr(a,field,getattr(post,field))
    body=post.baseq.copy()
    h=a.h;t=a.t;z=a.zero
    for station in a.stations:
        b=station;u=b.u;load=a.load
        # As the parcel comes in, the sternum can begin to turn before
        # the second foot comes through. Vertical recovery lasts longer
        # on a low pickup so momentum is not cut at the start of the walk.
        fade=smoother(u,.342+.067*b.low,.789+.096*b.low)
        rotate=smoother(u,.193,.593)
        stay=(1.-fade)*b.active
        ready=1.-smoother(u,.108,.623+.067*b.low)
        travel=b.root.copy()
        travel[:,[0,2]]*=ready[:,None]
        travel[:,1]*=1.-smoother(u,.409,.896)
        body+=travel
        a.low+=b.low*stay;a.high+=b.high*stay
        lean=b.bend
        hip=limit(.846*lean-.073,-.274,1.281)
        # Absorb the change of support in the pelvis, then across the
        # spine. Rotate the chest toward the exit earlier than a rigid box.
        bearing=b.face+wrap(h-b.face)*rotate
        yaw0=b.az*(1.-fade)
        twist=b.yaw+.685*rotate*(a.turnRibs-a.turnHip)
        pivot=-.038*b.side
        hand=-.069*b.side
        side=.031*b.side
        rot=spine(bearing,lean,hip,yaw0,twist,pivot,hand,side,arch=.145*lean)
        rot[2]=ry(bearing+.52*yaw0+.48*twist)@xyz(lean+(lean-hip)*.57-.081,0.,-side-.5*pivot)
        rot[3]=ry(bearing+twist)@xyz(lean+.045+.093*ease(lean,.11,1.06),0.,hand)
        for j,s in ((6,-1),(32,1)):
            rot[j]=rot[3]@xyz(z,-s*(.216+.079*b.high),s*(.183*b.high-.041*b.low+.056*load*a.press))
        for j in (1,2,3,6,32):a.r[j]=blend(a.r[j],rot[j],stay)
        a.lean=mix(a.lean,lean,stay)
        a.spin=mix(a.spin,twist,stay)
        a.adj=a.adj+(1.-a.adj)*stay
    a.baseq=body
    a.cost=with_legs(a,body.copy())
def load_path(a):
    if not a.walking:
        box_path(a)
        return
    # Reuse the moving equilibrium and load drift. The two sides of the
    # transfer use an independent short path in the station frame.
    p=a.p;z=a.zero
    held=clone_state(a);held.stations=[]
    box_path(held)
    center=held.itemCenter.copy();rotation=held.itemRotation.copy()
    for b in a.stations:
        u=b.u;f=b.f;low=b.low;high=b.high
        phi=1.-smoother(u,.293+.099*low,.828+.139*low)
        close=smoother(u,.112,.705+.034*high)
        pull=smoother(u,.036,.265+.083*high)
        lift=smoother(u,-.016,.148)
        # Each grip starts at a fixed location. A moving frame takes
        # over *during* the rise before the first outbound step.
        vertical=f.hand-f.touch.hand
        clear=smoother(u,.019,.296)*(1.-smoother(u,.423,.772))
        y=vertical+(.027+.033*high)*(1.-low)*clear
        if b.height<.89:y=limit(y,-.002,1.37-b.height,.003)
        shift=mv(b.ori.T,a.root-b.anchor)
        arm=f.distance+.427*(p.depth-.266)*pull
        reach=shift[:,2]+mix(arm,.305*arm+.695*f.end.distance,.473*close)
        arc=smoother(u,.019,.263)*(1.-smoother(u,.308,.657))
        reach+=(.04+.227*(p.depth-.25))*low*arc
        local=V(shift[:,0]*smoother(u,.048,.317),lift*y,reach*pull)
        # Apply a *fraction* of the actual heading change to the box.
        # The other fraction catches up as the load settles.
        ahead=wrap(a.h-b.face)
        phi0=smoother(u,.167,.513)
        change=(ahead+.43*a.spin)*phi0
        local[:,0]+=np.sin(change)*.236
        local[:,2]+=(np.cos(change)-1.)*.236
        route=b.anchor+mv(b.ori,local)
        center=combine(center,route,phi)
        tipped=(.048+.048*a.load)*np.sin(np.maximum(.0,u)*3.73)*lift
        edge=ry(b.face+change)@xyz(tipped,.0,.006*a.bob*lift)
        rotation=blend(rotation,edge,phi)
    a.itemCenter=center
    a.itemRotation=rotation
    a.yawBox=np.unwrap(yaw(mv(rotation,EZ)))
    a.tilt=np.arcsin(np.clip(-mv(rotation,EZ)[:,1],-1.,1.))
def confer(a):
    # At a station use both the body and a small amount of comfortable
    # reach. In the air shift the parcel toward the natural grip instead.
    p=a.p;h=a.hz;t=a.t
    center=a.itemCenter
    window=(t>=a.c)&(t<=a.u)
    held=smoother((t-a.c)*a.fast,-.288,-.036)*(1.-smoother((t-a.u)*a.fast,.038,.268))
    free=smoother((t-a.c)*a.fast,.058,.328)*(1.-smoother((t-a.u)*a.fast,-.339,-.073))
    if a.give:free=np.maximum(free,a.offer*.34)
    for _ in range(4):
        debt=[];direction=[]
        for s in (-1,1):
            target=center+s*mv(a.itemRotation,EX)*(.5*p.width+.032)
            arm=target-estimate(a.root,a.r,wrist(s)-2)
            direction.append(unit(arm));debt.append(length(arm)-.456+.006*p.load)
        cost=envelope(np.interp(t,t[window],np.maximum(*debt)[window]),h*.061,.002)
        offset=unit(sum(direction))*(held*cost*.879)[:,None]
        a.root+=offset*(1.-free[:,None])
        a.cost+=with_legs(a,a.root)
        center-=offset*free[:,None]
    a.debt=cost
def gaze(a):
    posture(a)
    if not a.walking:return
    t=a.t;n=a.hz
    # A head turn while the hips are still completing the first step.
    # Give the upcoming task priority for the short approach to set-down.
    r=a.r
    go=smoother(t,a.c+.03/a.fast,a.c+.442/a.fast)
    done=1.-smoother(t,a.u-1.387/a.fast,a.u-.743/a.fast)
    glide=go*done
    observe=np.interp(t+.196,t,a.heading_base)+a.turnHead
    for j,k in ((4,.47),(5,1.)):
        target=mix(a.h,observe,k)
        now=yaw(mv(r[j],EZ))
        amount=(.56+.362*ease(abs(a.turnHead-a.turnHip),.0,.273))*glide
        turn=limit(wrap(target-now),-.637,.637,.049)
        r[j]=ry(smooth(amount*turn,.041*n))@r[j]
def make(a):
    moving_support(a)
    load_path(a)
    confer(a);gaze(a)
    brace_arms(a);stage(a)
    if a.walking:
        e=[(name,t)for name,t in a.events if name not in ('起步','走近','转向')]
        e.append(('跨出',a.launch[0].peak))
        if a.depart:e.append(('转出',float(.5*(a.launch[0].peak+a.launch[1].peak))))
        if a.p.turn:e.append(('过弯',a.mid))
        e.append(('收步',a.stop[-1].peak))
        a.events=[[name,float(t)]for name,t in sorted(e,key=lambda v:v[1])]
    x=fixq(from_world(a.root,a.r))
    if not np.isfinite(x).all():raise ValueError('non-finite lift')
    return x
def carry(p,debug=False,*,field=None):
    q=Freight(**p)if isinstance(p,dict)else p
    a=transport_clock(q.closed())
    plan_steps(a,field)
    x=make(a)
    return (x,a)if debug else x
