"""Support timing and leg reconstruction for the resistant locomotion specialist."""
from pressure_posture import *
from am import wrap,flat,feet12,ease,lin
from scipy.ndimage import maximum_filter1d
def sample(y,ph,x):
    if y.ndim==1:return np.interp(x,ph,y)
    return np.column_stack([np.interp(x,ph,a)for a in y.T])
def stance_map(u,actor,s):
    p=u.part[s]
    timing=u.timings[s]
    clock=u.phase+(.5 if s<0 else .0)
    # Integer phase is maximum forward swing speed. Half phase is
    # mid-stance. Plan in the object's frame, commit one world anchor.
    event=np.floor(clock+.5)
    delta=clock-event
    left=event-.500;right=event+.500
    st=sample(timing,clock,event)
    slow=u.cmd.steps=='ground'
    start=np.clip(st[:,0],-.36,-.093 if slow else -.138)
    stop=np.clip(st[:,1],.068 if slow else .123,.328)
    # Avoid dragging a toe forward along the ground or lifting both heels early.
    if u.cmd.window:
        offset=.5 if s<0 else 0.
        on=u.pause.at+offset;off=u.pause.end+offset
        start=np.where(event-on==.25,np.maximum(-.25,start),start)
        stop=np.where(np.abs(event-off+.25)<.00001,np.minimum(.25,stop),stop)
    q=lin(delta,start,stop)
    if u.cmd.window:
        q=np.where(event<on,1.,np.where(event>off,0.,q))
    travel=smoother(q)
    bend=16.*q*q*(1.-q)**2
    shape=st[:,2]+st[:,3]*(2*q-1.)+st[:,4]*((2*q-1.)**2-.1429)+st[:,5]*np.sin(2*np.pi*q)
    lift=LEG*bend*np.clip(shape,.036,.171)
    # Cart handle orientation may differ from the direction of foot progression.
    heading=u.heading
    local=s*capped(smooth(p.yaw,.082*HZ),1.45)
    guide=s*capped(smooth(np.arctan2(p.poleX,p.poleZ),.106*HZ),1.37)
    foot=.68*local+.32*guide
    sideOffset=p.ankleX*LEG
    z=p.ankleZ*LEG
    side=s*sideOffset
    # Estimate footprint at mid-stance. Convert toe to neutral ankle origin.
    # Rotational contribution of the heel is restored below.
    j=69 if s<0 else 83
    ankle=actor.root+mv(u.B,V(side,.0,z))-mv(ry(heading+foot),L[j+3]*[1,.0,1])
    ankle[:,1]=.0
    pair=sample(ankle,clock,left);target=sample(ankle,clock,right)
    if u.cmd.window:
        from pressure_start import stationary_feet
        pair,target=stationary_feet(u,actor,s,pair,target,event)
    startYaw=sample(foot+heading,clock,left)
    endYaw=sample(foot+heading,clock,right)
    actor_yaw=startYaw+(endYaw-startYaw)*travel
    center=pair+(target-pair)*travel[:,None]
    # Foot moves in a small lateral arc related to task direction.
    lateral=s*np.clip(st[:,6]+st[:,7]*(2.*q-1.),-.024,.098)*bend*LEG
    arc=unit(cross(EY,target-pair))
    center+=lateral[:,None]*arc
    pitch=smooth(p.roll,1.41)-(.376+.057*u.cmd.effort)
    pitch=.923*capped(pitch,1.11)
    if u.cmd.window:
        pitch*=u.pause.clock**.95
    raw_toe=np.minimum(.0,pitch)+np.maximum(.0,pitch-.66)*.62
    toe=pitch*bend*.74+raw_toe*(1.-bend*.74)
    # Reuse the precise the public skeleton heel and ball rocker instead of projecting a flat foot.
    h,fore=feet12.rocker(pitch,toe)
    ankle_world=center+mv(ry(actor_yaw),V(.0,h+lift,fore))
    if u.cmd.plant:
        from pressure_anchor import adapt_step
        adj=adapt_step(actor,j,ankle_world,event,travel)
        ankle_world+=adj
        center+=adj
    pole=.45*guide+.55*(actor_yaw-heading)
    return dict(s=s,ank=ankle_world,p=pitch,toe=toe,yaw=actor_yaw,pole=pole,lift=lift,
         center=center,lock=(q<=0)|(q>=1),q=q,event=event,phase=clock)
def vertical_limit(u,a,feet):
    costs=[];ratios=[]
    for j,f in zip([69,83],feet):
        gap=a.root+mv(a.r[1],L[j])-f['ank']
        square=np.sum(flat(gap)**2,axis=1)
        A,B=length(L[j+1]),length(L[j+2])
        leg=A+B-.0026
        slack=gap[:,1]-np.sqrt(np.maximum(.013,leg**2-square))
        costs.append(slack)
        ratios.append(np.sqrt(square)/leg)
    diff=-feet12.smoother_min(-np.stack(costs),.0043)
    # A smooth early allowance avoids an abrupt knee straightening on the trailing side.
    excess=feet12.soft_envelope(diff,.063*HZ,.0058)
    early=.0046*np.logaddexp(.0,excess/.0046)
    shift=early+.0016*np.logaddexp(.0,(diff-early)/.0016)
    return shift,np.maximum(*ratios)
def place_feet(u,a):
    feet=[stance_map(u,a,s)for s in (-1,1)]
    # When the planned trailing step is long, account for both foot reach and
    # the lowered shoulder. Moving the pelvis affects the arm limits too.
    if u.cmd.knee:
        from pressure_flex import predict,guard,height
        pred=predict(u)
        w=u.pause.clock if u.cmd.window else 1.
        a.root[:,1]-=w*u.cmd.knee*height(a,u,pred,feet)
    if u.cmd.lanes:
        from pressure_lane import recenter,knee_space
        recenter(u,a,feet)
        if u.cmd.plant:
            from pressure_anchor import adapt_step
            # A wider landing during a turn changes how far the leg must
            # stretch before lift-off. Reconcile the two constraints.
            for j,f in zip((69,83),feet):
                minimum=guard(pred[f['s']])*u.cmd.knee if u.cmd.knee else None
                adjust=adapt_step(a,j,f['ank'],f['event'],smoother(f['q']),clearance=.002,steps=8,max_correction=.158,minimum=minimum)
                f['ank']+=adjust
                f['center']+=adjust
            if u.cmd.window:
                recenter(u,a,feet)
    original=a.root.copy()
    for k in range(3):
        a.root[:,1]=original[:,1]
        shift,ratio=vertical_limit(u,a,feet)
        a.root[:,1]-=shift
        if k<2:
            modified=determine_root(u,a.r,a.root[:,1])
            change=modified-a.root
            a.root+=.84*change*np.minimum(1.,.028/np.maximum(.0001,length(change)))[:,None]
    feet12.solve_legs(Record(h=u.heading,root=a.root),feet,a.r)
    if u.cmd.lanes:
        knee_space(u,a,feet)
        if 'custom_pole' in feet[0]:feet12.solve_legs(Record(h=u.heading,root=a.root),feet,a.r)
    u.support=Record(feet=feet,delta=original-a.root,ratio=ratio)
    return a
def pressure(cmd=None,**kwargs):
    """60 Hz independent generation. Never accesses a motion archive."""
    if cmd is not None and kwargs:raise ValueError('provide a Push request or parameters')
    u=process(cmd if cmd is not None else Push(**kwargs))
    a=make_upper(u)
    place_feet(u,a)
    connect(a,u)
    body=a.finish()[u.use].copy()
    return Record(body=body,wrist=u.grip[u.use],route=u.axis[u.use],bearing=u.heading[u.use],
       phase=u.phase[u.use],cadence=u.hz[u.use],rotation=u.B[u.use],time=u.t[u.use],
       control=u,actor=a,cmd=u.cmd)
