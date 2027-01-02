"""An ankle plan with one contact point per support interval.
A handoff between contacts uses the learned swing profile and existing the public skeleton IK.
"""
from portage import *
from pressure_anchor import adapt_step
from pressure_feet import vertical_limit
from am import feet12,wrap,smoother,angle
def readat(y,p,u):
    if y.ndim==1:return np.interp(u,p,y)
    return np.stack([np.interp(u,p,col)for col in y.T],-1)
def guide(a,u,j,s):
    i=0 if s<0 else 1;d=u.state
    role=s*u.c.high
    f=u.p-(.25 if role<0 else .75)
    swing=np.floor(f+.5)
    rel=f-swing
    # Clock controls are sampled once for each step, rather than altered
    # while the ankle is in motion.
    x=readat(u.x,f,swing)
    prm=beat.foot(x,role)
    start=np.clip(prm[:,0],-.358,-.171)
    end=np.clip(prm[:,1],.173,.362)
    q=np.clip((rel-start)/(end-start),0.,1.)
    if u.c.step:
        from portage_clear import blend_corners
        qa=q+u.c.step*(blend_corners(q)-q)
    else:qa=q
    prm[:,2:4]=np.clip(prm[:,2:4],-.102,.102)
    prm[:,4]=np.clip(prm[:,4],.029,.102)
    ratio,_,sway=beat.track(qa,prm)
    rise=beat.track(q,prm)[1]
    if u.c.step:
        from portage_clear import rocker_lift
        rise=rocker_lift(q,rise,u.c.step)
    span=16.*q*q*(1.-q)**2
    rise=np.maximum(rise,span*.016)
    lateral=capped(sway,.092)
    travel=np.minimum(1.,np.maximum(0.,ratio))
    # Offset estimated in the task frame. Landing and lift share precisely
    # the same support point, including when the root turns.
    midpoint=d.pelvis+d.ankle[:,i]
    target=u.lane+mv(u.B,midpoint*LEG)
    target[:,1]=0.
    if u.c.step and u.c.order:
        from portage_lanes import landing
        target=landing(u,s,target)
    toe=unit(d.toe[:,i])
    toe_xz=np.arctan2(toe[:,0],toe[:,2])
    thigh=unit(d.thigh[:,i]);calf=unit(d.calf[:,i])
    bend=thigh-calf
    pelvis=d.waist[:,0]
    transverse=mv(ry(pelvis),EZ)
    knee=unit(bend+.191*transverse)
    yaw=capped(smooth(toe_xz,.033*HZ),1.398)
    if u.c.step and u.c.order:yaw=capped(yaw+u.adjust,1.415)
    at1=swing-.5;at2=swing+.5
    v0=readat(target,f,at1);v1=readat(target,f,at2)
    y0=readat(u.h+yaw,f,at1);y1=readat(u.h+yaw,f,at2)
    foot=y0+(y1-y0)*travel
    lane=v1-v0
    center=v0+travel[:,None]*lane
    if u.c.rounding:
        # The swing passes around a curved centreline. Cutting across the
        # straight chord on the outside step can go through the supporting shin.
        origin=readat(u.lane,f,at1)
        chord=origin+(readat(u.lane,f,at2)-origin)*travel[:,None]
        arc=readat(u.lane,f,at1+travel)
        center+=u.c.rounding*(arc-chord)
    perpendicular=unit(cross(EY,lane))
    center+=s*perpendicular*lateral[:,None]
    # Predicted foot pitch becomes a toe rocker at the contacts.
    slope=np.arcsin(np.clip(-toe[:,1],-.9997,.9997))-.493
    slope=capped(smooth(slope,.023*HZ),1.071)
    pitch=slope*(1.-.63*smoother(abs(rel),.277,.476))
    toe_p=pitch*span+.59*np.minimum(.0,pitch)*(1.-span)
    h,roll=feet12.rocker(pitch,toe_p)
    ank=center+mv(ry(foot),V(.0,h+rise,roll))
    effective=foot-u.h
    guide=capped(np.arctan2(knee[:,0],knee[:,2]),1.23)
    pole=smooth(.315*guide+.352*effective+.333*pelvis,.047*HZ)
    if u.c.step and u.c.order:pole+=.636*u.adjust
    return dict(j=j,s=s,ank=ank,center=center,yaw=foot,p=pitch,toe=toe_p,pole=pole,
        lift=rise,lock=(q==0)|(q==1),event=swing,q=q,travel=travel,delta=rel,bend=angle(thigh,calf))
def place(a,u):
    if u.c.step and u.c.order:
        from portage_lanes import assign,improve_air,correct_height
        assign(u,a)
    feet=[guide(a,u,j,s)for j,s in ((69,-1),(83,1))]
    original=a.root.copy()
    if u.c.step:
        from portage_clear import supports,root_limit,knees,distance_guard
        supports(u,a,feet,u.c.step)
        if u.c.order:
            for f in feet:improve_air(f)
        margin=root_limit(a,u,feet)
        if u.c.recovery:
            # Limit rapid upward motion after a wide support change. The
            # original sole contacts and horizontal trajectory stay in place.
            q=a.root[:,1]
            window=round(.327*HZ)
            time=np.arange(-window,window+1)/HZ
            drift=np.sqrt(time*time+.087**2)-.087
            vel=.379
            best=np.min(np.lib.stride_tricks.sliding_window_view(np.pad(q,window,mode='edge'),2*window+1)+vel*drift,axis=1)
            gap=.64*(q-best)+.36*smooth(q-best,.034*HZ)
            k=smooth(np.abs(np.gradient(u.dir)*HZ)+.41*np.abs(np.gradient(u.h)*HZ),.33*HZ)
            risk=smoother(smooth(np.maximum(.0,original[:,1]-q),.134*HZ),.008,.029)
            weight=.12+.88*np.maximum(smoother(k,.024,.533),risk)
            a.root[:,1]-=gap*u.c.recovery*weight
        if u.c.order and u.c.soften:
            from portage_lanes import soften_turn
            soften_turn(a,u,feet)
        elif u.c.order:correct_height(a,u,feet)
        knees(u,a,feet)
        root=Record(h=u.h,root=a.root)
        feet12.solve_legs(root,feet,a.r)
        if distance_guard(u,a,feet):
            feet12.solve_legs(root,feet,a.r)
        u.support=Record(feet=feet,delta=original-a.root,margin=margin)
        return
    for j,f in zip((69,83),feet):
        shift=adapt_step(a,j,f['ank'],f['event'],f['travel'],clearance=.009,minimum=.26*f['bend'],max_correction=.126,steps=11)
        f['ank']+=shift;f['center']+=shift
        f['adjustment']=shift
    drop,ratio=vertical_limit(u,a,feet)
    a.root[:,1]-=drop
    feet12.solve_legs(Record(h=u.h,root=a.root),feet,a.r)
    u.support=Record(feet=feet,delta=original-a.root,ratio=ratio)
