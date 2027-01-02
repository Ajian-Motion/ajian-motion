"""Event timing and collider for one hand and one free, bouncing ball.
The learned arm leads. Flight and spin are integrated by this module.
"""
from court_motion import *
G=9.81
def peaks(d):
    # Identify each wrist crest, locally measuring it with respect to the body.
    # Independent of release time; a ball can be in flight for a different
    # fraction of the cycle as the speed changes.
    phi=d.features[:,0]
    curve=(d.palm[:,1]-.73*d.actor.root[:,1])+.027*d.ctrl.active.flex
    sm=filt(curve,.046)
    out=[]
    for k in range(int(np.floor(phi[0])),int(np.ceil(phi[-1]))+1):
        j=np.where((phi>k-.182)&(phi<k+.437))[0]
        if j.size<5:continue
        i=int(j[np.argmax(sm[j])])
        if i<=3 or i>=len(sm)-4:continue
        if out and i-out[-1]<.429*HZ:
            if sm[i]>sm[out[-1]]:out[-1]=i
            continue
        out.append(i)
    return np.array(out,dtype=int)
def parabola(C,vel,t0,t1,radius):
    # Choose floor-contact frames and the release/receive frame pair together.
    # Only the duration in flight is fitted: release and return positions
    # always come from independent observations of the hand.
    k=t1-t0
    step=np.arange(k+1,dtype=int)
    i=step[(step>max(.046*HZ,.066*k))&(step<=min(.35*HZ,.38*k))]
    j=step[(step>max(.48*k,k-.514*HZ))&(step<k-.037*HZ)]
    if not i.size or not j.size:raise ValueError('too few contact samples')
    ti,tj,td=np.meshgrid(i+t0,j+t0,np.arange(6,27),indexing='ij')
    tu=tj-ti-td
    good=(tu>6)&(tu<27)
    if not np.any(good):raise ValueError('no free flight interval')
    ti,tj,td=ti[good],tj[good],td[good]
    ta=td/HZ;tb=(tj-ti-td)/HZ
    drop=C[ti,1]-radius;receive=C[tj,1]-radius
    v0=-drop/ta+.5*G*ta
    v1=receive/tb-.5*G*tb
    vminus=v0-G*ta;vplus=v1+G*tb
    restitution=vplus/np.maximum(.34,-vminus)
    dur=(tj-ti)/HZ
    # The ball must fall clear of the hand and be travelling upwards before
    # the next catch. Prefer a physically plausible energy loss.
    target=.865
    height=np.maximum(.0,vel[ti,1])**2+np.minimum(.0,vel[tj,1])**2
    D0=v0-vel[ti,1];D1=v1-vel[tj,1]
    effort=.77*(D0**2+.68*D1**2)+height
    effort+=.216*(v0+1.91)**2+.127*(v1-1.23)**2
    effort+=96.*(restitution-target)**2+606.*np.maximum(.0,restitution-.941)**2
    effort+=16.*np.maximum(.0,.716-restitution)**2
    effort+=12.*np.maximum(.0,.72+v0)**2+6.*np.maximum(.0,.3-v1)**2
    effort+=9.*np.maximum(.0,D0-.195)**2+7.*np.minimum(.0,D1+.164)**2
    effort+=4.4*((ti-t0)/k-.155)**2+3.4*((t1-tj)/k-.196)**2
    effort+=16.*((dur-np.clip(.66*k/HZ,.401,.672))**2)
    vel_xz=(C[tj][:,[0,2]]-C[ti][:,[0,2]])/dur[:,None]
    change=vel_xz-vel[ti][:,[0,2]]
    gap=vel_xz-vel[tj][:,[0,2]]
    effort+=.18*norm(change)**2+.137*norm(gap)**2
    i=int(effort.argmin())
    return Record(a=int(ti[i]),b=int(tj[i]),floor=int(ti[i]+td[i]),start=t0,end=t1,
       in_speed=float(v0[i]),out_speed=float(v1[i]),up=float(vplus[i]),
       restitution=float(restitution[i]),loss=float(effort[i]))
def integrated_rotation(axis,rad_per_s,s):
    delta=expv(axis*(rad_per_s[:,None]/HZ))
    out=np.empty_like(delta)
    r=xyz(.3,.22,.24*s)
    for k,step in enumerate(delta):
        r=step@r
        out[k]=r
    return out
def solve(d):
    a,s,r=d.actor,d.request.hand,d.request.radius
    top=peaks(d)
    if len(top)<2:raise ValueError('no reliable bounce cycle')
    R=d.basis
    C=d.palm+(r+(.0011 if d.request.pad else -.0017))*d.normal
    C=filt(C,.012 if d.request.pad else .018)
    vel=np.gradient(C,axis=0)*HZ
    q=C.copy()
    held=np.ones(len(q),float)
    beats=[]
    for t0,t1 in zip(top,top[1:]):
        e=parabola(C,vel,t0,t1,r);beats.append(e)
        k,j,b=e.a,e.b,e.floor
        ii=np.arange(k,j+1)
        after=(ii-b)/HZ
        drop=(ii-k)/HZ
        f=drop/(drop[-1])
        q[ii]=(1-f[:,None])*C[k]+f[:,None]*C[j]
        q[ii,1]=np.where(ii<=b,C[k,1]+e.in_speed*drop-G*.5*drop**2,r+e.up*after-G*.5*after**2)
        held[k+1:j]=0.
    # The the public skeleton pad variant softens contact after choosing the impact point.
    h=filt(q,.023)
    support=filt(held,.034)
    k=(held>0)[:,None]
    shift=np.where(k,h-q,0.)
    if not d.request.pad:q+=shift*np.minimum(1.,.012/np.maximum(.0001,norm(shift)))[:,None]
    # Spin remains continuous between contacts; rotation is in radians, not frames.
    axis=d.basis[:,:,0].copy()
    spin=1.8+1.09*d.features[:,1]
    roll=np.clip(dot(np.cross(d.normal,np.gradient(d.normal,axis=0)*HZ),axis),-3.7,3.7)
    for e in beats:
        i,j,b=e.a,e.b,e.floor
        axis[i:b+1]=axis[i]
        axis[b+1:j]=axis[b+1]
        spin[i:b+1]=spin[i]*.84
        spin[b+1:j]=spin[b+1]*1.08
    axis=unit(filt(axis,.036))
    rpm=filt(spin*(1.-support)+(.67*roll+.69)*support,.038)
    orientation=integrated_rotation(axis,rpm,s)
    d.bounces=beats;d.crests=top
    d.ball=Rigid(q,orientation)
    d.touches=held;d.contact=C
    return d
def edge_softness(d):
    """Soften only the very short finger-contact window at release and catch.
    Limit corrections to under 10 mm. The middle of each flight remains ballistic.
    The bounce and the legs' timing are left completely unchanged.
    """
    q=d.ball.center
    diff=filt(q,.0175)-q
    slope=np.where(dot(diff,d.normal)>0.,.0098,.0053)
    strength=d.touches.copy()
    for e in d.bounces:
        strength[e.a+1:e.a+3]=(.667,.333)
        strength[e.b-2:e.b]=(.333,.667)
    q+=diff*(strength*np.minimum(1.,slope/np.maximum(.0001,norm(diff))))[:,None]
def scene(spec,*,glance=.26):
    d=solve(animate(spec))
    if spec.avoid:
        from rebound_space import anticipate,slide_impact
        d.reserve=anticipate(d)*spec.avoid
        if d.reserve.max()>.0001:
            # Recompute the leading arm before choosing the trajectories in flight.
            arm_response(d,d.request.hand);palm_move(d);solve(d)
        slide_impact(d,limit=spec.arc,traction=spec.traction)
    if spec.pad:edge_softness(d)
    a=d.actor;n=slice(d.start,d.end)
    centers=d.ball.center
    # Do not bob the head once per bounce. Only one short check of the line.
    eye=phase(a.t,d.start/HZ+.73,d.start/HZ+1.16,rise=.483,fall=.65)
    if glance>0:
        target=filt(centers,.212)
        a.look_at(target,eye*glance,vertical=37.,horizontal=35.,lead=.108,response=.119)
    raw=a.finish()[n].copy()
    offset=np.array([raw[0,0],0.,raw[0,2]])
    raw[:,:3]-=offset
    actor=Actor(raw)
    result=Stage('行进运球',actor)
    ball=Rigid(centers[n]-offset,d.ball.rotation[n])
    result.add('篮球',ball,canvas_ball(spec.radius,CLAY))
    ids=[e for e in d.bounces if d.start<=e.floor<d.end]
    if not ids:raise ValueError('missing bounce')
    shift=lambda i:float((i-d.start)/HZ)
    focus=min(ids,key=lambda e:abs(shift(e.floor)-spec.seconds*.5))
    marks=[('首拍',ids[0].floor),('接球上升',focus.start),('压球离手',focus.a),('触地',focus.floor),('掌心回接',focus.b),('末拍',ids[-1].floor)]
    result.labels(*[(title,shift(k))for title,k in marks if d.start<=k<d.end])
    result.meta['system']=dict(model=spec.expert,fps=HZ,hand=spec.hand,speed=spec.speed,periods=len(ids),radius=spec.radius)
    result.meta['bounces']=[[int(e.a-d.start),int(e.floor-d.start),int(e.b-d.start)]for e in ids]
    return Record(stage=result,marks=ids,actor=actor,ball=ball,focus=shift(focus.floor),aux=d)
