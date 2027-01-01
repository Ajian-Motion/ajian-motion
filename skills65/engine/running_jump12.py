"""Running take-off, flight and landing. The locomotion generator supplies
boundary strides at matched foot phases. Only the central task and support
response are altered. Free-flight geometry is shared with gap and vault work.
"""
from action12 import *
from jump12 import timebase
from body12 import solve
from air_model12 import lift,landing
from surface12 import toe_patches
from blocks12 import ledges,level

def runner(p,t,frame,phase,speed0,offset=0.,exit=False):
    # Align a specific support event, not time zero of a baked cycle.
    settings=Walk(speed=speed0,hz=p.hz,gait='run',seconds=len(t)/p.hz-1./p.hz,seed=p.seed+int(exit)*331,
                  phase=.0,version='D_multi',arm=1.+.43*(p.arm-1.),life=p.life)
    if hasattr(p,'approach_keys'):
        keys=p.depart_keys if exit else p.approach_keys
        angles,speeds=(tuple((float(t[frame]+k-t[0]),float(y))for k,y in pairs)for pairs in keys)
        settings=replace(settings,angles=angles,speeds=speeds)
    test=Timeline(settings)
    aligned=replace(settings,phase=float((phase-test.phi[test.window][frame])%1.))
    x,a=solve(aligned,True);x[:,2]+=offset-x[frame,2]
    if hasattr(p,'approach_keys'):
        x[:,0]-=a.path[a.pad+frame,0]
    world,r=fk(x)
    R=slice(a.pad,len(a.t)-a.pad)
    f={}
    for sign,bone,l in zip([-1,1],[71,85],a.feet):
        # World values use the same root offset that the character does.
        # Sample the flat pose only outside the central flight interval.
        f[sign]={k:np.array(l[k][R])for k in ('p','toe','yaw','pole','lift','phase','lock','newbend')}
        f[sign]['ank']=world[bone]
    return SimpleNamespace(root=x[:,:3],r=r,p=world,feet=f,t=t,phi=a.phi[R],phase=aligned.phase,fps=p.hz)
def landing_force(p,fall,speed0):
    m=landing(speed0,fall)
    # Learned minimum height lends the impact its weight. Recovery is
    # governed by the next step because clip endings are highly variable.
    base=np.clip(m['base'],.59,.79)
    span=.094+np.clip((fall-1.6)*.019,.0,.072)
    return base,span,np.clip(m['lean']*RAD,.24,.714)
def design(p):
    g=9.81
    mode=p.action
    drop=p.drop
    end=p.exit_speed or p.speed
    descend=mode=='drop'
    vt=np.sqrt(2*g*p.height)if not descend else .042+.166*(p.energy-1.)-.064*drop
    flight=(vt+np.sqrt(vt**2+2*g*(drop+.039)))/g
    t,d,i,j=timebase(p,flight)
    dist=p.stride if p.stride>0 else d*p.speed
    v=dist/d
    if v<p.speed*.655 or v>p.speed*1.37:raise ValueError('unsupported speed change for this gap')
    seam=.328-.027*ease(p.speed,2.44,4.95)
    if descend:seam-=.061
    early=runner(p,t,i,seam,p.speed)
    late=runner(p,t,j,.564+.015*ease(end,2.9,5.1),end,dist,True)
    late.root[:,1]-=drop
    for s in (-1,1):late.feet[s]['ank'][:,1]-=drop
    # Clip-edge oscillation is outside this window. Normal strides are
    # regenerated at either end, meeting a common flight clock.
    u=np.interp(t,[-.356,0.,d,d+.356],[-1.,.0,1.,2.])
    m=lift(mode,u,v,drop,(g*d*d/8. if descend else p.height))
    seed=np.random.default_rng(p.seed+6)
    impact=g*d-vt
    low,recover,lean=landing_force(p,impact,end)
    return SimpleNamespace(p=p,t=t,dt=1./p.hz,n=len(t),early=early,late=late,d=d,i=i,j=j,speed=v,end=end,
        dist=dist,descent=descend,vt=vt,fall=impact,u=u,m=m,seed=seed,recoil=low,bottom=recover,lean=lean)
def pelvis(a):
    p=a.p;e=a.early;l=a.late;t=a.t;d=a.d
    hz=p.hz
    rough=a.m
    pre=-.092-.031*ease(p.speed,2.31,4.63)
    # The launch leg loads once. A step off a ledge carries much less
    # upward speed, leaving more time for the supporting hip to flex.
    y0=float(np.clip(.85+.31*(rough['height'][a.i]-.819),.821,.873))
    y1=float(np.clip(.816+.292*(rough['height'][a.j]-.788),.778,.85))
    if a.descent:y0=.792+.018*ease(p.speed,2.66,4.45)
    vz=(a.dist/d)
    vy0=(y1-y0-p.drop)/d+4.905*d
    vy1=vy0-9.81*d
    push=np.clip(.81-.028*p.energy-.025*ease(a.vt,1.39,2.78),.696,.819)
    if a.descent:
        push=.758+.017*ease(p.speed,3.07,4.4)
        pre=-.127
    hit=d+a.bottom
    v_recover=.832+.019*ease(a.end,2.3,4.)
    lo=np.clip(.8*a.recoil+.2*(.731-.035*max(a.fall-1.6,.0)),.58,.768)
    # Compression happens sooner when the first following stride is short.
    yr=hermite(t,[-.4,-.289,pre,.0,d,hit,hit+.215,hit+.371],
                [.865,.894,push,y0,y1-p.drop,lo-p.drop,v_recover-p.drop,.86-p.drop],
                [0.,-.087,.0,vy0,vy1,.0,.344,.0])
    # A pelvis is not a point mass. Return the observed internal COM
    # shift during take-off, without modifying the two contact heights.
    com=rough['Coff']
    adjust=com-np.interp(t,[0,d],[com[a.i],com[a.j]])
    edge=smoother(t,-.16,.086)*(1.-smoother(t,d-.086,d+.153))
    yr+=.59*smooth(adjust,.038*hz)*edge
    q=smoother(t,-.318,-.135)*(1.-smoother(t,hit+.014,hit+.249))
    k=t<d*.5
    base=np.where(k[:,None],e.root,l.root)
    y=mix(base[:,1],yr,q)
    # Match the limiting velocities at both boundaries. The path advances
    # even during impact; a small dip in longitudinal speed is allowed.
    left=-.333;right=hit+.238
    ml=np.interp(left,t,e.root[:,2])
    mr=np.interp(right,t,l.root[:,2])
    z=hermite(t,[left,0.,d,right],[ml,0.,a.dist,mr],[p.speed,vz,vz,a.end])
    z+=-.03*np.exp(-((t-pre)/.113)**2)+.029*np.exp(-((t-(d+.026))/.133)**2)
    z=mix(base[:,2],z,smoother(t,left,-.176)*(1.-smoother(t,hit+.021,right)))
    x0=np.interp(-.045,t,e.root[:,0]);x1=np.interp(d+.046,t,l.root[:,0])
    x=hermite(t,[-.362,pre,0.,d,hit,hit+.29],[0.,.028,x0,x1,-.029,.0],[0.,.0,.0,.0,.0,.0])
    x+=.279*limit(rough['sway'],-.062,.062,.009)
    x=mix(base[:,0],x,smoother(t,-.258,pre)*(1.-smoother(t,hit,hit+.223)))
    a.y_start=y0;a.y_end=y1;a.y_low=lo;a.pre=pre
    a.root=V(x,y,z)
    a.y0=a.root.copy()
    a.hit=hit
def arm_signal(v,prefix):
    u=np.stack([v[prefix+'upper'+c]for c in 'XYZ'],1)
    w=np.stack([v[prefix+'lower'+c]for c in 'XYZ'],1)
    return u,w
def thorax(a):
    t=a.t;d=a.d;p=a.p;hz=p.hz;f=a.m
    free=smoother(t,-.406,-.124)*(1.-smoother(t,d+.138,d+.48))
    switch=smoother(t,.0,d)
    if a.descent:free=smoother(t,-.384,-.062)*(1.-smoother(t,d+.103,d+.502))
    reset=smoother(t,d-.056,a.hit)*(1.-smoother(t,a.hit+.046,a.hit+.270))
    lean=limit(f['pitch'],.075,.64)
    lean=mix(lean,a.lean,.662*reset)
    lean=lean+.064*(p.energy-1.)+.035*np.exp(-((t-a.pre)/.148)**2)
    lift0=-.037*np.sin(np.clip(t/d,0.,1.)*PI)
    pitch=lean+lift0
    side=limit(f['side_bend'],-.24,.24)*.73
    turn=limit(f['chest_yaw'],-.513,.513)*.668
    nod=limit(f['head_pitch']*.63+.147*lean,-.118,.51)
    gaze=limit(f['head_yaw'],-.287,.287)*.36
    footwatch=-.057*ease(t,d-.08,d+.19)
    gaze+=time_noise(t,a.seed,1.14,.016)*p.life
    hp=.64*f['hip_pitch']+.142*pitch
    h=t*0.
    target=spine(h,pitch,limit(hp,-.165,.474),limit(f['hip_yaw'],-.356,.356)*.794,
          turn,limit(f['hip_roll'],-.263,.263)*.775,limit(f['chest_roll'],-.308,.308)*.80,
          side,nod+footwatch,gaze,limit(f['head_roll'],-.273,.273)*.72)
    for s in [-1,1]:
        name1=name(s)
        u,w=arm_signal(f,name1)
        lateral=limit(u[:,0],.051,.968,.052)
        short=0. if a.descent else (1.-ease(p.height,.132,.234))*(1.-ease(p.speed,2.83,3.52))
        # Opening both arms all the way reads as a leap even for a small
        # hop. Leave more of the arriving elbow fold on light take-offs.
        soften_open=short*ease(t,-.17,d*.445)*(1.-ease(t,d,d+.155))
        factor=p.arm
        high=unit(V(lateral*s,u[:,1]+.327*(factor-1),u[:,2]*factor))
        low=unit(V(w[:,0]*s,w[:,1]+.207*(factor-1),w[:,2]*factor))
        if short>0.:
            high=unit(high+V(-.112*high[:,0],-.31,.027*s)*soften_open[:,None])
            low=unit(low+V(-.134*low[:,0],-.193,.071*s)*soften_open[:,None])
        high=unit(smooth(high,hz*.052));low=unit(smooth(low,hz*.055))
        # A free arm can swing through the side. A bent elbow must never
        # collapse through the torso, even with sparse directional examples.
        bend=limit(f[name1+'bend'],.15,1.99)
        guide=low-high*dot(low,high)[:,None]
        cue=.135*(EZ-high*high[:,2,None])+.053*(EY-high*high[:,1,None])
        guide=unit(guide+cue)
        desired=mix(angle(high,low),bend,.43)
        low=unit(high*np.cos(desired)[:,None]+guide*np.sin(desired)[:,None])
        low=unit(smooth(low,hz*.021))
        sweep=ease(high[:,2],-.46,.88)
        spread=ease(abs(high[:,0]),.21,.86)
        # Guard near the ribs: use elbow abduction rather than bending
        # the wrist around the chest on the return stroke.
        passby=ease(-high[:,1],-.06,.812)*(1.-ease(abs(high[:,2]+low[:,2]),.18,1.17))
        delta=.024*np.logaddexp(0.,(.307-(lateral+w[:,0]))/.024)*passby
        low=unit(low+V(s*.641*delta,0.,0.));high=unit(high+V(s*.458*delta,0.,0.))
        flex=.103*np.sin(a.u*PI*1.23+.318*s)
        rot=limit(.145*sweep-.084*spread,-.16,.17)
        arm_vectors(target,s,h,high,low,flex,rot,.235+.185*reset,
                .172*high[:,2],.118*ease(high[:,1],-.69,.385)+.041*spread)
    r={0:a.early.r[0]}
    for k,v in target.items():
        base=np.where((t<d*.5)[:,None,None],a.early.r[k],a.late.r[k])
        w=free
        if k==1:w=smoother(t,-.259,-.086)*(1.-smoother(t,d+.048,d+.291))
        if k in [4,5]:w=smoother(t,-.538,-.208)*(1.-smoother(t,d+.07,d+.389))
        r[k]=combine_rot(base,v,w)
        r[k]=soften(r[k],.014*hz)
    a.r=r
    a.coverage=free


def transfer_leg(a,s):
    p=a.p;d=a.d;t=a.t;hz=p.hz;q=a.m
    h=a.r;near=a.early.feet[s];far=a.late.feet[s]
    take=s>0
    j=leg(s)
    hip=position_of_hip(a.root,h,s)
    prefix=name(s)
    n=lambda k:q[prefix+k]
    air=np.clip(t/d,0.,1.)
    upper=length(L[j+1]);lower=length(L[j+2])
    yaw0=s*limit(n('footy')*.45,-.174,.262)
    pole=s*limit(n('pole')*.52,-.149,.284)
    v=limit(n('alpha'),-1.06,1.075)
    bend=limit(n('knee'),.196,2.35)
    # A downward step is timed for a different flight. Keep the trailing
    # leg back until the leading leg has taken over.
    if take:
        gather=ease(air,.174,.647)
        if a.descent:
            v=mix(v,-.347-.138*np.sin(PI*air),gather*.765)
        bend=limit(bend,.178+1.073*gather,2.361,.071)
        v=limit(v,-1.046,.445-.708*gather,.062)
    else:
        v=limit(v,-1.08,.978)
        bend=limit(bend,.197,2.11)
    lateral=s*limit(n('ax')*.466,-.034,.089,.008)
    span=np.sqrt(upper**2+lower**2+2*upper*lower*np.cos(bend)-lateral*lateral)
    flying=hip+V(lateral,-np.cos(v)*span,np.sin(v)*span)
    pitch=limit(n('footp'),-.4,1.61)
    flat_toe=pitch+limit(n('toe'),-.47,.138,.031)
    # Late leg follows the regular recovery phase into the next step.
    # Early leg leaves stance at the same time as the take-off compression.
    if take:
        front=smoother(t,-.067,.126)
        back=1.-smoother(t,d-.081,d+.203)
        home=near;moment=a.i
    else:
        front=smoother(t,-.251,-.018)
        back=1.-smoother(t,d-.124,d+.077)
        home=far;moment=a.j
    alpha=front*back
    ref=lambda tag:mix(near[tag],far[tag],ease(air,.2,.8))
    ang=smooth(mix(ref('p'),pitch,alpha),hz*.019)
    toe=smooth(mix(ref('toe'),flat_toe,alpha),hz*.021)
    yaw=smooth(mix(ref('yaw'),yaw0,alpha),hz*.026)
    pole=smooth(mix(ref('pole'),pole,alpha),hz*.035)
    h0,z0=rocker(ang,toe)
    gap=near['ank'] if take else far['ank']
    flat0=0 if take else -p.drop
    # Retain actual pressure point of the matched stride. A rising heel
    # rolls the ankle around it rather than moving a planted toe.
    offset=round(hz*(.089 if take else .076))
    ii=moment+(-offset if take else offset)
    yb,zb=rocker(home['p'][ii],home['toe'][ii])
    anchor=gap[ii]-mv(ry(home['yaw'][ii]),V(.0,yb,zb))
    anchor[1]=flat0
    if take:
        a.origin=anchor.copy()
        # Do not lock onto the pressure point while the last running
        # swing is still approaching it. At high step rates this can be
        # almost 0.1 s later than in a jog, especially near a drop edge.
        q0=home['phase'][a.i]
        period=1./np.gradient(a.early.phi,a.dt)[a.i]
        arc=smoother(t,(.024-q0)*period,(.139-q0)*period)
        depart=ease(t/d,-.023,.264)
        ret=ease(t-d,-.085,.192)
    else:
        a.target=anchor.copy()
        q1=home['phase'][a.j]
        period=1./np.gradient(a.late.phi,a.dt)[a.j]
        arc=1.-smoother(t-d,(.245-q1)*period,(.351-q1)*period)
        depart=ease(air,.674,1.009)
        ret=ease(t,-.268,-.046)
    roll=anchor+mv(ry(yaw),V(0.,h0,z0))
    stand=combine(gap,roll,arc)
    if take:
        ank=combine(stand,flying,depart)
        ank=combine(ank,far['ank'],ret)
    else:
        ank=combine(near['ank'],flying,ret)
        ank=combine(ank,stand,depart)
    # The floor may be discontinuous at the lip. Anticipate the landing
    # with the correct leg, instead of lifting the torso to clear the edge.
    lower_ground=np.where(t<.5*d,0.,-p.drop)
    if p.drop:
        lower_ground=-p.drop*ease(air,.0,1.)
    min_y=h0+lower_ground
    free=ease(air,0.,.231)*(1.-ease(air,.784,1.))
    # The toes lift during extension, well before translation alone would
    # place the new footprint. At the other end, permit the incoming knee
    # to fold *before* contact. Maintain distance to the hip analytically.
    dxz=flat(ank-hip)
    span2=upper**2+lower**2+2.*upper*lower*np.cos(bend)
    target_y=hip[:,1]-np.sqrt(np.maximum(.018,span2-dot(dxz,dxz)))
    if take:
        w=ease(t,-.019,.053)*(1.-ease(t,d-.122,d+.044))
    else:
        w=ease(t,-.12,.061)*(1.-ease(t,d-.055,d+.005))
    proposed=mix(ank[:,1],target_y,w)
    # Use the actual support planes outside the airborne arc. Avoid an
    # envelope that would lift an already loaded foot before the jump.
    clearance=.024*free
    y_min=min_y+clearance
    need=.00165*np.logaddexp(0.,(y_min-proposed)/.00165)
    ank[:,1]=proposed+need
    ank=smooth(ank,hz*.022)
    return dict(s=s,ank=ank,p=ang,toe=toe,yaw=yaw,pole=pole,clear=need,raw=flying,blend=alpha,
                edge=lower_ground,lift=ank[:,1]-h0-lower_ground,anchor=anchor,free=free)
def protect(a,feet):
    t=a.t;d=a.d;p=a.p;n=len(t)
    # Plane of approach, an optional step edge, and the new support plane.
    a.lip=a.origin[2]+.23
    a.stage=ledges([a.lip]if p.drop else [],[0.,-p.drop]if p.drop else[0.],
                   min(-.8,a.root[0,2]-1.68),a.root[-1,2]+1.9,width=2.36,name='落地段')
    from stairs12 import envelope as crest
    for f in feet:
        points=f['ank'][:,None]+mv(ry(f['yaw'])[:,None],toe_patches(f['p'],f['toe']))
        amount=level(a.stage,points[:,:,0],points[:,:,2]-.015)-points[:,:,1]
        need=crest(amount.max(1)+.00038,a.dt,.049)
        f['ank'][:,1]+=need
        f['avoid']=need
    # Resolve overstretched free swings first. Only support residuals
    # reduce the common hip height, preserving the ballistic trajectory.
    for f in feet:
        hip=position_of_hip(a.root,a.r,f['s'])
        delta=f['ank']-hip
        length0=length(delta)
        moving=1.-np.exp(-(np.maximum(.0,f['lift'])/.044)**2)
        high=LEG-.0102
        delta0=length0-high
        spare=.006*np.logaddexp(0.,delta0/.006)
        f['distance_payment']=spare*moving
        f['ank']-=f['distance_payment'][:,None]*unit(delta)
    a.settle=legs_from_anchors(a.root,a.r,feet,p.hz,.18,.041)
    a.feet=feet
def takeoff(p):
    a=design(p)
    pelvis(a)
    thorax(a)
    feet=[transfer_leg(a,s)for s in (-1,1)]
    protect(a,feet)
    return join_runner(a)
def join_runner(a):
    p=a.p
    # Outside the requested task return the exact normal movement, including
    # its small shoulder asymmetry and foot roll. Blend in quaternion space.
    w=smoother(a.t,-.664,-.439)*(1.-smoother(a.t-a.d,.522,.725))
    pre=(a.t<a.d*.5)
    a.root=combine(np.where(pre[:,None],a.early.root,a.late.root),a.root,w)
    for k in a.r:
        if k==0:continue
        src=np.where(pre[:,None,None],a.early.r[k],a.late.r[k])
        a.r[k]=combine_rot(src,a.r[k],w)
    # Global central intervals for the corresponding support and geometry.
    a.absolute=a.t.copy();a.t=a.t-a.t[0]
    a.onset=a.t[a.i];a.landing=a.t[a.j]
    a.scene=a.stage;a.world=a.r
    return fixq(from_world(a.root,a.r)),a

