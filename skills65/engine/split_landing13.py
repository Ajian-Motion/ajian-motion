"""S8 | A supported clearance can end in a rapid trailing-foot touchdown.
Both contacts and the outgoing gait are set from one landing clock. The
first support is closer to the hip than it is on an unsupported leap.
All lengths in metres. All angles in the internal solver in radians.
"""
from vault12 import *
from kin12 import basis,ground
def catch_clock(a):
    p=a.p
    v=a.catchV
    # The leg that clears first needs a little longer to swing through
    # in a single-handed speed pass. A hand exchange brings it forward.
    rapid=ease(v,1.83,4.23)
    lag=[.175,.146,.128][a.idx]+.022*rapid+.014*(p.height-.833)
    if p.exchange:lag-=.012
    lag+=.008*(1.-p.energy)+.005*p.life*np.tanh(a.rng.normal())
    a.lag=lag
    new_phase=.564-(np.interp(a.d+lag,a.t,a.l.phi)-a.l.phi[a.j])
    a.stream=runner(p,a.t,a.j,new_phase,v,a.travel,True)
    a.twist_out=p.departure*RAD*a.flip
    return a.stream

def response(a):
    """Blend the torso through both supports. Eyes may preview the exit
    before the hips can rotate. No shoulder pulls the planted hand off the rail."""
    r=a.r;t=a.t-a.d;p=a.p;v=a.catchV
    rapid=ease(v,1.82,4.28);y=a.root[:,1];c=a.stream
    d=a.lag;drop=getattr(a,'loss',.0)
    # Landing height, first load and handover are distinct events.
    times=[-.247,-.086,.0,.088,d+.062,d+.162,d+.29,d+.43]
    first=.888-.009*ease(p.height,.724,1.031)+.006*rapid
    load=.775-.013*rapid-.041*drop
    after=.778-.021*rapid-.047*drop
    mid=np.interp(-.086,t,y)+.044
    hit=np.clip((first-mid)/.094,-2.17,-.624)
    arrive=np.clip(.886*hit-.32,-2.44,-.87)
    heights=[np.interp(-.247,t,y),mid,first,load,after,.823,.871,.864]
    track=hermite(t,times,heights,[.0,.943*hit,arrive,-.232,.067,.739,-.023,.0])
    q=smoother(t,-.25,-.108)
    return_to_run=smoother(t,d+.091,d+.286)
    a.root[:,1]=mix(mix(y,track,q),c.root[:,1],return_to_run)
    # Do not change the horizontal route; allow a little occupancy
    # on the first support side then shift across to the second.
    side=knot(t,(-.221,.0),(-.051,.024),(.043,.019),(d+.026,-.028),(d+.229,.0),soft=.018,hz=a.hz)
    a.root[:,0]=mix(a.root[:,0],side,smoother(t,-.204,-.046))
    a.root[:,0]=mix(a.root[:,0],c.root[:,0],smoother(t,d-.071,d+.197))
    a.root[:,2]=mix(a.root[:,2],c.root[:,2],smoother(t,.035,d+.191))
    # Joint-specific timing. Early response in the swing arm, later
    # recovery in the spine. Preserve the existing support-side rhythm.
    weight=smoother(t,-.106,d+.154)
    for k in CORE:
        if k>35:continue
        shift=(.044 if k in (1,2,3,6,32)else .0)
        change=smoother(t,-.059+shift,d+.148+shift)
        r[k]=combine_rot(r[k],c.r[k],change)
    # Aim into the route the second leg is preparing to take, keeping
    # anticipatory head motion quiet while the palm is loaded.
    anticipation=smoother(t,-.269,.137)*(1.-smoother(t,.268,.831))
    move=limit(a.twist_out,-.95,.95,.055)*anticipation
    lift=smoother(t,-.16,.096)*(1.-smoother(t,d+.124,d+.409))
    tilt=([.206,.197,.248][a.idx]+.044*rapid+.109*drop)*lift
    head=smoother(t,-.227,.067)*(1.-smoother(t,.116,.439))
    for k,yp,xp in [(1,.089,.38),(2,.184,1.19),(3,.221,.90),(4,.287,.52),(5,.41,.10),
                   (6,.194,.84),(32,.194,.84)]:
        r[k]=ry(move*yp)@xyz(tilt*xp-(head*.048 if k==5 else .0),.0,.0)@r[k]
    a.heading=move

def arc(t,y,at,hz,takeoff,arrival,last):
    """Time-weighted monotone approach path between the free arc and capture."""
    lo=takeoff;hi=arrival
    begin=np.interp(lo,t,y)
    at=np.asarray(at)
    slope=np.interp(lo,t,np.gradient(smooth(y,hz*.022),t))
    exact=np.interp(hi,t,at)
    diff=(exact-begin)/(hi-lo)
    slope=diff*np.clip(slope/(diff if abs(diff)>.02 else 1.),0.,2.7)
    curve=hermite(t,[lo,hi],[begin,exact],[slope,last])
    return mix(mix(y,curve,smoother(t,lo-.019,lo+.044)),at,smoother(t,hi-.025,hi+.026))

def footprint(a,j):
    """The first ankle pivots about the ball of the foot, under the
    pelvis. The foot passing in front lands on the *next* normal stride."""
    t=a.t-a.d;hz=a.hz;p=a.p;r=a.r;d=a.lag
    v=a.catchV;fast=ease(v,1.93,4.27)
    side=1 if j==83 else -1
    end=a.stream.feet[side]
    hip=estimate(a.root,r,j)
    old=estimate(a.root,r,j+2)
    if side>0:
        # First, brief contact. Roll onto the toe earlier at high speed.
        lift=min(d+.03,.197-.073*fast)
        yaw0=.116+.029*fast+.077*a.heading
        htoe=knot(t,(-.231,.921),(-.052,.418),(.006,.126),(.044,.043),(lift-.021,.043),(lift+.078,.835),(lift+.145,1.248),soft=.018,hz=hz)
        pangle=knot(t,(-.216,1.051),(-.05,.471),(.009,.184),(.043,.152),(lift-.016,.514),(lift+.092,1.32),(lift+.156,1.413),soft=.019,hz=hz)
        sy,sz=rocker(pangle,htoe)
        anchor=V(.099+.021*fast,.0,a.travel-.102+.051*fast)
        target=anchor+mv(ry(yaw0),V(.0,sy,sz))
        # Let the foot arrive slightly toe first. Height and angle are
        # independent so a toe roll cannot advance the whole leg twice.
        rec=smoother(t,lift-.019,lift+.162)
        raw=combine(target,end['ank'],rec)
        earliest=-.232 if a.idx==0 else -.286
        z=arc(t,old[:,2],raw[:,2],hz,earliest,.0,.132)
        y=arc(t,old[:,1],raw[:,1],hz,earliest,.009,-.66)
        x=arc(t,old[:,0],raw[:,0],hz,earliest+.022,.011,.0)
        enter=smoother(t,earliest-.026,-.028)
        yRot=mix(yaw0,end['yaw'],rec)
        rot=ry(yRot)@xyz(mix(pangle,end['p'],rec))
        toe=ry(yRot)@xyz(mix(htoe,end['toe'],rec))
        off=mix(.16+.094*a.heading,end['pole'],rec)
        weight=smoother(t,earliest-.023,-.043)
        old0=earliest
    else:
        # The incoming foot is often already ahead of the landing hip.
        # Bring it down in one forward arc, not back into a run cycle.
        begin=d-.314 if a.idx==0 else d-.362
        dest=end['ank'].copy()
        ix=np.searchsorted(t,d+.067)
        # This early footprint needs only one deceleration. Preserve the
        # actual exit runner's roll, including changes in speed.
        arrive=d+.004
        sy,sz=rocker(end['p'],end['toe'])
        anchor=dest[ix]-mv(ry(end['yaw'][ix]),V(.0,sy[ix],sz[ix]))
        anchor[1]=.0
        choose=smoother(t,d-.032,d+.111)
        ahead=anchor+mv(ry(end['yaw']),V(.0,sy,sz))
        goal=combine(ahead,dest,choose)
        z=arc(t,old[:,2],goal[:,2],hz,begin,arrive,.19)
        x=arc(t,old[:,0],goal[:,0],hz,begin,arrive,.0)
        y=arc(t,old[:,1],goal[:,1],hz,begin,arrive,-.39)
        enter=smoother(t,begin-.016,d-.031)
        pangle=knot(t,(begin,.478),(-.012,.066),(d-.011,-.118),(d+.063,.0),soft=.024,hz=hz)
        ret=smoother(t,d-.062,d+.069)
        rot=ry(end['yaw'])@xyz(mix(pangle,end['p'],ret))
        toe=ry(end['yaw'])@xyz(mix(pangle,end['toe'],ret))
        off=mix(-.121+.119*a.heading,end['pole'],smoother(t,d-.023,d+.132))
        weight=smoother(t,begin-.042,d-.114)
        old0=begin
    foot=combine_rot(r[j+2],rot,enter)
    front=combine_rot(r[j+3],toe,enter)
    ankle=V(x,y,z)
    q=midpoints_from_foot(ankle,dict(j=j,foot=foot,toe=front))
    low=q[:,:,1].min(1)
    pressure=0 if side>0 else d
    # Soft approach and ground contact. Use neighbouring samples to
    # correct a brief negative clearance without a hinge in the knee.
    distance=t-pressure
    pad=.0018+1.19*np.maximum(.0,-distance-.01)**1.5*smoother(distance,-.165,-.077)
    shift=envelope(pad-low,hz*.021,.00136)
    ankle[:,1]+=shift
    release=(1.-smoother(t,d+.097,d+.363))
    target=combine(ankle,end['ank'],1.-release)
    minlen=.257
    maxlen=length(L[j+1])+length(L[j+2])-.006
    return dict(j=j,side=side,hip=hip,target=target,foot=foot,toe=front,weight=weight,
                heel=low+shift,hinge=off,l0=minlen,l1=maxlen,old0=old0)

def finish_legs(a):
    r=a.r;t=a.t-a.d;hz=a.hz
    feet=[footprint(a,j)for j in(69,83)]
    burden=[]
    for f in feet:
        delta=f['target']-f['hip']
        vertical=np.sqrt(np.maximum(.013,f['l1']**2-length(flat(delta))**2))
        active=(1.-ease(f['heel'],.014,.059))*f['weight']
        close=1.-smoother(t,a.lag+.072,a.lag+.283)
        burden.append(np.maximum(.0,-delta[:,1]-vertical)*active*close)
    move=envelope(np.maximum(*burden),.037*hz,.00124)
    move*=smoother(t,-.179,-.057)*(1.-smoother(t,a.lag+.112,a.lag+.31))
    a.root[:,1]-=move
    a.load=move
    for f in feet:
        j=f['j'];end=a.stream.r
        hip=estimate(a.root,r,j);delta=f['target']-hip
        reach=length(delta);d=unit(delta)
        dist=limit(reach,f['l0'],f['l1'],.010)
        # Smooth the available bend, particularly just before the toe
        # lands. Moving the toe a few millimetres is preferable to a pop.
        A,B=length(L[j+1]),length(L[j+2])
        theta=np.arccos(np.clip((dist**2-A*A-B*B)/(2.*A*B),-1.,1.))
        free=ease(f['heel'],.012,.084)
        opening=mix(theta,smooth(theta,.031*hz),.942*free)
        dist=np.sqrt(A*A+B*B+2*A*B*np.cos(opening))
        goal=hip+d*dist[:,None]
        turn=ry(f['hinge'])
        guide=mv(turn,EZ)
        knee,foot=bend_chain(hip,goal,guide,A,B)
        twist=ry(.71*f['hinge'])
        w=f['weight']
        transfer=smoother(t,a.lag+.114,a.lag+.317)
        for k,h in [(j,align(mv(twist,L[j+1]),knee-hip)@twist),
                (j+1,align(mv(twist,L[j+2]),foot-knee)@twist),(j+2,f['foot']),(j+3,f['toe'])]:
            value=combine_rot(r[k],h,w)if k<j+2 else h
            r[k]=combine_rot(value,end[k],transfer)
        f.update(out=foot,knee=knee)
    a.steps=feet
    a.l=a.stream
