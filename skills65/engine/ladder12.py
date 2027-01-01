"""S4 | run onto a ladder, climb, pass the crest and continue.
One common phase clock locates support events. The measured periodic field
provides weight shift, upper-body coordination and nominal lift patterns.
AC02, metres, degrees at the boundary."""
from rung_field12 import *
from reach12 import *
from contact_gait12 import stride_at
from blocks12 import box,ledges
from kin12 import ground,sole_area,basis

@dataclass
class Ladder:
    rungs:int=8
    spacing:float=.301
    cadence:float=133.
    speed:float=3.22
    exit_speed:float=1.235
    approach:float=0.
    departure:float=0.
    first_right:bool=False
    take_second:bool=False
    handrail:bool=True
    before:float=1.63
    after:float=2.11
    life:float=.842
    arm:float=1.
    hz:int=60
    seed:int=884
    def closed(self):
        if self.rungs!=int(self.rungs) or not 5<=self.rungs<=32:raise ValueError('rungs between 5 and 32')
        assert .243<=self.spacing<=.348
        if self.take_second and (self.speed<2.58 or self.spacing>.324 or self.rungs<6):
            raise ValueError('a raised plant requires a running entry, six or more rungs and a spacing under 0.325 m')
        if not self.handrail and (self.rungs<7 or self.take_second):
            raise ValueError('top-edge bracing requires seven or more steps and a standard entry')
        assert 82.<=self.cadence<=169.
        assert .87<=self.speed<=4.776 and .873<=self.exit_speed<=3.32
        assert abs(self.approach)<=65. and abs(self.departure)<=97.
        assert 1.21<=self.before<=10. and 1.5<=self.after<=10.
        assert 0.<=self.life<=1.19 and .74<=self.arm<=1.24 and 30<=self.hz<=120
        return self

def ladder_scene(n,rise,lo,hi,w0,w1,deck=.132,grip=.259,first=0.):
    H=n*rise
    s=ledges([deck],[0.,H],lo,hi,width=max(w0,w1),last=(0.,w1),first=(.0,w0),name='垂直攀梯')
    edge=[.456,.621,.56];cap=[.81,.631,.416]
    # A narrow side handle on either side of the top opening.
    for sign in [-1,1]:
        v=sign*grip
        s['blocks']+=[box([v,.5*(H+.74),.0],[.037,H+.74,.048],edge),
            box([v,H+.744,.113],[.037,.039,.273],edge),box([v,H+.374,.222],[.037,.74,.043],edge),
            box([v,.042,.005],[.058,.084,.069],cap)]
    for k in range(1,n+1):
        level=k*rise+first
        s['blocks'].append(box([.0,level-.015,.0],[grip*2,.032,.054],cap))
    s['ladder']=dict(pitch=float(rise),rungs=int(n),yTop=float(H))
    return s
def start_climb(p):
    p=p.closed();base=int(p.take_second);n=int(p.rungs)-base;h=p.spacing;H=(n+base)*h;hz=p.hz
    interval=60./p.cadence
    rng=np.random.default_rng(p.seed+11383)
    # Plan foot events with slightly more space for the last long step.
    flight=np.arange(n)
    sprint=ease(p.speed,1.65,3.72)
    first_rate=1.-.119*sprint
    durations=interval*(1.+np.clip(rng.normal(0.,.022,n-1),-.038,.04)*p.life)
    if n>=10:
        # Sustained effort develops over several strokes. Group the
        # timings so the two arms and feet all respond to the same push.
        at=(np.arange(n-1)+.5)/(n-1)
        gather=.52+.129*np.tanh(rng.normal())
        effort=.158*np.exp(-((at-gather)/.136)**2)-.124*np.exp(-((at-.315)/.172)**2)
        effort+=.064*np.exp(-((at-.104)/.111)**2)-.08*np.exp(-((at-.822)/.098)**2)
        durations*=1.+(effort-effort.mean())*p.life
    durations[0]*=first_rate*(.853 if base else 1.)
    durations[-2]+=.059
    durations[-1]=.282+.671*interval
    events=np.r_[.0,np.cumsum(durations)]
    D=events[-1]
    t=np.arange(-round(p.before*hz),round((D+p.after)*hz)+1)/hz
    u=PchipInterpolator(np.r_[events[0]-durations[0],events,events[-1]+durations[-1]],np.arange(-1,n+1))(np.clip(t,-durations[0],D+durations[-1]))
    # End phases are unwrapped. This preserves swing velocity where the
    # approach gait still contributes to the hand and foot.
    u=np.where(t<0,t/durations[0],np.where(t>D,n-1+(t-D)/durations[-1],u))
    before=p.speed
    f=-1. if p.first_right else 1.
    run=before>1.837
    v0=np.clip(1.703+.217*before,2.01,2.77)if run else np.clip(.68*before+.299,.86,1.33)
    pin=.484 if run else .51
    if base:pin=.695;v0=2.51+.156*before
    e=stride_at(t,pin,before,hz,p.seed,origin=(0.,.0,-.261),angular=((-1.188,f*p.approach),(-.35,.0)),
                rates=((-1.076,before),(-.571,.712*before+.288*v0),(-.14,v0)),arm=p.arm,life=p.life)
    out=p.exit_speed
    fast=out>=1.84
    v1=1.276 if fast else min(1.174,out)
    late_phase=(-.021 if not fast else -.024)+(.5 if n%2 else 0.)
    depth=.327+.046*ease(out,1.09,2.47)
    rate=((.103,v1),(.643,out)) if fast else ((.219,v1),(1.058,out))
    l=stride_at(t-D,late_phase,out,hz,p.seed+475,origin=(.0,H,.0),
                angular=((.313,.0),(1.418,f*p.departure)),rates=rate,arm=p.arm,life=p.life,style='mix'if fast else None)
    if fast:
        # The grounded first stride is shorter than a running step. Start
        # organising the arm swing early, using the exact same phase the legs
        # will arrive at, without forcing the pelvis to travel faster.
        drive=stride_at(t-D,float(np.interp(.379,t-D,l.phase)%1.),
             max(2.17,out),hz,p.seed+475,angular=((.313,.0),(1.418,f*p.departure)),
             rates=((.142,2.17),(.686,max(out,2.105))),arm=p.arm,life=p.life)
        dt0=t-D
        c=np.interp(.381,dt0,l.phase-drive.phase)
        shift=(c-round(c))/np.gradient(drive.phase,dt0)
        blend=swing_weight(dt0,-.368,-.106,.426,.829)
        for bone in [3,4,5]+list(range(6,25))+list(range(32,51)):
            if bone not in l.r:continue
            basis=drive.r[bone]
            seek=sample(dt0,basis.reshape(len(dt0),9),dt0+shift).reshape(-1,3,3)
            weight=.543 if bone in (3,4,5) else .919
            l.r[bone]=combine_rot(l.r[bone],near_rotation(seek),blend*weight)
    side=-1 if n%2 else 1
    axis=leg(side)+2
    dz=depth-np.interp(.113,t-D,l.p[axis][:,2])
    l.root[:,2]+=dz
    for key in l.p:
        if key!=0:l.p[key][:,2]+=dz
    style=np.tanh(rng.normal(size=3))*.204*p.life
    dynamic,raw=rung_field(u,interval,h,strength=.958,variation_seed=style)
    if n>=10:
        stretch=1.+.154*p.life*time_noise(u,rng,2.33,1.)
        dynamic[:,0]*=np.clip(stretch,.778,1.24)
        shift=time_noise(u,rng,2.79,.017*p.life)
        dynamic[:,2]+=np.clip(shift,-.027,.027)
        gaze=np.clip(time_noise(u,rng,2.31,.075*p.life),-.153,.149)
        for k in (2,3,4,5,6,32):
            raw[k]=xyz(gaze*(.88 if k==5 else .363),0.*u,.368*gaze)@raw[k]
    return SimpleNamespace(p=p,n=n,base=base,f=f,h=h,H=H,hz=hz,period=interval,events=events,sprint=sprint,t=t,u=u,d=D,
        e=e,l=l,delta=dz,end_leg=side,rng=rng,field=dynamic,raw=raw)
def blend_out(a,x,y):
    return np.where((a.t<.5*a.d).reshape((-1,)+(1,)*(x.ndim-1)),x,y)
def swing_weight(t,near,begin,end,far):
    return smoother(t,near,begin)*(1.-smoother(t,end,far))
def climb_body(a):
    t=a.t;h=a.h;u=a.u;n=a.n;D=a.d;hz=a.hz
    p=a.p;e=a.e;l=a.l;w=t-D;dyn=a.field;zero=t*0.
    # Position the body relative to the currently active rung pair.
    mid=V(.914*dyn[:,0],(u+1+a.base)*h+dyn[:,1]+.039-(h-.299)*.226,.67*dyn[:,2]-.111)
    # Brake into the first support, then nudge the chest away from the bars.
    phase=smoother(t,-.354,.051)
    z=np.interp(-.33,t,e.root[:,2])
    contact=hermite(t,[-.33,-.121,.065,.31],[z,-.465,-.324,-.383],[np.interp(-.33,t,np.gradient(e.root[:,2],1./hz)),1.49,.0,.0])
    handoff=smoother(t,-.363,-.233)*(1.-smoother(t,.104,.369))
    mid[:,2]=mix(mid[:,2],contact,handoff)
    y0=np.interp(-.34,t,e.root[:,1])
    plant=.794+.646*(h-.30)
    entry=hermite(t,[-.338,-.194,-.044,.061,.39],[y0,plant-.042,plant+.006,plant+.039,h+.721],[-.32,.0,.306,.339,h/a.period])
    if not p.take_second:
        mid[:,1]=mix(mid[:,1],entry,1.-smoother(t,-.042,.32))
    pre=smoother(t,-.324,-.18)
    if p.speed<=1.84:
        # A slow approach lowers onto one leg over its whole support
        # interval. It must not inherit the short braking pulse of a run.
        load_y=.829+.567*(h-.296)
        ywalk=hermite(t,[-.535,-.32,-.111,.031,.32],
            [.883,.856,load_y-.011,load_y+.003,h+.665],[-.044,-.18,.0,.228,.53])
        mid[:,1]=mix(ywalk,mid[:,1],smoother(t,-.012,.317))
        pre_y=smoother(t,-.543,-.228)
        mid[:,1]=mix(e.root[:,1],mid[:,1],pre_y)
    if p.take_second:
        # A running entry can place the first foot one rung higher.
        # Bring the preceding ground contact forward in time, so there
        # is one clear push and a brief flight up to the ladder.
        goal=2.*h+.548
        incoming=hermite(t,[-.604,-.429,-.339,-.24,.013,.103,.361],
          [.87,.764,.724,.85,goal,goal+.023,goal+h*.794],[.126,-.525,0.,1.87,.252,.42,h/a.period])
        mid[:,1]=mix(incoming,mid[:,1],smoother(t,.038,.286))
        pre=smoother(t,-.548,-.368)
        z0=np.interp(-.419,t,e.root[:,2])
        launch=hermite(t,[-.419,-.217,-.051,.054,.32],[z0,-.889,-.429,-.326,-.379],
            [np.interp(-.419,t,np.gradient(e.root[:,2],1./hz)),3.244,1.752,.0,.0])
        mid[:,2]=mix(e.root[:,2],launch,smoother(t,-.42,-.317))
        mid[:,2]=mix(mid[:,2],-.359+.59*(dyn[:,2]+.365),smoother(t,.107,.341))
    if p.speed<=1.84:
        mid[:, (0,2)]=combine(e.root[:,(0,2)],mid[:,(0,2)],pre)
    else:mid=combine(e.root,mid,pre)
    if p.speed>1.84 and not p.take_second:
        # Approach on one velocity-matched arc. Joining a prescribed point
        # to the existing gait in the last 100 ms can accelerate on approach.
        start=-.456
        v=np.interp(start,t,np.gradient(e.root[:,2],1./hz))
        init=np.interp(start,t,e.root[:,2])
        law=hermite(t,[start,.054,.309],[init,-.33,-.377],[v,.0,.0])
        w0=swing_weight(t,start,start+.116,.102,.316)
        mid[:,2]=mix(mid[:,2],law,w0)
        low=.789+.49*(h-.30)
        soft=hermite(t,[start,-.333,-.186,.057,.271],
                 [.88,.845,low-.008,low+.042,h+.682],[.0,-.643,.0,.33,h/a.period])
        mid[:,1]=mix(mid[:,1],soft,swing_weight(t,-.489,-.267,-.079,.182))
    # The hip reaches the crest between the last footholds. Looking and
    # leaning into the exit before either foot has crossed is important.
    q0=-a.period*.915
    start=min(-.462,q0)
    y=t[0]*0.
    mZ=np.interp(.435,w,l.root[:,2])
    out_z=hermite(w,[start,-.275,-.099,.033,.435],
        [-.365,-.324,-.178,.009,mZ],[.0,.389,1.267,1.399,np.interp(.435,w,l.rate)if p.exit_speed>=1.84 else p.exit_speed])
    # Start the crest at the height carried by the last real support.
    # An absolute pre-crest height introduced an unwanted second dip on
    # short rungs. Carry the velocity across the change in elevation.
    blend_from=a.events[-2]-D-.079
    init=float(np.interp(blend_from,w,mid[:,1]))
    vi=float(np.clip(np.interp(blend_from,w,np.gradient(mid[:,1],1./hz)),.113,1.017))
    hinge=blend_from*.51
    landing=a.H+.552
    half=.461*init+.539*landing-.013
    out_y=hermite(w,[blend_from,hinge,-.024,.15,.439],[init,half,landing,a.H+.694,a.H+.852],
             [vi,np.clip((landing-init)/(-blend_from),.294,.748),.602,.856,.011])
    mid[:,2]=mix(mid[:,2],out_z,smoother(w,start-.186,start+.178))
    mid[:,1]=mix(mid[:,1],out_y,smoother(w,blend_from,blend_from+.126))
    mid[:,0]=mix(mid[:,0],a.end_leg*.043+zero,smoother(w,-.312,.026))
    root=combine(mid,l.root,smoother(w,.171,.511))
    a.root=root;a.mid=mid
    a.r={0:e.r[0]}
    at=smoother(t,-.587,-.023)
    nextdir=RAD*p.departure*a.f
    advance=swing_weight(w,-.779,-.055,.057,.641)
    incline=swing_weight(w,-.639,-.132,-.026,.448)
    arm_scale=p.arm
    for k in CORE:
        r0=blend_out(a,e.r[k],l.r[k])
        m=a.raw[k].copy()
        if k in [1,2,3,4,5,6,32]:
            phase={1:(-.339,.029,.098,.493),2:(-.45,-.016,.133,.484),3:(-.486,-.018,.128,.468),
                   4:(-.606,-.056,.072,.464),5:(-.719,-.133,.018,.526)}.get(k,(-.476,-.039,.126,.471))
            tilt={1:.291,2:.463,3:.385,4:.258,5:.139}.get(k,.349)
            yaw0={1:.0,2:.0,3:.028,4:.11,5:.232}.get(k,.025)
            if k in (4,5):
                # Gaze anticipates the next rung and the platform edge.
                m=xyz(-.26+.407*advance,.0,.0)@m
            m=ry(yaw0*advance*nextdir)@xyz(tilt*incline,.0,.0)@m
            boost=smoother(t,phase[0],phase[1])*(1.-smoother(w,phase[2],phase[3]))
        elif k in (7,8,9,33,34,35):
            slow=p.speed<=1.84
            boost=smoother(t,-.696 if slow else -.429,-.142 if slow else -.151)*(1.-smoother(w,-.37,.057))
        else:boost=smoother(t,-.36,-.091)*(1.-smoother(w,.083,.395))
        if k in (9,35):
            # Transport the wrist with its forearm until a grip is established.
            neutral=blend_out(a,tr(e.r[k-1])@e.r[k],tr(l.r[k-1])@l.r[k])
            offset=tr(a.raw[k-1])@m
            a.r[k]=a.r[k-1]@soften(combine_rot(neutral,offset,boost),.023*hz)
        else:a.r[k]=soften(combine_rot(r0,m,boost),.023*hz)
def tread_phase(a,s):
    u=a.u
    last=a.n-1
    first=float(s>0)
    final=last-2 if s==a.end_leg else last-1
    ph=np.clip(u,first-.97,final)
    nxt=2.*np.ceil((ph-first)/2.)+first
    rel=ph-nxt
    life=smoother(rel,-.933,-.038)*(nxt>first)
    q=first+0.*u
    level=np.where(nxt>first,nxt-2.+2.*life,q)
    arc=(nxt>first)*(np.sin(np.pi*life)**2)
    swing=(nxt>first)*np.sin(np.pi*life)
    lead=(level+1.+a.base)*a.h
    return level,swing,arc,lead

def stair_marker(o,r,ank):
    return ground({ank:o,ank+1:o+mv(r[ank],L[ank+1])},r,ank)
def climb_foot(a,s):
    r=a.r;p=a.p;u=a.u;t=a.t;D=a.d;hz=a.hz;n=a.n;h=a.h
    w=t-D;sgn=s
    j=leg(s);k=j+2;zero=0.*t
    level,swing,arc,y=tread_phase(a,s)
    e=a.e;l=a.l
    first=(s<0)
    last=(s==a.end_leg)
    if first:
        enter=smoother(t,-.418 if a.p.speed<1.84 else -.341,-.016)
        ob=enter
        entry=0.
    else:
        enter=smoother(u,.006,.974)
        ob=smoother(t,-.12,.021)
        entry=a.events[1]
    # During rung push, open the ankle and keep the ball pressed into
    # the same rung until the knee begins its ascent.
    q=u-level
    push=ease(q,.602,1.147)
    # The last stroke stops at the deck and changes directly to a stride.
    if last:
        leave=smoother(w,-min(.618,a.period*.907+.114),-.006)
        unload=smoother(w,-.381,-.128)
        final=.0
    else:
        leave=smoother(w,-.024,.423 if p.exit_speed<1.84 else .332)
        unload=smoother(w,.105,.282)
        final=.466
    pole=np.arctan2(np.sin(.293*s)+.06*s*arc,np.cos(.293*s)+zero)
    yaw1=s*(.104+.061*swing)
    roll=.018+.173*push+.51*swing
    roll+=.11*(1.-enter)+.178*(1.-leave)*unload
    leg_phase=enter
    fwd=smoother(t,-.481,-.063)if first else smoother(t,-.053,entry-.093)
    if p.take_second and not first:fwd=smoother(t,-.093,entry-.083)
    back=leave
    if last:back=smoother(w,-.127,.094)
    else:back=smoother(w,.017,.287 if p.exit_speed<1.84 else .212)
    foot_rot=ry(yaw1)@xyz(roll,zero,zero)
    toes=ry(yaw1)@xyz(.722*roll,zero,zero)
    for q0,pose in ((k,foot_rot),(k+1,toes)):
        r[q0]=combine_rot(combine_rot(e.r[q0],pose,fwd),l.r[q0],back)
    sole=V(s*(.092+.036*swing),y+.021*swing,.012-.134*swing)
    marker=stair_marker(np.zeros_like(sole),r,k)[:,2]
    center=sole-marker
    early=e.p[k];late=l.p[k]
    # A front foot gets above the rung before moving in. No supplementary
    # impulse, heel strike, or independent restart at the base.
    if first:
        trail=.426 if p.take_second else .435 if p.speed<=1.84 else .32
        blend=smoother(t,-trail,-.014)
        offset=V(zero+.011*s,.079*np.sin(blend*np.pi),-.026*np.sin(blend*np.pi))
        inleg=combine(early,center,blend)+offset
    else:
        # Sample only the ankle release at the last loaded instant;
        # suppress the succeeding ground swing which now belongs on the ladder.
        released=-.335 if p.take_second else -.195 if p.speed>1.84 else -.254
        # Keep a single ball support through roll-off. Retaining a frozen
        # ankle in world space used to touch the ground twice as it rotated.
        markers=stair_marker(e.p[k],e.r,k)
        pin=sample(t,markers[:,2],[released])[0]
        local=stair_marker(np.zeros_like(sole),r,k)
        stick=pin-local[:,2]
        stick[:,1]=.0024-local[:,:,1].min(1)
        start=combine(early,stick,smoother(t,released-.031,-.256 if p.take_second else -.107))
        enter=smoother(t,-.243 if p.take_second else -.088,entry-.023)
        inleg=combine(start,center,enter)
        inleg[:,1]+=.125*np.sin(enter*np.pi)
        inleg[:,2]-=.019*np.sin(enter*np.pi)
        inleg[:,0]+=s*.06*np.sin(enter*np.pi)
        if p.take_second:
            # Remaining behind the pelvis is part of the aerial stride.
            # Retire the floor support exactly once and let the foot
            # swing relative to the hip as soon as it leaves the floor.
            pivot=smoother(t,-.273,.78*entry)
            q0=smoother(t,-.237,entry*.923)
            hip=estimate(a.root,r,j)
            swing_z=knot(t,(-.34,-.19),(-.21,-.458),(-.085,-.432),(.016,-.271),(.57*entry,.076),(entry,.261),soft=.035,hz=hz)
            swing_y=knot(t,(-.342,-.734),(-.237,-.68),(-.124,-.555),(-.01,-.486),(.481*entry,-.365),(entry,-.462),soft=.032,hz=hz)
            moving=hip+V(.054+.09*np.sin(q0*np.pi),swing_y,swing_z)
            lifted=combine(early,moving,smoother(t,-.337,-.235))
            inleg=combine(lifted,center,smoother(t,.013,entry-.019))
    if last:
        # First step over the edge. Arc over the final rung, then keep
        # the planted heel position from the outgoing walking system.
        toe=sample(w,late,[.114])[0]
        blend=smoother(w,-a.period-.087,.014)
        extension=combine(toe+np.zeros_like(late),late,smoother(w,-.088,.157))
        out=combine(inleg,extension,blend)
        top=smoother(w,-.473,-.204)
        base=out[:,1];at=smoother(w,-.577,-.276)*(1.-smoother(w,-.228,-.066))
        out[:,1]+=at*np.maximum(.0,a.H+.199-base)
        out[:,0]+=s*.054*np.sin(blend*np.pi)**2
        out[:,2]-=.149*np.sin(blend*np.pi)**2
        # Settle the first foot once. Approach from above the lip.
        above=stair_marker(out,r,k)[:,:,1].min(1)-a.H
        path=knot(w,(-.371,.139),(-.23,.108),(-.11,.073),(-.057,.029),(.0,.004),(.141,.004),soft=.019,hz=hz)
        soft=swing_weight(w,-.426,-.197,.147,.269)
        out[:,1]+=(path-above)*soft
        if not p.handrail:
            # A shelf rather than upright handles calls for opening the
            # leading knee and drawing the foot back before crossing.
            out[:,0]+=s*.133*swing_weight(w,-.652,-.292,-.222,.051)
            zret=knot(w,(-.65,.0),(-.465,-.095),(-.348,-.164),
                   (-.246,-.061),(-.144,-.004),(-.074,.0),soft=.027,hz=hz)
            out[:,2]+=zret
            out[:,1]-=.143*swing_weight(w,-.514,-.367,-.339,-.172)
    else:
        roll=smoother(w,-.103,.033)
        turn=smoother(w,-.045,.162)
        running=p.exit_speed>1.84
        close=.317 if running else .328
        # Raise the trailing foot behind the top rung while the first
        # leg is still in flight, then send it forward with the next step.
        finish=smoother(w,.004,close)
        lag=combine(inleg,late,finish)
        ahead=sample(w,late[:,2],[close])[0]
        v1=np.interp(close,w,np.gradient(late[:,2],1./hz))
        anchor=sample(w,inleg[:,2],[-.144])[0]
        z=hermite(w,[-.148,-.032,.077,close],[anchor,anchor-.039,-.133,ahead],[.0,-.55,.74,v1])
        lag[:,2]=mix(lag[:,2],z,swing_weight(w,-.151,-.086,close-.054,close))
        pre=stair_marker(lag,r,k)[:,:,1].min(1)-a.H
        arc=hermite(w,[-.086,.043,.144,close+.015],[-h,-.11,.114,.059],[.0,2.66,.0,-.294])
        lag[:,1]+=swing_weight(w,-.109,-.055,.192,close+.041)*(arc-pre)
        out=lag
    # When transferring weight to the platform, both heel and toe must
    # pass the edge. Borrow lift gradually, preserving filtered velocities.
    pts=stair_marker(out,r,k)
    edge=smoother(pts[:,:,2],.080,.109)
    need=((a.H+.007-pts[:,:,1])*edge).max(1)
    pay=envelope(need,.046*hz,.002)*smoother(w,-.57,-.17)
    out[:,1]+=pay
    base0=pts[:,:,1].min(1)
    out[:,1]+=envelope(.002-base0,.032*hz,.001)
    on=enter*(1.-leave)
    twist=mix(mix(e.feet[s]['pole'],pole,fwd),l.feet[s]['pole'],back)
    yaw=mix(mix(e.feet[s]['yaw'],yaw1,fwd),l.feet[s]['yaw'],back)
    return dict(s=s,j=j,k=k,ank=out,phase=level,pole=twist,contact=on,arc=arc,yaw=yaw,extra=pay,
        enter=enter,leave=leave,shoulder=sole,early=fwd,late=back,first=first,last=last)
def climb_solve_legs(a):
    r=a.r;feet=[climb_foot(a,s)for s in [-1,1]]
    # Stretch controls apply to a loaded leg only when it helps the weight
    # shift. A free foot is allowed to cut the corner in flight.
    delta=[]
    for f in feet:
        j=f['j'];hip=estimate(a.root,r,j)
        v=hip-f['ank'];x=length(L[j+1]);y=length(L[j+2])
        reach=x+y-.0061
        allowable=np.sqrt(np.maximum(.082,reach*reach-length(flat(v))**2))
        excess=v[:,1]-allowable
        delta.append(excess)
    raw=np.maximum(*delta)
    pay=envelope(raw,.061*a.hz,.002)
    pay*=smoother(a.t,-.508,-.184)*(1.-smoother(a.t-a.d,.28,.604))
    a.root[:,1]-=pay;a.pay=pay
    for f in feet:
        j=f['j'];s=f['s'];ank=f['ank']
        hip=estimate(a.root,r,j)
        v=ank-hip
        x=length(L[j+1]);y=length(L[j+2])
        reach=limit(length(v),.241,x+y-.004,.006)
        tip=hip+unit(v)*reach[:,None]
        hint=mv(ry(f['pole']),EZ)
        if a.p.take_second:
            hinge=mv(ry(f['pole']),EX)
            hint=combine(hint,unit(cross(unit(v),hinge)),swing_weight(a.t,-.466,-.33,.061,.194))
        side=mv(ry(f['pole']),EX)
        if not a.p.handrail and s==a.end_leg:
            # Keep the projected knee pole away from a singularity when
            # the thigh passes through horizontal during the high step.
            w=a.t-a.d
            swing=swing_weight(w,-.787,-.419,-.166,.062)
            plane=unit(cross(unit(v),mv(ry(f['pole']),EX)))
            external=unit(plane+1.32*s*EX+.08*EZ)
            hint=unit(combine(hint,external,swing))
        knee,out=bend_chain(hip,tip,hint,x,y)
        # Keep the external rotation from the climb field, but orient the
        # knee joint in relation to the actual bent-leg plane.
        twist=ry(f['pole']*.71)
        for k,ray in [(j,knee-hip),(j+1,out-knee)]:
            prior=align(mv(twist,L[k+1]),ray)@twist
            r[k]=prior
        f.update(actual=out,knee=knee)
    a.feet=feet
def grip_targets(a,s):
    h=a.h;u=a.u;n=a.n;D=a.d;t=a.t;w=t-D
    # On one side, the palm is still loaded as the foot below it arrives.
    # The opposite hand frees and reaches for a higher support.
    first=0 if s<0 else 1
    # Keep the next support within a reachable shoulder envelope even
    # on wide-spaced ladders where rounding up costs a whole rung.
    gap=int(np.clip(np.floor(1.331/h),4,5))
    base=1+first+gap+a.base
    n+=a.base
    prior=base-2
    offset=0.
    if a.n>=10:
        phase=np.interp(u,a.events*0.+np.arange(a.n),a.events/a.period)-u
        offset=np.clip(.248*phase,-.079,.083)*swing_weight(u,.17,1.98,a.n-3.71,a.n-1.98)
    load=np.clip(u+.055-first+offset,-1.,n+1.)
    if first==0:
        # At the base, reach directly rather than searching for a lower
        # grip below the waist.
        load=np.maximum(load,.995)
    wave=np.ceil(load/2.)
    a0=load-2*(wave-1)
    top=prior+2*wave
    low=top-2
    # k=0 on the left as foot one lands. Ramp to rung one plus the offset.
    a0=np.where(wave==0,2.,a0)
    def grip(heights):
        grip_above=heights>=n
        y=np.where(grip_above,a.H+np.clip((heights-n)*h-.008,.026,.613),heights*h)
        rail=np.where(grip_above,.26,.128)
        return V(s*rail,y+.007,np.where(grip_above,-.002,-.007)),grip_above*1.
    v0,h0=grip(low)
    v1,h1=grip(top)
    amount=smoother(a0,.047,.853)
    space=np.sin(amount*np.pi)
    pos=combine(v0,v1,amount)
    arc=space*ease(length(v1-v0),.047,.328)
    pos+=V(.031*s*arc,.034*arc,-.087*arc)
    rail=mix(h0,h1,amount)
    # Once on the side handle slide up slightly, then release it on the
    # way out. No last-minute lift to a fictitious rung over the exit.
    return pos,arc,rail,top
def lip_body(a):
    # Without a rail the chest must reach the edge early. Work relative
    # to the incoming steps, not to fixed times from the end of the film.
    h=a.h;last=a.n-1
    t=a.t;w=t-a.d;u=a.u;z=t*0.;hz=a.hz
    prep=smoother(u,last-4.05,last-1.33)*(1.-smoother(w,-.348,.013))
    close=smoother(u,last-3.59,last-1.614)*(1.-smoother(w,-.307,.15))
    lead=smoother(u,last-3.57,last-1.021)*(1.-smoother(w,.0,.566))
    release=smoother(u,last-2.948,last-.938)*(1.-smoother(w,.106,.652))
    a.root[:,2]+=.072*prep
    a.root[:,1]-=.035*close+.046*lead
    # Use the shoulder on the shelf first, keep the far hand braced
    # while the leading hip rises. Feet continue the same vertical rhythm.
    a.root[:,0]+=(.064*prep-.071*release)*a.end_leg
    h0=knot(w,(-.83,1.0),(-.553,.898),(-.147,.701),(.103,.845),(.427,1.092),soft=.053,hz=hz)
    loop=lead*h0
    profile={1:.837,2:1.128,3:.928,4:.611,5:.44,6:.956,32:.956}
    for j,amount in profile.items():
        bias=loop*(.11 if j in (1,2,3)else -.064)*a.end_leg
        if j in (4,5):bias+=a.p.departure*a.f*RAD*.247*swing_weight(w,-.468,.133,.195,.578)
        weight=loop if j in (1,2,3,4,5)else .96*loop
        a.r[j]=ry(bias)@xyz(amount*weight,z,-.071*a.end_leg*lead)@a.r[j]
    a.close=lead
def lip_grip(a,s):
    last=a.n-1;hz=a.hz;u=a.u;t=a.t;w=t-a.d
    goal,arc,rail,rung=grip_targets(a,s)
    begin=0 if s<0 else 1
    # The first (last) usable rung depends on arm reach. Before running
    # out of rungs reach onto the lip, keeping the other hand in place.
    gap=int(np.clip(np.floor(1.331/a.h),4,5))
    ceiling=last-gap
    event=begin+2.*np.ceil((ceiling-begin)*.5)
    touch=event+.82
    high=smoother(u,touch-.852,touch+.134)
    y=a.H+.017
    top=s==a.end_leg
    z=.071 if top else .113
    x=.234 if top else .249
    # Walk the supporting hand from the outer lip to a point slightly
    # deeper into the shelf, before the upper body passes over the palms.
    df=smoother(u,last-2.631,last-1.389)
    grip=V(s*(x+.031*df),y+.024*(1.-df),z+(.142 if top else .087)*df)
    side=high
    segment=smoother(u,touch-.712,touch-.216)
    arc=arc*(1.-segment)+.667*np.sin(np.pi*high)
    goal=combine(goal,grip,high)+V(0.*u,.077*np.sin(np.pi*high),-.086*np.sin(np.pi*high))
    long=unit(combine(V(.018*s+0.*t,.8-.14*arc,.713+0.*t),
                      V(.037*s+0.*t,.14+0.*t,.95+0.*t),smoother(u,touch-.735,touch-.066)))
    down=unit(combine(V(.031*s+0.*t,-.59+0.*t,.835+0.*t),
                      V(.047*s+0.*t,-.943+0.*t,-.103+0.*t),smoother(u,touch-.714,touch+.011)))
    hold=hand_orientation(s,long,down)
    # Wrist is allowed to unload when the leg can carry weight. A soft
    # angular cap takes precedence over forcing a palm to exact contact.
    free=a.root+V(s*.231+0.*t,.161+0.*t,.462+0.*t)
    depart=-.319 if top else -.228
    lift=smoother(w,depart,depart+.582)
    change=smoother(w,depart+.21,depart+.644)
    off=hand_orientation(s,V(-s*.053+0.*t,-.483+0.*t,.934+0.*t),
                           V(-.72*s+0.*t,-.467+0.*t,.0*t))
    hand=combine_rot(hold,off,change)
    goal=combine(goal,free,lift)
    emit=smoother(w,depart+.19,depart+.688)
    active=smoother(t,-.53 if s<0 else -.439,.09 if s<0 else .016)*(1.-emit)
    vec=.575*mv(a.raw[wrist(s)-2],unit(L[wrist(s)-1]))+.61*s*EX-.41*EY-.32*EZ
    guide=combine(vec,V(.663*s+0.*t,-.387+0.*t,-.948+0.*t),high)
    guide=combine(guide,V(.396*s+0.*t,-.766+0.*t,-.477+0.*t),lift)
    return goal,hand,guide,active,np.clip(arc+lift,.0,1.),rail,rung,high
def simple_top(stage):
    top=stage['ladder']['yTop']
    stage['blocks']=[b for b in stage['blocks'] if not (.245<abs(b['c'][0])<.28 and b['c'][1]>top)]
    for b in stage['blocks']:
        if .245<abs(b['c'][0])<.28 and b['size'][1]>top:
            b['size'][1]=round(top,6)
            b['c'][1]=round(top/2.,6)
    stage['ladder']['handles']=False
    return stage
def climb_arm(a,s):
    j=wrist(s)-2;w=j+2;U=a.u;t=a.t;r=a.r;hz=a.hz;dt=t-a.d
    goal,arc,side,rung=grip_targets(a,s)
    up=s<0
    slow=a.p.speed<=1.84
    reach=smoother(t,(-.64 if up else -.53) if slow else (-.53 if up else -.439),.09 if up else .016)
    leads=(s==a.end_leg)
    drop=smoother(dt,.041 if leads else .129,.468 if leads else .397)
    transfer=smoother(dt,-.628,-.253)
    end_grip=V(.26*s+0.*t,.746+a.H+0.*t,.017+(.18 if leads else .114)*smoother(dt,-.558,-.226))
    goal=combine(goal,end_grip,transfer)
    # Unweight, lift over the rail and leave a clear path for the thigh.
    # A straight rotation blend from a loaded palm to free swing would
    # cut down through the rail, then arrive early in the running gesture.
    off=-.192 if leads else -.118
    release=smoother(dt,off,off+.391)
    free=a.root+V(.219*s+0.*t,(.25 if leads else .232)+0.*t,(.435 if leads else .34)+0.*t)
    flight=np.sin(release*np.pi)
    goal=combine(goal,free,release)+V(-s*.019*flight,.049*flight,.054*flight)
    arc=arc*(1.-transfer)+release*.737
    contact=reach*(1.-drop)
    long,normal=palm_directions(s,a.raw[w])
    # Curl the fingers over a horizontal rung. The rail extending above
    # the platform is vertical and requires a different neutral palm.
    direction=unit(combine(V(-.05*s+0.*t,.807-.15*arc,.697+.064*arc),
                           V(.066*s+0.*t,.227-.499*ease(dt,-.558,.08),.91+0.*t),side))
    palm=unit(combine(V(-.03*s+0.*t,-.608+0.*t,.778+0.*t),
                           V(.914*s+0.*t,-.226+0.*t,.287+0.*t),side))
    flat_support=smoother(dt,-.754,-.252)
    # Palm rests on the top handle, fingers point over it as weight moves
    # toward the deck. Pull the forearm outwards before releasing.
    direction=unit(combine(direction,V(.018*s+0.*t,-.287+0.*t,.93+0.*t),flat_support))
    palm=unit(combine(palm,V(.234*s+0.*t,-.937+0.*t,-.212+0.*t),flat_support))
    hand=hand_orientation(s,direction,palm)
    raised=hand_orientation(s,V(.03*s+0.*t,-.18+0.*t,.92+0.*t),V(-.618*s+0.*t,-.787+0.*t,.0*t))
    hand=combine_rot(hand,raised,smoother(dt,off+.011,off+.331))
    upper=mv(a.raw[j],unit(L[j+1]))
    aim=.589*upper+.578*EX*s-.472*EY-.274*EZ
    aim=combine(aim,V(.934*s+0.*t,-.372+0.*t,-.721+0.*t),smoother(dt,-.722,-.386))
    aim=combine(aim,V(.546*s+0.*t,-.84+0.*t,-.44+0.*t),smoother(dt,off+.011,off+.263))
    ledge=False
    if not a.p.handrail:
        goal,hand,aim,contact,arc,side,rung,ledge=lip_grip(a,s)
    extension=.637 if a.p.handrail else .637+.24*ledge
    arm=contact_arm(a.root,r,s,goal,hand,aim,contact,hz,flexion=.53,extension=extension,deviate=.303,bend=.228,fade=.008,relative_hand=True)
    for k,span in ((j,.03),(j+1,.042),(w,.043)):
        r[k]=combine_rot(r[k],near_rotation(smooth(r[k],span*hz)),swing_weight(t,-.656,-.392,a.d+.268,a.d+.501))
    direction=unit(mv(r[j+1],L[w]))
    r[w]=wrist_cap(s,direction,r[w],.524,extension-.005,.298)
    curl=.207+.827*contact*(1.-.911*arc)
    if not a.p.handrail:curl=mix(curl,.14,ledge*swing_weight(t,-1.,.0,a.d-.166,a.d+.243))
    hand_target={w:r[w]};fingers(hand_target,w,s,curl)
    move=swing_weight(t,-.589,-.178,a.d+.053,a.d+.452)
    for k in range(w+1,w+16):
        src=blend_out(a,tr(a.e.r[par[k]])@a.e.r[k],tr(a.l.r[par[k]])@a.l.r[k])
        val=tr(hand_target[par[k]])@hand_target[k]
        r[k]=r[par[k]]@combine_rot(src,val,move)
    return dict(side=s,goal=goal,travel=arc,rail=side,rung=rung,reach=contact,hold=contact*(1.-arc),info=arm)

def climb(cfg,debug=False):
    p=Ladder(**cfg)if isinstance(cfg,dict)else cfg
    a=start_climb(p);t=a.t;hz=a.hz
    climb_body(a)
    if not p.handrail:lip_body(a)
    climb_solve_legs(a)
    a.hands={s:climb_arm(a,s)for s in (-1,1)}
    edge=swing_weight(t,-.807,-.538,a.d+.397,a.d+.746)
    for k in a.r:
        if k==0:continue
        prev=blend_out(a,a.e.r[k],a.l.r[k])
        a.r[k]=combine_rot(prev,a.r[k],edge)
    x=fixq(from_world(a.root,a.r))
    if p.first_right:x=mirror(x)
    a.scene=ladder_scene(a.n+a.base,a.h,float(np.min(x[:,2])-1.9),float(np.max(x[:,2])+1.95),float(np.max(abs(x[t<0.,0]))*2+2.25),float(np.max(abs(x[t>a.d,0]))*2+2.98))
    if not p.handrail:simple_top(a.scene)
    a.absolute=t.copy()
    a.t=t-t[0]
    a.onset=-t[0];a.crest=a.onset+a.d
    assert np.isfinite(x).all() and x.shape==(len(t),207)
    return (x,a)if debug else x

