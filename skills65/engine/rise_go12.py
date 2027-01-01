"""Step straight out of a supported posture. The trailing foot becomes
the first walking step. The body never has to pass through a standing idle."""
from lower12 import *
from contact_gait12 import stride_at
@dataclass
class RiseGo(Lower):
    sequence:str='up'
    speed:float=1.375
    distance_turn:float=.0
    after:float=2.39
    def closed(self):
        super().closed()
        assert self.sequence in ('up','both')
        assert .88<=self.speed<=4.241 and abs(self.distance_turn)<=78. and self.after>=1.12
        return self
def forward_link(a,req):
    t=a.t;hz=a.hz;v=a.v;low=a.load
    on=a.rise;up=a.spans[1]
    first=on+up*(.933 if a.knee else .996)
    now=round(first*hz)/hz
    dt=t-now
    angle=req.distance_turn*(-1. if req.lead_right else 1.)
    warm=np.clip(.329*req.speed+.743,.921,1.59)
    transition=max(.628,.279*abs(req.speed-warm)+.291)
    pace=[(-.293,warm),(.01,warm),(.382*transition,.455*req.speed+.545*warm),(transition,req.speed)]
    heading=[(-.24,.0),(.36,.433*angle),(min(req.after-.026,1.261),angle)]
    q=stride_at(dt,.004,warm,hz,req.seed+1731,angular=heading,rates=pace,arm=req.shoulder,life=req.life,style='mix')
    # Register one ground pivot before asking for a first landing.
    root=a.root.copy();r=a.r
    fk0=a.feet[0]
    i=int(np.argmin(abs(dt+.203)))
    off=fk0['ank'][i]-q.p[71][i]
    off[1]=0.
    fstep=np.clip(req.width*.5-.054,.006,.127)
    # Some clearance for a wide base on the approach to the loaded leg.
    lateral=fstep*EX
    adjust=1.-smoother(dt,-.18,.586)
    pathadd=off-lateral*adjust[:,None]*.292
    target=q.root+pathadd
    def rise_up(l,r0):return smoother((t-on)/up,l,r0)
    posmix=rise_up(.424 if a.knee else .596,1.098)
    # Clamp displacement while the knee is on the floor. The walking root
    # only takes over when it is already beyond the original support.
    ahead=target[:,2]-root[:,2]
    mask=posmix*(.44+.56*ease(ahead,-.208,.079))
    root[:,2]=blend(root[:,2],target[:,2],mask)
    root[:,0]=blend(root[:,0],target[:,0],rise_up(.376,1.119))
    root[:,1]=blend(root[:,1],target[:,1],rise_up(.638,1.134))
    rolling_start=max(-.532,min(-.347,-up*.501)) if not a.knee else max(-.607,min(-.469,-up*.585))
    if not a.knee:
        # The crouching base is not a rear lunge. Transfer pressure directly
        # onto the stationary leg, so the pelvis advances without recoiling.
        push=smoother(dt,rolling_start-.184,.028)
        root[:,0]-=.053*push*(1.-smoother(dt,-.153,.262))
        start=min(rolling_start-.094,-up*.716)
        stop=.071
        z0=np.interp(start,dt,root[:,2])
        z1=np.interp(stop,dt,target[:,2])
        w1=np.interp(stop,dt,np.gradient(target[:,2],t))
        # Continue the polynomial across the agreement window. Clamping
        # to the arrival position would pull the pelvis back for 3 frames.
        blendTime=(dt-start)/(stop-start)
        drive=smooth(blendTime**2*(3.-2.*blendTime)*(z1-z0)+z0+(stop-start)*(blendTime**3-blendTime**2)*w1,hz*.011)
        shift=smoother(dt,start-.135,start+.082)
        root[:,2]=blend(root[:,2],drive,shift*(1.-smoother(dt,stop-.051,stop+.127)))
    # In a faster launch the rear leg was still taking a walking
    # step. Maintain a single forward drive up to the next push. Fit
    # position and velocity on the two sides of the short catch window.
    build=ease(req.speed,1.938,3.453)
    if build>0.:
        begin=max(-.462,-.491*up)
        stop=.353
        z=root[:,2].copy()
        dz=np.gradient(z,t)
        z0,z1=np.interp([begin,stop],dt,z)
        v0,v1=np.interp([begin,stop],dt,dz)
        v0=np.clip(v0,.092,.827)
        v1=np.clip(v1,1.521,2.738)
        s=(dt-begin)/(stop-begin)
        fitted=z0+(z1-z0)*s*s*(3.-2.*s)+(stop-begin)*((1.-s)**2*s*v0+s*s*(s-1.)*v1)
        f=smoother(dt,begin-.092,begin+.117)*(1.-smoother(dt,stop-.108,stop+.087))
        root[:,2]=mix(z,fitted,f*build)
        arc=smoother(dt,begin,-.186)*(1.-smoother(dt,.157,.472))
        root[:,1]-=.036*build*arc
        if a.knee:
            # Initial touchdown should be flexed enough to keep driving,
            # even with the longer trailing-leg recovery from a kneel.
            root[:,1]-=.025*build*np.exp(-((dt+.004)/.136)**2)
        r[1]=ry(q.h)@xyz(.124*build*arc,.0,.0)@ry(-q.h)@r[1]
    rt=a.time_shift
    # Preparatory look and lean precede the arm exchange.
    for j in [1,2,3,4,5,6,32]:
        early=(.205 if j in [4,5]else (.114 if j in [2,3,6,32]else .0))
        r[j]=combine_rot(r[j],q.r[j],rise_up(.496-early,1.111-early))
    feet=[]
    for s,u in zip([-1,1],a.feet):
        j=leg(s);f=q.feet[s]
        stance=s==-1
        if stance:
            # During left support only the heel/toe angle changes.
            # Use the same placement until the gait cycle lifts this foot.
            use=smoother(dt,-.267,-.039)
            aim=q.p[j+2]+off
        else:
            use=rise_up(.587,.996)if a.knee else smoother(dt,rolling_start+.085,.019)
            aim=q.p[j+2]+off-.414*adjust[:,None]*lateral
        pitch=blend(u['p'],f['p'],use);toe=blend(u['toe'],f['toe'],use)
        yaw=blend(u['yaw'],f['yaw'],use)
        y,ds=rocker(pitch,toe)
        h0,d0=rocker(u['p'],u['toe'])
        h1,d1=rocker(f['p'],f['toe'])
        a0=u['ank']-V(np.sin(u['yaw'])*d0,h0,np.cos(u['yaw'])*d0)
        a1=aim-V(np.sin(f['yaw'])*d1,h1,np.cos(f['yaw'])*d1)
        pos=blend(a0,a1,use)
        # A swing begins as the front leg accepts weight. Lead with the
        # knee before the lower leg advances. Never place the trailing foot
        # at its old 'feet together' position on the way through.
        if not stance:
            h=rise_up(.343,.686)*(1.-rise_up(.716,.948))
            arc=.384 if a.knee else .248
            pos[:,2]+=arc*h*(aim[:,2]-u['ank'][:,2])*(1.-use)
            pos[:,1]+=h*(.018 if a.knee else .026)
            if not a.knee:
                # Plan the first swing to a future heel strike. No part of
                # the preceding cyclic swing is appropriate to a parallel base.
                foot_t=lin(dt,rolling_start,.006)
                travel=smoother(foot_t,.012,.974)
                air=np.sin(PI*foot_t)**2
                pivot=a1[np.argmin(abs(dt-.141))].copy()
                pivot[1]=0.
                z0=a0[0].copy()
                z0[1]=0.
                base=blend(z0,pivot,travel[:,None])
                base+=V(.031*air,.057*air,-.027*air)
                pos=blend(base,a1,smoother(dt,-.029,.172))
                roll=.336*np.exp(-((foot_t-.289)/.234)**2)*smoother(foot_t,.0,.212)
                ph=blend(u['p'],roll,smoother(foot_t,.0,.39))
                toe0=blend(u['toe'],.419*roll,smoother(foot_t,.0,.456))
                pitch=blend(ph,f['p'],smoother(foot_t,.53,.918))
                toe=blend(toe0,f['toe'],smoother(foot_t,.53,.918))
                y,ds=rocker(pitch,toe)
        ank=pos+V(np.sin(yaw)*ds,y,np.cos(yaw)*ds)
        pole=blend(u['pole'],q.h+f['pole'],use)
        z=dict(u);z.update(s=s,ank=ank,p=pitch,toe=toe,yaw=yaw,pole=pole)
        if 'custom_pole'in z:
            k=mv(ry(pole),EZ)
            z['custom_pole']=unit(blend(z['custom_pole'],k,use))
        feet.append(z)
    v0=a.root.copy()
    keep={j:r[j].copy()for j in (69,70,71,72,83,84,85,86)}
    pay=legs_from_anchors(root,r,feet,hz,min_angle=.118,soft=.069)
    release=rise_up(.192,.369);steady=rise_up(1.113,1.601)
    # Restore exactly the unmodified pose outside the join.
    a.root=blend(blend(v0,root,release),q.root+off,steady)
    for j in keep:
        r[j]=combine_rot(combine_rot(keep[j],r[j],release),q.r[j],steady)
    for s in (-1,1):
        j=wrist(s)-2;w=j+2
        # Shoulder travels through as the palm unweights the thigh.
        for b,d in [(j,-.092),(j+1,-.036)]:
            r[b]=combine_rot(r[b],q.r[b],rise_up(.386+d,.973+d))
        # Keep palm and spread of fingers attached to the forearm.
        hand=a.warm
        for b in range(j+2,j+18):
            rel0=tr(hand[par[b]])@hand[b]
            rel1=tr(q.r[par[b]])@q.r[b]
            r[b]=r[par[b]]@combine_rot(rel0,rel1,rise_up(.36,1.086))
    # The rise can stay inclined into acceleration. Keep the head
    # oriented ahead, and don't pitch both hands down with the chest.
    intent=ease(req.speed,1.33,3.683)
    launch=rise_up(.376,.839)*(1.-smoother(dt,.139,transition+.194))
    lift=launch*(.041+.258*intent)+.167*build*rise_up(.427,.736)*(1.-smoother(dt,.128,.463))
    for j in (2,3,4,5,6,32):
        gain={2:1.247,3:.978,4:.53,5:.242,6:1.001,32:1.001}[j]
        r[j]=ry(q.h)@xyz(lift*gain,.0,.0)@ry(-q.h)@r[j]
    # Soften the abrupt high angular rates where the cyclic arm changes
    # from the walking swing to the faster bent-elbow running action.
    relief=intent*smoother(dt,-.069,.091)*(1.-smoother(dt,.683,1.061))
    for j in (7,33):
        base={k:r[k]for k in range(j,j+18)}
        for k in (j,j+1):
            r[k]=combine_rot(r[k],soften(r[k],hz*.045),relief)
        for k in range(j+2,j+18):
            r[k]=r[par[k]]@tr(base[par[k]])@base[k]
    # Fold the elbow during the driving step. Preserve the wrist-to-
    # forearm transform, and release as the normal run swing takes over.
    advance=intent*rise_up(.40,.87)*(1.-smoother(dt,.065,.556))
    for side in (-1,1):
        w=wrist(side)
        theta=-advance*((.531 if side>0 else .734)-.042*np.cos(2.*PI*q.phase))
        turn=ry(q.h)@xyz(theta,.0,.0)@ry(-q.h)
        for k in range(w-1,w+16):r[k]=turn@r[k]
    a.first=now;a.target=q;a.origin=off;a.debt=pay
    a.feet=feet
    a.events[-1]=['第一步',now]
    a.events.append(['接上步态',min(t[-1],now+transition)])
def rise_go(cfg,debug=False):
    p=RiseGo(**cfg)if isinstance(cfg,dict)else cfg
    p=p.closed()
    base={k:v for k,v in p.__dict__.items()if k in Lower.__dataclass_fields__}
    if p.lead_right:base['gaze']=-p.gaze
    base['lead_right']=False
    x,a=lower(Lower(**base),True)
    a.warm={k:v.copy()for k,v in a.r.items()}
    forward_link(a,p)
    a.p=p
    result=fixq(from_world(a.root,a.r))
    if p.lead_right:result=mirror(result)
    assert np.isfinite(result).all()
    return (result,a)if debug else result

