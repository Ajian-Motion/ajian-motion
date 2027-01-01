"""M9 refinement. Fit a short support clock around the dominant plant and
let the free leg travel directly between the two new floor anchors.
The direction of intent already enters the last approach step."""
from plant13 import *
class TransferClock(TravelPulse):
    def decode(self):
        d=self.cut;q=self.request;hz=q.hz
        u=self.t-q.before-q.pause*.5
        active=smoother(u,-.769,-.363)*(1.-smoother(u,.336,.743))
        fast=d.fast
        # The reference interval between the cross-steps shrinks with
        # approach speed, but allow extra time for a deliberately held pivot.
        rate=self.cad/120.
        factor=.82+.18*q.tempo
        mid=(1.217+.408*fast+.096*d.sharp)*factor
        lead=-.054-.023*d.sharp-.035*q.pause
        release=np.exp(-.5*((u-.218)/.188)**2)
        hold=np.exp(-.5*((u-lead)/(.066+.64*q.pause))**2)
        desired=mid+.185*release*d.sharp-.341*hold*d.sharp
        desired=desired/(1.+1.89*q.pause*hold)
        v=mix(rate,desired,active)
        self.cad=v*120
        phase=integrate(v,self.t)
        self.phi=phase-np.interp(lead,u,phase)+.201+(.5 if d.land<0 else 0.)
        Timeline.decode(self)
def prepare_transfer(q,model):
    d=turn_parameters(q,model)
    a=TransferClock(q,d)
    align_clock(a)
    u=d.u;sharp=d.sharp
    p=np.exp(-.5*((u+.248)/.288)**2)*d.active
    # The eyes start to seek the exit while the last inside foot still
    # takes weight. Do not force the trajectory yaw to change with them.
    early=(.031+.055*sharp)*p*(.72+.28*d.fast)
    prev=d.hip
    d.hip=np.interp(u+early,u,d.hip)
    d.rib=np.interp(u+early*1.104,u,d.rib)
    d.neck=np.interp(u+early*1.38,u,d.neck)
    d.neck=d.hip+limit(d.neck-d.hip,-1.005,1.005,.067)
    a.h=d.hip;a.R=ry(a.h);a.heading=a.h;a.heading_slow=a.h
    a.heading_speed=np.gradient(a.h,a.t)
    a.root=a.path+mv(a.R,V(a.sway,0,a.depth))
    a.pose_lead=(d.rib-a.h)-.476*d.active*a.y['chest_yaw']
    a.gaze_lead=d.neck-a.h
    a.arms_turn=(d.rib-a.h)*.786
    d.dip+=d.fast*(.015+.041*sharp)*np.exp(-.5*((u+.241)/.175)**2)*q.drive
    d.lateral+=d.side*(.032+.063*sharp)*d.fast*np.exp(-.5*((u+.162)/.239)**2)*q.lean
    d.forward+=d.fast*(.083*smoother(u,-.081,.15)*(1.-smoother(u,.31,.664))-.102*sharp*p)
    d.roll=-.657*d.lateral
    a.arm_bank=.683*d.lateral*d.body
    return a

def contact_frames(a,f):
    t=a.t;n=a.request.hz;d=a.cut
    lock=f['lock'];z=lock>.705
    starts=np.flatnonzero(np.diff(np.r_[False,z].astype(int))>0)
    ends=np.flatnonzero(np.diff(np.r_[z,False].astype(int))<0)
    return [(i,j)for i,j in zip(starts,ends)if j-i>.038*n]
def arc_support(a,f):
    # Re-evaluate the landing target against the same path. At the
    # centre of a stop, the acceleration vector is more informative than
    # the travel heading about the direction of the planted foot.
    c=a.cut;q=a.request;s=f['s'];t=a.t;n=q.hz;u=c.u
    h,z=rocker(f['p'],f['toe'])
    points=f['ank']-V(z*np.sin(f['yaw']),h,z*np.cos(f['yaw']))
    initial=points.copy()
    lead=s*c.side<0
    past=f['time']
    forward=np.array([.0,.0,1.]);exit=ry(c.curve)@forward
    desired=unit(q.speed*forward-q.exit*exit)
    rows=contact_frames(a,f)
    stamps=[]
    for i,j in rows:
        mid=(i+j)//2
        x=float(past[mid])
        spot=np.median(points[i:j+1],axis=0);spot[1]=0.
        influence=float(1.-smoother(abs(x),.315,.811))
        # The trailing foot is brought inside the previous footprint.
        # A longer pressure arm is needed only when reversing direction.
        extra=(.039+.117*c.sharp)*c.fast*np.exp(-.5*((x+.057)/.339)**2)
        extra*=.718 if s==c.land else 1.
        lateral=(.033+.057*c.sharp)*c.fast*np.exp(-.5*((x+.067)/.353)**2)
        lateral*=1. if s!=c.land else .317
        shift=extra*desired+lateral*s*mv(ry(a.h[mid]),EX)
        spot+=shift*influence
        # Keep each ankle within reach of the estimated moving hip.
        # Clamp once per stance, never independently at every frame.
        if influence>.0:
            refs=a.path[i:j+1]+a.R[i:j+1,:,0]*s*.071
            d=spot[None,:]-refs
            dist=length(flat(d))
            height=.843-.041*c.fast-c.dip[i:j+1]
            cap=np.sqrt(np.maximum(.046,(LEG*.963)**2-(height-.101)**2))
            err=dist-cap
            k=int(np.argmax(err))
            if err[k]>.0:spot-=unit(d[k]) * min(.178,err[k]*.881*influence)
        yaw0=float(np.median(f['yaw'][i:j+1]))
        stamps.append((i,j,mid,x,spot,yaw0,influence))
    f['anchors13']=stamps
    # A support segment uses one footprint. Round the ankle pitch through
    # the ball of the foot, allowing the heel to leave ahead of the toe.
    ref_yaw=f['yaw'].copy();target=f['yaw'].copy()
    move=initial.copy();correction=f['lift'].copy()
    for i,j,mid,x,spot,yaw0,weight in stamps:
        move[i:j+1]=spot
        target[i:j+1]=yaw0
        correction[i:j+1]=.0
    for (p0,i,b0,time0,a0,az0,power0),(j,p1,b1,time1,a1,az1,power1) in zip(stamps,stamps[1:]):
        if max(power0,power1)<.0001 or j<=i+1:continue
        sl=slice(i,j+1)
        x=np.linspace(0.,1.,j-i+1)
        # The support ankle rolls forward, then the toe clears the floor.
        # A cubic path has no velocity discontinuities at contact.
        arch=np.sin(np.pi*x)**2
        z=ease(x,0.,1.)
        center=(time0+time1)*.5
        small=(1.-smoother(abs(center),.104,.376))*c.sharp
        alpha=mix(z,smoother(x),.381+.244*small)
        delta=a1-a0
        length0=length(delta)
        across=s*(.048+.055*small+.025*c.fast)*arch
        curve=mv(a.R[sl],EX)*across[:,None]
        source=a0+alpha[:,None]*delta+curve
        # Preserve a little of the free-leg arc from the running model.
        keep=(.31-.236*small)*arch
        source=mix(source,initial[sl],keep[:,None])
        # Smoothly distribute the toe orientation through the swing,
        # rather than rotating the heel on a planted plane.
        target[sl]=az0+(az1-az0)*smoother(x,.043,.932)
        bias=-.083-.076*c.fast+.129*small
        shifted=np.clip(x-bias*4*x*(1.-x),0.,1.)
        pulse=np.sin(np.pi*shifted)**2
        height=.055+.066*c.fast+.054*ease(length0,.47,1.35)
        height*=1.-.354*small
        correction[sl]=mix(arch*initial[sl,1],pulse*height,.596)
        source[:,1]=correction[sl]
        move[sl]=source
    weight=smoother(u,-.783,-.407)*(1.-smoother(u,.366,.724))
    weight*=.827+.156*c.sharp
    new=mix(initial,move,weight[:,None])
    ang=ref_yaw+wrap(target-ref_yaw)*weight
    f['pole']+=.643*(ang-ref_yaw)*c.body
    f['yaw']=ang
    f['lift']=mix(f['lift'],correction,weight)
    _,roll=rocker(f['p'],f['toe'])
    f['ank']=new+V(roll*np.sin(ang),h,roll*np.cos(ang))
    f['explicit']=np.maximum(f['explicit'],.825*weight)
def run_transfer(a):
    q=a.request;d=a.cut
    r={0:np.broadcast_to(ID,(len(a.t),3,3)),1:straight_hip(a)}
    rp=ry(a.h+.392*a.y['hip_yaw'])@xyz(d.incline,.0,-.34*d.lateral+.33*a.y['hip_roll'])
    r[1]=blend(r[1],rp,d.active)
    feet=[foot_plan(a,s)for s in (-1,1)]
    for f in feet:
        support(a,f,1.018)
        arc_support(a,f)
    clear_swing(a,feet)
    vertical(a,feet,r[1])
    suit(a,r,feet)
    solve_legs(a,feet,r)
    a.feet=feet
    torso(a,r);shoulder(a,r,d.active)
    pump(a)
    arms(a,r)
    a.world=r
    x=fixq(from_world(a.root,r)[a.window].copy())
    if q.alignment:
        from action12 import orient_world
        x=orient_world(x,q.alignment)
    if not np.isfinite(x).all():raise ArithmeticError('Nonfinite transfer')
    f=feet[0 if d.land<0 else 1]
    main=min(f['anchors13'],key=lambda row:abs(row[3]+.065))
    a.events[1][1]=float(a.t[main[0]])
    return x
def quick(params=None,debug=False,*,model=None):
    q=Redirect(**params)if isinstance(params,dict)else params or Redirect()
    a=prepare_transfer(q,model)
    x=run_transfer(a)
    return (x,a)if debug else x
