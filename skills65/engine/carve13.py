"""M9. Distinguish a planted reversal from a running inside step.
The planted foot never switches after timing is solved. An explicit foot
selection is honored. The caller can request a different cut shape as well.
"""
from foothold13 import *
@dataclass
class Carve(Cushion):
    catch:float=.008
    force_forward:float=.387
    outer_recovery:float=.8
    angle_prep:float=.47
    roll_prepare:float=.18
    foot_at:float=.201
    turn_load:float=1.
    side:str='auto'
    sweep:float=.827
    cross_dead:float=.017

class MidStep(TravelPulse):
    def __init__(self,q,d,cfg):
        self.ctrl=cfg
        super().__init__(q,d)
    def stride_rate(self,rate,u):
        return rate
    def decode(self):
        d=self.cut;q=self.request;c=self.ctrl;hz=q.hz
        u=self.t-q.before-q.pause*.5
        rise=smoother(u,-.772,-.376)*(1.-smoother(u,.337,.702))
        v=d.fast
        rate=self.cad/120.
        fac=.79+.21*q.tempo
        bfast=ease(d.v,3.85,5.28)
        mid=(1.194+.427*v+.09*d.sharp+.047*bfast)*fac
        lead=-.054-.023*d.sharp-.035*q.pause if d.outside else c.catch
        bounce=np.exp(-.5*((u-.185)/.193)**2)
        land=np.exp(-.5*((u-lead)/(.079+.683*q.pause))**2)
        release=.182*bounce*d.sharp-.294*land*d.sharp
        if not d.outside:release=.046*bounce-.093*land
        v=mix(rate,(mid+release)/(1.+1.89*q.pause*land),rise)
        v=self.stride_rate(v,u)
        self.cad=v*120
        phase=integrate(v,self.t)
        self.phi=phase-np.interp(lead,u,phase)+c.foot_at+(.5 if d.land<0 else 0.)
        Timeline.decode(self)

def prep(q,model,b,*,leg_clock=MidStep):
    d=turn_parameters(q,model)
    if b.side in ('in','out'):
        d.outside=b.side=='out'
    elif b.side=='brake'and q.side=='auto':
        d.outside=True
    elif q.side=='auto':
        # The higher speed inner-foot sweep is useful only for a through
        # turn. For a reversal the pressure ankle takes the braking impulse.
        if abs(q.degrees)>=133. or q.pause:d.outside=True
        elif d.v>3. and abs(q.degrees)<=96.:d.outside=False
    d.land=-d.side if d.outside else d.side
    a=leg_clock(q,d,b)
    align_clock(a)
    u=d.u;n=q.hz;sharp=d.sharp
    p=np.exp(-.5*((u+.222)/.286)**2)*d.active
    band=np.exp(-.5*(u/.319)**2)*d.active
    early=(.022+.051*sharp)*p*(.4+.6*d.fast)
    late=(.021+.006*(1.-d.fast))*band
    upcoming=b.angle_prep*early
    shift=upcoming-late
    d.hip=np.interp(u+shift,u,d.hip)
    d.rib=np.interp(u+shift-.007*band,u,d.rib)
    d.neck=np.interp(u+shift-.026*band,u,d.neck)
    d.neck=d.hip+limit(d.neck-d.hip,-1.054,1.054,.076)
    a.h=d.hip;a.R=ry(a.h);a.heading=a.h;a.heading_slow=a.h
    a.heading_speed=np.gradient(a.h,a.t)
    a.root=a.path+mv(a.R,V(a.sway,0,a.depth))
    a.pose_lead=(d.rib-a.h)-.476*d.active*a.y['chest_yaw']
    a.gaze_lead=d.neck-a.h
    a.arms_turn=(d.rib-a.h)*.81
    # Distinct full body reactions to outward/directional support.
    approach=np.exp(-.5*((u+.237)/.17)**2)
    drive=np.exp(-.5*((u+.123)/.244)**2)
    d.dip+=d.fast*(.016+.035*sharp)*approach*q.drive
    d.dip*=b.turn_load
    d.dip+=.023*d.fast*(1.-sharp)*drive
    d.lateral+=d.side*(.013+.055*sharp)*d.fast*drive*q.lean
    d.lateral*=.829+.103*d.fast
    d.forward+=d.fast*(.083*smoother(u,-.079,.157)*(1.-smoother(u,.317,.662))-.14*sharp*p)
    d.roll=-.619*d.lateral
    a.arm_bank=.587*d.lateral*d.body
    a.ctrl13=b
    return a

def step_through(a,f,b):
    q=a.request;d=a.cut;s=f['s'];u=d.u
    sign=d.side
    forward=EZ
    normal=sign*EX
    dest=ry(d.curve)@EZ
    pdir=unit(q.speed*forward-q.exit*dest)
    pivot=s==d.land
    # Take the inner step further into the curve, then let the other foot
    # pass behind the planted shin. Move the stance by only one vector.
    t=a.t;h,z=rocker(f['p'],f['toe'])
    offset=V(z*np.sin(f['yaw']),h,z*np.cos(f['yaw']))
    contact=f['ank']-offset
    fixes=[]
    for i,j,k,at,point,ang,power in f['anchors13']:
        shift=EZ*.0;fast=d.fast
        scale=.497+.503*fast
        if pivot and abs(at)<.24:
            disp=point-a.path[k]
            zgoal=scale*(b.force_forward+.055*d.sharp)*d.steer
            sideways=.067+.055*d.sharp
            lead=(.061+.127*fast)*np.sin(abs(d.curve))
            extra=lead*mv(ry(a.h[k]),EZ)
            goal=EZ*zgoal-normal*sideways+extra
            gate=(.874+.061*fast)
            shift=(goal-disp)*gate
        elif not pivot and abs(at)<.484:
            before=at<0.
            shift=((.058*EZ-.031*normal) if before else (-normal*.034+.073*pdir))*(.8+.2*fast)
        shift*=np.array([1.,.0,1.])
        contact[i:j+1]+=shift
        fixes.append(shift)
    for k,(prev,nxt)in enumerate(zip(f['anchors13'],f['anchors13'][1:])):
        i,j=prev[1],nxt[0]
        if j<=i+1:continue
        phase=np.linspace(.0,1.,j-i+1)[1:-1]
        arch=np.sin(np.pi*phase)**2
        sl=slice(i+1,j)
        contact[sl]+=mix(fixes[k],fixes[k+1],smoother(phase)[:,None])
        if not pivot and prev[3]<0<nxt[3]:
            # Use a rounded inner arc with a lateral offset for knee clearance.
            start=contact[i];end=contact[j]
            route=mix(start,end,ease(phase,.106,.967)[:,None])
            reach=np.clip(length(end-start)*.196,.083,.242)
            side_arc=reach*arch[:,None]*pdir
            via=route+side_arc
            sidespace=mv(a.R[sl],EX)*(-sign*.089*arch)[:,None]
            via+=sidespace
            via[:,1]=contact[sl,1]
            contact[sl]=mix(contact[sl],via,b.outer_recovery*arch[:,None])
    f['ank']=contact+offset
    f['release13']=np.clip(f['release13'],.0,1.)

def line_of_support(a,feet,b):
    # Compute the clearance adjustment at one point in the leg's arc and
    # spread it smoothly over the surrounding swing. No instantaneous kicks.
    q=a.request;d=a.cut;w=a.window
    f0,f1=feet
    root=a.root;right=a.R[:,:,0]
    delta=mv(tr(a.R),f1['ank']-f0['ank'])
    frontal=abs(delta[:,2]);lateral=delta[:,0]
    gap=.147-.175*smoother(frontal,.12,.392)-lateral
    dz=delta[:,1]
    danger=1.-smoother(abs(dz),.142,.364)
    response=np.minimum(.29,.024*np.logaddexp(.0,gap/.024))*d.active*danger
    for f in feet:
        corr=np.zeros(len(a.t))
        for prev,nxt in zip(f['anchors13'],f['anchors13'][1:]):
            i,j=prev[1],nxt[0]
            if j<=i+1:continue
            sl=slice(i,j+1)
            phase=np.linspace(.0,1.,j-i+1)
            ah=np.sin(np.pi*phase)**2
            high=response[sl].copy()*ah**.31
            if high.max()<.002:continue
            z=phase[np.argmax(high)]
            peaked=ah*np.exp(-.5*((phase-z)/.28)**2)
            corr[sl]=(high.max()+b.cross_dead)*peaked/np.maximum(.67,np.max(peaked))
        f['ank']+=right*(corr*b.sweep*f['s'])[:,None]
    clear_swing(a,feet)

def locomote(a,b):
    q=a.request;d=a.cut;n=q.hz
    r={0:np.broadcast_to(ID,(len(a.t),3,3))}
    rp=ry(a.h+.392*a.y['hip_yaw'])@xyz(d.incline,.0,-.34*d.lateral+.33*a.y['hip_roll'])
    r[1]=blend(straight_hip(a),rp,d.active)
    feet=[foot_plan(a,s)for s in (-1,1)]
    for f in feet:
        support(a,f,b.brake)
        arc_support(a,f)
        if d.outside:relieve(a,f,b)
        else:step_through(a,f,b)
        settle_ankle(a,r[1],f,b)
        relieve_air(a,r[1],f,b)
    line_of_support(a,feet,b)
    vertical(a,feet,r[1])
    suit(a,r,feet)
    solve_legs(a,feet,r)
    a.feet=feet
    return r

def carve(params=None,debug=False,*,model=None,adjust=None):
    q=Redirect(**params) if isinstance(params,dict)else params or Redirect()
    b=adjust or Carve()
    a=prep(q,learned()if model is None else model,b)
    r=locomote(a,b)
    x=finish(a,r)
    return (x,a)if debug else x
