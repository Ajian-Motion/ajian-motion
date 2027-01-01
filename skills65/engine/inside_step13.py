"""Follow the free ankle around the main support and carry momentum into the exit.
This is a lower-body controller. No per-route poses or mocap are loaded at inference.
"""
from quickplant13 import *
from feet12 import soft_envelope
from dataclasses import dataclass
@dataclass
class Balance:
    brake:float=.73
    plant:float=.89
    converge:float=.687
    return_foot:float=.721
    end_power:float=.57
    caution:float=.662
    carry:float=.669
    sweep:float=1.
    pivot:float=.61
    load:float=1.
    side:str='brake'

def reach_soft(a,r,f,b):
    # At full stride the freely swinging ankle should give before the pelvis
    # is forced down. Fit a C1-shortening field in the direction of travel.
    q=a.request;c=a.cut;s=f['s'];n=q.hz
    l,r_=(69,71)if s<0 else(83,85)
    hip=a.root+mv(r,L[l])
    target=.841-.038*c.fast-c.dip
    delta=f['ank']-hip
    required=np.maximum(.0,target+.004-delta[:,1])
    reach=(LEG-.024)**2
    radius=np.sqrt(np.maximum(.053,reach-required**2))
    radial=length(flat(delta))
    excess=.019*np.logaddexp(.0,(radial-radius+.021)/.019)
    can_shift=1.-smoother(f['lock'],.1,.885)
    w=c.active*can_shift
    # A broad response on the approach avoids a little dip before the main plant.
    shrink=np.minimum(.19,smooth(excess,n*.047)+.418*excess)*b.caution
    f['ank']-=unit(delta*[1.,0.,1.])*(shrink*w)[:,None]

def relieve(a,f,b):
    # Predict the inside ankle trajectory relative to the changing direction
    # of support. Stance stays locked. Do not swap limbs or slide a planted leg.
    q=a.request;d=a.cut;s=f['s'];n=q.hz;u=d.u
    out=s==d.land
    v0=V(0.,0.,q.speed);v1=ry(d.curve)@V(0.,0.,q.exit)
    axis=unit(v0-v1)
    front=mv(a.R,EZ);right=mv(a.R,EX)
    h,z=rocker(f['p'],f['toe'])
    offset=V(z*np.sin(f['yaw']),h,z*np.cos(f['yaw']))
    points=f['ank']-offset
    intervals=f['anchors13']
    shifts=[]
    for i,j,mid,at,point,angle,influence in intervals:
        # Prefer a compact footprint when moving slowly; at higher speeds aim
        # the pressure ankle into the braking vector, not away from the root.
        x=axis
        dist=dot(point-a.path[mid],x)
        fast=d.fast
        if out:
            near=1.-smoother(abs(at+.072),.077,.302)
            goal=(.208+.064*d.sharp+(.146+.083*d.sharp)*fast)*(.947+.049*q.drive)*d.steer
            amount=(goal-dist)*near*b.plant
            # Prioritize the nearby foot, otherwise preserve the approach stride.
            shift=x*amount
        else:
            towards=(.107+.048*d.sharp)*(.74+.26*fast)*b.return_foot
            amount=towards*np.exp(-.5*((at-.075)/.251)**2)
            shift=x*amount
        shifts.append(shift*influence)
    for row,sh in zip(intervals,shifts):
        i,j=row[:2]
        points[i:j+1]+=sh
    for e,(prev,nxt) in enumerate(zip(intervals,intervals[1:])):
        i,j=prev[1],nxt[0]
        if j<=i+1:continue
        phase=np.linspace(.0,1.,j-i+1)[1:-1]
        sl=slice(i+1,j)
        points[sl]+=mix(shifts[e],shifts[e+1],smoother(phase)[:,None])
        w=np.sin(np.pi*phase)**2
        if not out and prev[3]<.0<nxt[3]:
            # Recover the back foot while the body turns over the other foot.
            # The pressure leg is never pushed through the swinging knee.
            demand=.069+.157*d.sharp+.059*d.fast
            rb=axis*(demand*b.converge*w)[:,None]
            # Follow the shorter inside arc while retaining knee clearance.
            post=(.027+.051*d.sharp)*b.end_power
            rb-=front[sl]*(post*w)[:,None]
            points[sl]+=rb
        elif out and not d.outside:
            # If explicitly held to the inside, roll the stance to the other leg earlier.
            points[sl]+=right[sl]*(s*.12*smoother(abs(d.curve),1.,2.1)*d.active[sl]*w)[:,None]
    f['ank']=points+offset
    f['release13']=np.clip(f['release13'],0.,1.)

def separate(a,feet,b):
    # Also check order during the crossing. The standard short-range rule is
    # insufficient when the other foot is far in front of a loaded shin.
    c=a.cut;u=c.u;n=a.request.hz
    r=a.R[:,:,0]
    free=[np.clip((1.-f['lock'])*ease(f['release13'],.05,.89),.0,1.)for f in feet]
    delta=mv(tr(a.R),feet[1]['ank']-feet[0]['ank'])
    ref=.143-.139*smoother(abs(delta[:,2]),.17,.55)
    excess=.008*np.logaddexp(.0,(ref-delta[:,0])/.008)
    total=np.maximum(.52,free[0]+free[1])
    for f,w in zip(feet,free):
        k=smooth(np.minimum(.247,excess/total),.042*n)
        gap=w*k*f['s']*b.sweep*c.active
        f['ank']+=r*gap[:,None]
    clear_swing(a,feet)

def lower(a,r,b):
    q=a.request;c=a.cut;u=c.u;n=q.hz
    # Hip socket rotation opens the leg before the chest reaches its new heading.
    rp=ry(a.h+.392*a.y['hip_yaw'])@xyz(c.incline,.0,-.34*c.lateral+.33*a.y['hip_roll'])
    r[1]=blend(straight_hip(a),rp,c.active)
    feet=[foot_plan(a,s)for s in (-1,1)]
    for f in feet:
        support(a,f,b.brake)
        arc_support(a,f)
        relieve(a,f,b)
        reach_soft(a,r[1],f,b)
    separate(a,feet,b)
    vertical(a,feet,r[1])
    suit(a,r,feet)
    solve_legs(a,feet,r)
    a.feet=feet

def finish(a,r):
    q=a.request;d=a.cut
    torso(a,r);shoulder(a,r,d.active)
    pump(a);arms(a,r)
    a.world=r
    x=fixq(from_world(a.root,r)[a.window].copy())
    if q.alignment:
        from action12 import orient_world
        x=orient_world(x,q.alignment)
    if not np.isfinite(x).all():raise ArithmeticError('Nonfinite motion')
    f=a.feet[0 if d.land<0 else 1]
    main=min(f['anchors13'],key=lambda row:abs(row[3]+.065))
    a.events[1][1]=float(a.t[main[0]])
    return x

def fit_pressure(q,model,b):
    plan=turn_parameters(q,model)
    if q.side=='auto' and b.side=='brake':
        side='out' if abs(q.degrees)>58. or q.speed>=2.95 else 'auto'
    elif b.side in ('out','in'):side=b.side
    else:side=q.side
    a=prepare_transfer(replace(q,side=side),model)
    a.request=q
    c=a.cut;n=q.hz;u=c.u
    c.dip*=b.load
    return a
def balanced(params=None,debug=False,*,model=None,adjust=None):
    q=Redirect(**params)if isinstance(params,dict)else params or Redirect()
    b=adjust or Balance()
    a=fit_pressure(q,learned()if model is None else model,b)
    r={0:np.broadcast_to(ID,(len(a.t),3,3))}
    lower(a,r,b)
    x=finish(a,r)
    return (x,a)if debug else x
