"""Deal with a fast last stride before stopping.
The old approach could reach the braking footprint with a second shoe rise.
Here we build one broad clearance impulse and start the reach earlier.
"""
from brace13 import *
from kin12 import EZ,EX
from scipy.interpolate import PchipInterpolator

@dataclass
class Strike(Pad):
    stop_trim:float=.408
    soft:float=.762
    height:float=.241
    delay:float=.011
    kneeGain:float=.681
    fore:float=.915

def line_stop(a,f,l,b):
    n=a.p.hz;s=f['s'];t=a.t
    for st in a.stops:
        r=st.before
        if r is None or s!=r.s:continue
        v=r.hi
        active=ease(v,2.117,4.111)
        if not active:continue
        # Determine release time from the preceding support. The measured
        # gait can switch from free to loaded at a different nominal phase.
        z=r.D
        ix=np.flatnonzero((z<-.66)&(z>-1.867)&(f['lock']>.616))
        if not len(ix):continue
        i=ix[-1]
        at=r.tm-.012+b.delay
        j=np.searchsorted(t,at)
        if i+int(.196*n)>=j or j>=len(t):continue
        sl=slice(i,j+1)
        span=t[j]-t[i]
        phase=np.clip((t[sl]-t[i])/span,0.,1.)
        alpha=np.sin(phase*np.pi)**2
        gate=smoother(phase,.0,.182)*(1.-smoother(phase,.77,1.))
        h=f['p'][sl]
        toe=f['toe'][sl]
        soft=b.soft*active
        # Shift the upper arc earlier and let it lower once. End height and
        # foot angle still refer to the actual rolling support, in world space.
        y,z0=rocker(h,toe)
        ground=f['ank'][sl]-mv(ry(f['yaw'][sl]),V(0.,y,z0))
        peak=np.clip(.327+.02*active,.312,.373)
        pu=PchipInterpolator([0.,peak,.82,1.],[0.,.5,.837,1.])(phase)
        wave=np.sin(pu*np.pi)**2
        desired=mix(ground[0,1],ground[-1,1],phase)+wave*(b.height+.021*(v-4.51))
        corrected=mix(ground[:,1],desired,soft*gate)
        # One path from toe-off to the new heel, including residual approach
        # velocity. Shift the centre smoothly rather than pinning two knees.
        e=mv(ry(st.h),EZ)
        start=ground[0]
        end=ground[-1]
        flight=phase*phase*(3-2*phase)
        flight=mix(flight,smoother(phase),.204)
        control=mix(start,end,flight[:,None])
        along=dot(control-ground,e)
        change=limit(along,-.179,.169,.017)*soft*gate*b.fore
        ground+=change[:,None]*e
        ground[:,1]=corrected
        # Dampen toe flutter at the top of the lift.
        hh=mix(h,smooth(h,n*.032),soft*gate*.712)
        pp=mix(toe,smooth(toe,n*.031),soft*gate*.712)
        h1,z1=rocker(hh,pp)
        f['ank'][sl]=ground+mv(ry(f['yaw'][sl]),V(0.,h1,z1))
        f['p'][sl]=hh;f['toe'][sl]=pp
        f['lift'][sl]=mix(f['lift'][sl],np.maximum(.0,ground[:,1]),gate*soft)
        f['explicit'][sl]=np.maximum(f['explicit'][sl],gate*soft)
        f['hold13']=np.zeros(len(t))
        f['hold13'][sl]=soft*gate

def strike_and_wait(a,b):
    cushion(a,b)
    feet=[shoe(a,s)for s in (-1,1)]
    for f,l in zip(feet,(69,83)):
        float_leg(a,f,a.brace13,b)
        line_stop(a,f,l,b)
    r={0:np.broadcast_to(ID,(len(a.t),3,3)),1:straight_hip(a)}
    vertical(a,feet,r[1])
    mean=smooth(a.y_info['desired'],a.p.hz*.108)
    aim=.885-a.low_hip
    a.y_info['desired']+=a.lean_w*limit(aim-mean,-.089,.082,.016)*.63
    match_load(a,feet,r,b)
    solve_legs(a,feet,r)
    a.feet=feet
    torso(a,r)
    response(a,r)
    arms(a,r)
    a.world=r
    return fixq(from_world(a.root,r)[a.window].copy())

def steady_stop(params=None,debug=False,*,model=None,adjust=None):
    q=Hold(**params)if isinstance(params,dict)else params or Hold()
    q.closed()
    if q.plan=='base':return course(q,debug)
    a=WaitMotion(q,templates()if model is None else model)
    x=strike_and_wait(a,adjust or Strike())
    if not np.isfinite(x).all():raise ArithmeticError('nonfinite strike')
    return (x,a)if debug else x
