"""Shared action primitives. World-space frames, soft stance, arm and
torso controls. Ground is +Y, actor +Z, anatomical right +X.
"""
from dataclasses import dataclass,replace
from types import SimpleNamespace
from phase12 import *
from kin12 import fk,yaw,blend,expv,rotvec,smoother,EX,EY,EZ,cross
from body12 import arm_axis,ray,hand_basis,fingers
from feet12 import bend_chain,rocker,soft_envelope,smoother_min,solve_legs
from scipy.interpolate import CubicHermiteSpline
def envelope(x,width,eps=.0017):
    # Smooth only positive constraint violations. Using a moving local
    # offset inside log-sum-exp of arbitrary negative free-leg distances
    # can pull the pelvis down even when an ankle has spare reach.
    from scipy.ndimage import maximum_filter1d
    ramp=eps*np.logaddexp(.0,x/eps)
    kernel=1+2*max(1,round(.743*width))
    dec=smooth(maximum_filter1d(ramp,kernel,mode='nearest'),width*.517)
    return dec+.41*eps*np.logaddexp(0.,(x-dec)/(.41*eps))
def knot(t,*pairs,soft=0.,hz=60.):
    pos,y=zip(*pairs)
    z=np.asarray(y)
    x=np.asarray(pos)
    if np.any(np.diff(x)<=0.):raise ValueError('chronology of controls')
    curve=PchipInterpolator(x,z)
    v=curve(np.clip(t,x[0],x[-1]))
    return smooth(v,hz*soft)
def hermite(t,x,y,d):
    return CubicHermiteSpline(x,y,d)(np.clip(t,x[0],x[-1]))
def combine(a,b,w):return mix(a,b,np.asarray(w)[...,None])
def sagittal(f):
    return np.arctan2(f[:,2],-f[:,1])
def wrist(side):
    return 9 if side<0 else 35
def leg(side):return 69 if side<0 else 83
def name(side):return 'l_'if side<0 else'r_'
def estimate(root,r,j):
    j=int(j);p=root.copy()
    while j>1:
        p+=mv(r[par[j]],L[j]);j=par[j]
    return p
def combine_rot(a,b,t):
    # Enforce a temporally consistent branch around a half-turn.
    delta=rotvec(tr(a)@b)
    high=length(delta)>PI-1.05
    if np.any(high[1:]&high[:-1]):
        for i in np.flatnonzero(high[1:]&high[:-1])+1:
            alt=delta[i]-2*PI*unit(delta[i])
            if length(alt-delta[i-1])<length(delta[i]-delta[i-1]):delta[i]=alt
    return a@expv(delta*np.asarray(t)[...,None])
def soften(rotation,sigma):
    # Gaussian denoising on the local tangent. No conversion to phase-wrapped Euler angles.
    if sigma<.075:return rotation
    x=smooth(rotation,sigma)
    return rotation@expv(np.column_stack([(tr(rotation)@x)[:,i,j]-(tr(rotation)@x)[:,j,i] for i,j in [(2,1),(0,2),(1,0)]])*.5)
def spine(h,pitch,hip_pitch,hip_yaw=0.,twist=0.,hip_roll=0.,shoulders=0.,side=0.,view=0.,gaze=0.,head_roll=0.,arch=0.):
    # Split gross lean into pelvic inclination, lumbar flexion and chest orientation.
    z0=hip_pitch;y0=hip_yaw
    bend=limit((pitch-.522*hip_pitch-.052)/.478,-.723,1.252,.028)
    rib=pitch*.723+.075+arch
    s=limit((-side-.515*hip_roll)/.485,-.612,.612,.021)
    r={}
    r[1]=ry(h+y0)@xyz(z0,0.,hip_roll)
    r[2]=ry(h+mix(y0,twist,.54))@xyz(bend,0.,s)
    r[3]=ry(h+twist*.942)@xyz(rib,0.,shoulders*.76-side*.18)
    r[4]=ry(h+gaze*.66+.20*twist)@xyz(.47*view+.33*rib+.028,0.,shoulders*.241+head_roll*.41)
    r[5]=ry(h+gaze)@xyz(view,0.,head_roll)
    for sign,j in ((-1,6),(1,32)):
        r[j]=ry(h+twist-sign*.014)@xyz(rib,0.,shoulders)
    return r
def distance(a,b):
    c=length(a);d=length(b)
    return np.sqrt(np.maximum(.0001,c*c+d*d))
def segment(kind,yaw,p,q,v0,v1):
    u=arm_axis(v0,L[kind+1],p,1 if kind==33 else -1,.19)
    v=arm_axis(v1,L[kind+2],q,1 if kind==33 else -1,.26)
    return ry(yaw)@u,ry(yaw)@v
def span(s,high,low,spread,outer):
    return ray(high,s*spread),ray(low,s*outer)
def stable_frame(forward,up):
    x=unit(cross(up,forward))
    y=unit(cross(forward,x))
    return np.stack([x,y,forward],axis=-1)
def arm_vectors(r,s,h,upper,lower,wrist_flex=0.,twist=0.,curl=.232,clavicle=.0,clav_lift=.0):
    """Project free arms. Choose a regular pole reference through lateral
    abduction; use a shoulder swing frame and let the elbow carry pronation."""
    j=wrist(s)-2
    z=np.zeros(len(upper))
    up=unit(upper);lo=unit(lower)
    upper_base=ray(z,z+s*.147)
    lo_base=ray(z+.339,z+s*.158)
    U=arm_axis(upper_base,L[j+1],z,s,.19)
    V=arm_axis(lo_base,L[j+2],z+.339,s,.262)
    W=hand_basis(s,z+.270,z+.121,z-.081)
    arm=align(upper_base,up)@U
    fore=align(lo_base,lo)@V
    # The forearm may swing wide. Preserve a finite elbow plane through
    # extension; apply only a bounded fraction of the twist it would need.
    u=unit(up)
    needed=lo-dot(lo,u)[:,None]*u
    reference=mv(arm@tr(U),lo_base)
    adjacent=reference-dot(reference,u)[:,None]*u
    yaw1=np.arctan2(dot(u,cross(adjacent,needed)),dot(adjacent,needed))
    weight=ease(length(needed),.14,.45)
    turn=.776*np.tanh(yaw1/.95)*weight
    if len(turn)>1:turn=smooth(turn,1.8)
    arm=expv(u*turn[:,None])@arm
    fore=expv(lo*np.broadcast_to(twist,len(lo))[:,None]*(-s))@fore
    r[j]=ry(h)@arm
    r[j+1]=ry(h)@fore
    r[j+2]=ry(h)@fore@tr(V)@W@xyz(-wrist_flex,z,z)
    r[j-1]=r[j-1]@xyz(z,-s*clavicle,s*clav_lift)
    fingers(r,j+2,s,z+curl)
def position_of_hip(root,r,s):
    return root+mv(r[1],L[leg(s)])
def legs_from_anchors(root,r,feet,hz,min_angle=.125,soft=.058,*,heading=None):
    """Solve the anchored legs. Knee poles are yaw offsets relative to
    heading. Existing tasks that supply world angles omit heading."""
    # Borrow height symmetrically from neighbouring frames near maximum reach.
    bounds=[]
    for j,f in zip((69,83),feet):
        pos=root+mv(r[1],L[j])
        difference=pos-f['ank']
        a,b=length(L[j+1]),length(L[j+2])
        cap=a*a+b*b+2*a*b*np.cos(min_angle)
        height=np.sqrt(np.maximum(.015,cap-length(flat(difference))**2))
        bounds.append(difference[:,1]-height)
    excess=-smoother_min(-np.stack(bounds),.0016)
    pay=envelope(excess,hz*soft,.0022)
    root[:,1]-=pay
    # Both the knee direction and twist basis must follow the same
    # moving frame. Never multiply the heading by the pole-twist gain.
    frame=np.zeros(len(root)) if heading is None else np.broadcast_to(heading,(len(root),))
    stub=SimpleNamespace(root=root,h=frame)
    solve_legs(stub,feet,r)
    return pay
def merge(r,other,weights):
    for k in other:
        if k!=0:r[k]=combine_rot(r[k],other[k],weights if not isinstance(weights,dict)else weights[k])
def mirror(body):
    root=body[:,:3]*[-1.,1.,1.]
    _,r=fk(body)
    side={**{i:i+26 for i in range(6,25)},**{i:i+14 for i in range(69,73)}}
    team={**side,**{j:i for i,j in side.items()}}
    x=np.diag([-1.,1.,1.])
    target={k:x@r[team.get(k,k)]@x for k in r}
    return fixq(from_world(root,target))
def orient_world(body,angle=0.):
    if abs(angle)<1.e-9:return body
    h=ry(angle*RAD)
    p,r=fk(body)
    q={k:h@v if k!=0 else v for k,v in r.items()}
    return fixq(from_world(mv(h,body[:,:3]),q))
