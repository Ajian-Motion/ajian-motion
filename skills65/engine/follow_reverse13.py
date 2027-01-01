"""More continuous sprint exits. Keep R3 as a separate release.
A small conditional field drives planar braking and extension from the chest.
All times are relative to the travel reversal; no names or original poses are inputs.
"""
import os
from retime_stride13 import *

@lru_cache(1)
def release_model():
    with np.load(Path(os.environ['AM12_MODELS'])/'M9R4/body.npz',allow_pickle=False)as z:return dict(z)

def follow_features(speed,exit,urgency):
    return np.array([1.,np.clip((speed-4.)*.819,-1,1),np.clip((exit-3.55)*1.57,-1,1)])
@dataclass
class Continue:
    # Flexing the upper spine does not displace either leg.
    weight:float=.897
    max_lean:float=.424
    neck:float=.64
    keep_hands:float=.67
    soften:float=.84

def forward_again(x,params,model,c,phase):
    # Inclination expressed in the instantaneous transverse thoracic frame.
    p,r=fk(x,False)
    heading=atan_h(p[33]-p[7])
    shoulder=(p[33]+p[7])*.5
    line=mv(ry(-heading),shoulder-p[1])
    incline=np.arctan2(line[:,2],line[:,1])
    f=follow_features(params.speed,params.exit,params.urgency)
    goal=basis(phase,model['recoverKnots'])@(f@model['recoverBeta'])
    # Account for pitch of the whole upper trunk measured from the hips:
    # the link from pelvis to L-spine is not rotated by the lumbar solver.
    coeff=length(shoulder-p[1])/np.maximum(.21,length(shoulder-p[2]))
    rec=(.353+.647*ease(params.exit,1.87,3.07))*(.32+.68*params.drive)
    gate=smoother(phase,.283,.688)*(1.-smoother(phase,1.053,1.675))
    target=goal*(1.+.354*(params.lean-1.))
    missing=target-smooth(incline,params.hz*.051)
    amount=smooth((c.weight*gate*rec)*c.max_lean*np.tanh(missing*coeff/(c.max_lean*.882)),params.hz*.045)
    if np.max(abs(amount))<.00001:return x
    # Rotate the lumbar link, share with shoulders. Keep the head and
    # hands on softer arcs, without counter-rotating the pelvis.
    m=local(x)
    spine=ry(heading)
    def pitch(amount):return spine@xyz(amount)@tr(spine)
    for k,gain in [(2,.837),(3,.163),(4,-c.neck*.68),(5,-c.neck*.32),(7,-c.keep_hands),(33,-c.keep_hands)]:
        j=index[k];frame=r[par[k]]
        m[:,j]=tr(frame)@pitch(amount*gain)@frame@m[:,j]
    out=x.copy()
    # Keep the exact input bits for untouched quaternions and at both boundaries.
    changed=np.flatnonzero(abs(amount)>1e-9)
    for k in (2,3,4,5,7,33):
        sel=index[k];i=3+4*sel
        q=quat(tr(B[par[k]])@m[:,sel]@B[k])
        q[dot(q,x[:,i:i+4])<0]*=-1.
        out[changed,i:i+4]=q[changed]
    return out

def air_extension(x,f,c):
    # Near-straight ankles can produce a very fast knee extension in a
    # decelerating swing. Reproject in angle space only when not supporting.
    if c.soften<.00001:return x
    p,r=fk(x)
    j=85
    lower=ground(p,r,j)[:,:,1].min(1)
    thigh=p[j-1]-p[j-2];leg=p[j]-p[j-1]
    flex=angle(thigh,leg);sp=abs(np.gradient(flex,f.t))
    air=smooth(ease(lower,.013,.05),.019*f.h)
    weight=np.zeros_like(f.t)
    for start,load,leave,end in [(-.733,-.644,-.35,-.248),(.308,.433,.605,.748)]:
        control=smoother(f.phase,start,load)*(1.-smoother(f.phase,leave,end))
        urgency=ease(np.max(sp*control*air),11.2,18.67)
        weight+=c.soften*urgency*air*control
    ideal=mix(flex,smooth(flex,.037*f.h),weight)
    if np.max(abs(ideal-flex))<.00001:return x
    a=length(L[j-1]);b=length(L[j])
    forward=unit(thigh+leg);old=length(thigh+leg)
    aim=np.sqrt(a*a+b*b+2*a*b*np.cos(ideal))
    aim=np.minimum(aim,old+np.maximum(0.,lower-.006)*.76)
    pole=unit(thigh-dot(thigh,forward)[:,None]*forward)
    base=(aim*aim+a*a-b*b)/(2*aim)
    upper=base[:,None]*forward+pole*np.sqrt(np.maximum(0,a*a-base*base))[:,None]
    shin=aim[:,None]*forward-upper
    r[j-2]=align(thigh,upper)@r[j-2];r[j-1]=align(leg,shin)@r[j-1]
    # Preserve previous quaternion signs for a continuous local interpolation.
    fixed=from_world(x[:,:3],r)
    out=x.copy()
    for k in (j-2,j-1,j):
        i=3+index[k]*4
        v=fixed[:,i:i+4]
        v[dot(v,x[:,i:i+4])<0]*=-1.
        out[weight>1e-7,i:i+4]=v[weight>1e-7]
    return out

def resume_run(params,debug=False,*,model=None,controls=None,upper_only=False):
    q=Redirect(**params)if isinstance(params,dict)else params
    c=controls or Continue()
    m=release_model() if model is None else model
    field=m
    if upper_only:
        beta=m['beta'].copy()
        beta[:,:,[0,2]]=m['originPlane']
        field=dict(m,beta=beta)
    x,f=reverse_run(q,True,model=field)
    if not upper_only:
        if q.alignment:x=flatten_heading(x,-q.alignment*RAD)
        if q.degrees<0:x=mirror(x)
        x=air_extension(x,f,c)
        if q.degrees<0:x=mirror(x)
        if q.alignment:x=flatten_heading(x,q.alignment*RAD)
    x=forward_again(x,q,m,c,f.phase)
    return (x,f)if debug else x
