"""I9 pressure coordination. Public mathematical interface, offline NumPy prediction.
Contains model equations only. All authoring and source identifiers are excluded.
The final kinematic constraint solves happen outside the field.
"""
from pathlib import Path
from functools import lru_cache
from types import SimpleNamespace
import numpy as np
ROOT=Path(__file__).resolve().parent
FIELDS=('pitch side twist neck hips hipX hipY reach elbowHigh elbowOut elbowAhead '
        'reachOther offset ankle toe roll yaw ankleX ankleZ trackX trackZ '
        'poleX poleZ forward across dx dy dz hz').split()
def context(x,degree=1):
    # phi, speed/leg length, cos and sin of the task bearing, turn in rad/s,
    # hand height / leg length, separation / arm length, brace, low stance, push vs pull.
    f,v,z,s,t,h,w,b,q,c=x.T
    v=(np.clip(v,.39,2.14)-1.26)*1.34
    h=(np.clip(h,.52,1.96)-1.12)*1.62
    w=(np.clip(w,.55,1.32)-.832)*2.23
    t=np.tanh(t*.784)
    u=1.-b
    category=np.column_stack([1.+f*0.,v,z,s,t,h,w,u*1.5,q*1.5,.66*c])
    if degree==0:return category[:,:1]
    if degree==1:return category
    if degree==2:
        return np.column_stack([category,1.28*s*s,z*s,s*v,v*z,s*c,v*c,h*v,h*h,.82*v*v,u*h,s*q,u*v,.45*np.abs(t)])
    if degree==3:
        return np.column_stack([category,s*s,s*c,.854*(h*h),.62*v*v,u*h,v*s,t*s,
                                2.3*u*(1.-u),np.tanh((v-.54)*4.)*.41,np.tanh((h+.26)*4.)*.413])
    if degree==4:
        return np.column_stack([category,s*s*1.24,s*c,s*v,v*z,h*h,.62*v*v,u*h,2.91*u*(1.-u)])
    if degree in (5,6):
        # Slow pressing has a much longer support than a rolling cart at
        # moderate speed. The activation smoothly fades with speed.
        slow=np.clip((.799-x[:,1])/.528,.0,1.)*b
        start=context(x,4)
        basis=np.column_stack([start,slow*1.65,slow*slow*.92,slow*z,.62*c*z,
                               .634*abs(s),.31*h*h*h])
        if degree==5:return basis
        return np.column_stack([basis,1.2*h*q,.78*z*z*v,.67*s*z,c*u,q*z,q*s])
    raise ValueError('shape features')
def periodic(ph,H):
    t=2.*np.pi*ph[:,None]*np.arange(1,H+1)
    return np.column_stack([np.ones(len(t)),np.cos(t),np.sin(t)])
def bary(x,s):
    v=context(x,int(s['mode']))
    if 'nodes'not in s:return v
    a=s['nodes']
    dist=np.maximum(.0,(v*v).sum(1)[:,None]+(a*a).sum(1)-2*v@a.T)
    logits=-dist*float(s['temp'])
    w=np.exp(logits-np.max(logits,1,keepdims=True))
    w/=w.sum(1,keepdims=True)
    return np.column_stack([v,w*float(s['gain'])])
def design(x,s,H=None):
    bases=bary(x,s)
    z=periodic(x[:,0],int(s['order'])if H is None else H)
    return (z[:,:,None]*bases[:,None,:]).reshape(len(z),-1)
@lru_cache(maxsize=7)
def load(key):
    if key not in ('average','context','net','phase','rich','working','drive','steps','clock','ground','tension','impulse','beats','brace','steady','drift'):raise ValueError('unknown push model')
    with np.load(ROOT/'weights'/('load_'+key+'.npz'),allow_pickle=False)as f:return dict(f)
def infer(x,m='context'):
    s=load(m)if isinstance(m,str)else m
    x=np.atleast_2d(np.asarray(x,float))
    if x.shape[1]!=10 or not np.isfinite(x).all():raise ValueError('expected ten numeric features per time sample')
    if 'layers' in s:
        z=np.column_stack([context(x,int(s['mode']))[:,1:],periodic(x[:,0],int(s['order']))[:,1:]])
        for i in range(int(s['layers'])):
            z=z@s['W'+str(i)]+s['b'+str(i)]
            if i+1<int(s['layers']):z=z/(1.+np.exp(np.clip(-z,-39.,39.)))
        return z*s['scale']+s['mean']
    y=design(x,s)@s['coeff']
    return y
def mirror(x):
    r=np.asarray(x).copy()
    r[:,0]+=.5
    r[:,[3,4]]*=-1.
    return r
def both(x,m='context'):
    # Symmetry applies to the command, without averaging two different gait phases.
    l,r=infer(mirror(x),m),infer(x,m)
    joint=(l+r)*.5
    rel=[1,2,4,5,24]
    joint[:,rel]=.5*(r[:,rel]-l[:,rel])
    return joint,l,r
def asfields(y):return SimpleNamespace(**dict(zip(FIELDS,y.T)))
