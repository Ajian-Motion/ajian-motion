"""Offline single-person ball-control expert. Only NumPy and numeric model weights.
Inputs are phase (cycle), horizontal speed m/s, same-foot cadence Hz, yaw rad/s,
and tangential acceleration m/s² in the frame of the active hand.
"""
import numpy as np
from pathlib import Path
from functools import lru_cache
from types import SimpleNamespace as Record
HERE=Path(__file__).resolve().parent
WEIGHTS=HERE/'weights'
def conditions(x,method=3):
    x=np.atleast_2d(np.asarray(x,dtype=float))
    phase,raw,cadence,omega,a=x.T
    speed=np.clip(raw,.795,4.15)
    s=(speed-2.27)/1.68
    baseline=.743+.195*(speed-.781)+.081*np.tanh((speed-1.61)*2.)
    u=np.clip((cadence-baseline)/.236,-1.55,1.55)
    r=np.tanh((speed-2.457)/.451)
    q=np.tanh(omega/.95);drive=np.tanh(a/1.82)
    course=[np.ones(len(x))]
    if method>=1:course.extend((s,r*.7))
    if method>=2:course.extend((.54*(s*s-.43),.45*u))
    if method>=3:course.extend((q*.57,drive*.49))
    if method>=4:course.extend((r*q*.51,r*drive*.36,.39*q*q,.37*u*u))
    return np.column_stack(course)
def periodic(phase,order=4):
    a=phase.reshape(-1,1)*2*np.pi*np.arange(1,order+1)[None]
    return np.column_stack([np.ones(len(a)),np.cos(a),np.sin(a)])
def functions(x,order,method):
    p=periodic(x[:,0],order)
    c=conditions(x,method)
    return (p[:,:,None]*c[:,None,:]).reshape(len(x),-1)
def radius(x):
    return np.linalg.norm(x,axis=-1)
def normal(x):
    return x/np.maximum(radius(x)[...,None],1.e-9)
def sigmoid(x):return 1./(1.+np.exp(np.clip(-x,-40.,40.)))
def features(x,d):
    x=np.asarray(x,float).reshape(-1,5)
    if not np.isfinite(x).all():raise ValueError('invalid motion conditions')
    order=int(d['order']);method=int(d['method'])
    if int(d['kind'])==1:
        return functions(x,order,method)@d['coeff']
    if int(d['kind'])==2:
        u=np.concatenate([periodic(x[:,0],order)[:,1:],conditions(x,method)[:,1:]],axis=1)
        for i in range(int(d['layers'])):
            u=u@d['w'+str(i)]+d['b'+str(i)]
            if i+1<int(d['layers']):u=u*sigmoid(u)
        return u*d['scale']+d['center']
    raise ValueError('unsupported ball model')
def predict(x,d):
    p=features(x,d).copy()
    for j in (7,10,14,17):
        p[:,j:j+3]=normal(p[:,j:j+3])
    return p
@lru_cache(maxsize=10)
def field(name='court'):
    if not name.replace('_','').isalnum():raise ValueError('unknown model')
    with np.load(WEIGHTS/(name+'.npz'),allow_pickle=False)as src:
        return {k:np.array(src[k],dtype=float)for k in src}
def stroke(x,name='court',arc_lift=0.):
    if name not in ('court','curve','beat_only','court_route'):raise ValueError('unknown drive')
    u=features(x,field(name))
    if arc_lift:
        # An optional height intent learned on walks, faded outside that support.
        if name not in ('court','court_route'):raise ValueError('height correction needs a trained small network')
        gain=np.clip((2.29-x[:,1])/.45,0.,1.)*np.clip((x[:,1]-.76)/.451,0.,1.)
        strength=gain*gain*(3-2.*gain)*arc_lift
        v=field('arc_route'if name=='court_route'else 'arc_lift')
        u=u+strength[:,None]*(periodic(x[:,0],int(v['order']))@v['coeff'])
    for j in (7,10,14,17):
        u[:,j:j+3]=normal(u[:,j:j+3])
    return Record(bend=u[:,0],side=u[:,1],twist=u[:,2],roll=u[:,3],
              head_pitch=u[:,4],head_side=u[:,5],height=u[:,6],
              active=Record(up=u[:,7:10],fore=u[:,10:13],flex=u[:,13]),
              free=Record(up=u[:,14:17],fore=u[:,17:20],flex=u[:,20]))

def facing(x,arc_lift=0.,name='court'):
    # Axes measured from the original head orientation, not the neck socket.
    m=field('view_route'if name=='court_route'else 'court_view')
    y=functions(x,int(m['order']),int(m['method']))@m['W']
    if arc_lift:
        g=np.clip((2.29-x[:,1])/.45,0.,1.)*np.clip((x[:,1]-.76)/.451,0.,1.)
        y+=g[:,None]**2*(3.-2.*g[:,None])*arc_lift*m['high']
    return y
