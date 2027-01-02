"""Two-hand carriage field. Inputs are task parameters on a single time line.
Coordinates in the facing frame, x right, y up, z forward. No animation input.
The output layout is in 'units'. The marker frame is a cue for placement only.
"""
from functools import lru_cache
from pathlib import Path
import numpy as np
units={'pelvis':(0,3),'waist':(3,5),'front':(5,7),'yoke':(7,9),'neck':(9,11),'sternum':(11,13),
       'ankle':(13,19),'thigh':(19,25),'calf':(25,31),'toe':(31,37),'upper':(37,43),
       'fore':(43,49),'grip':(49,55),'normal':(55,61),'along':(61,67),'bar':(67,70),'vertical':(70,73)}
def context(t,phase,side,forward,cadence=None):
    """Velocity in m/s for the the public skeleton scale. Positive forward points in +Z.
    side, forward correspond to the current facing, not the trajectory tangent.
    """
    p,x,z=np.broadcast_arrays(phase,side,forward)
    vel=np.column_stack([x,z])
    def at(q):
        return np.column_stack([np.interp(t+q,t,u)for u in (x,z)])
    if cadence is None:cadence=np.gradient(p,t)
    v=np.broadcast_to(cadence,p.shape)
    return np.column_stack([p,vel,v,at(-.23),at(.23),at(-.452),at(.452)])
def basis(phase,n):
    c=2*np.pi*phase[:,None]*np.arange(1,n+1)
    return np.column_stack([np.ones(len(c)),np.cos(c),np.sin(c)])
def terms(s,kind):
    x,z=s[:,1:3].T/1.78
    p=x*x+z*z
    turn=.5*np.tanh((s[:,3]-1.12)*3.)
    v=np.sqrt(p+.0026)
    w=np.ones(len(x))
    if kind==0:return w[:,None]
    if kind==1:return np.column_stack([w,x,z])
    core=np.column_stack([w,x,z,p-.75,x*z,x*x-z*z])
    if kind==2:return core
    if kind==3:return np.column_stack([core,turn])
    a=(s[:,6:8]-s[:,4:6])/1.78
    b=(s[:,4:6]+s[:,6:8]-2*s[:,1:3])/1.78
    d=(s[:,10:]-s[:,8:10])/1.78
    u=(s[:,8:10]+s[:,10:]-2*s[:,1:3])/1.78
    simple=np.column_stack([core,a,b])
    if kind==4:return simple
    if kind==5:return np.column_stack([simple,d,u,turn])
    more=np.column_stack([core,x*(x*x-3*z*z),z*(3*x*x-z*z),.8*x*(1-v),.8*z*(1-v)])
    if kind==6:return more
    dyn=np.column_stack([more,a,b,d,u])
    if kind==7:return dyn
    if kind==8:return np.column_stack([dyn,turn,a*x[:,None],a*z[:,None],np.sum(a*a,axis=1)])
    if kind>=9:
        # A periodic set of speed-dependent direction responses.
        ang=np.arange(8)*np.pi/4.
        ax=np.sin(ang);az=np.cos(ang)
        bumps=np.exp(-2.3*((x[:,None]-ax)**2+(z[:,None]-az)**2))
        if kind==9:return np.column_stack([core,bumps])
        if kind==10:return np.column_stack([core,bumps,a,b,d,u])
        if kind==11:return np.column_stack([dyn,bumps,a*x[:,None],a*z[:,None],turn])
    raise ValueError('unknown terms')
def design(x,model):
    t=terms(x,int(model['kind']))
    b=basis(x[:,0],int(model['order']))
    if 'layers'in model:return np.column_stack([t[:,1:],b[:,1:]])
    return (b[:,:,None]*t[:,None,:]).reshape(len(t),-1)
@lru_cache(10)
def weights(name):
    if name not in ('cycle','linear','velocity','memory','network','gates','joint','ready','route','plant','refit'):
        raise ValueError('unknown portage model')
    with np.load(Path(__file__).parent/'weights'/('portage_'+name+'.npz'),allow_pickle=False)as z:return dict(z)
def predict(x,m='velocity'):
    if isinstance(m,str):m=weights(m)
    x=np.atleast_2d(np.asarray(x,dtype=float))
    if x.shape[1]!=12 or not np.isfinite(x).all():raise ValueError('invalid controls')
    z=design(x,m)
    if 'layers'not in m:return z@m['beta']
    for i in range(int(m['layers'])):
        z=z@m['w'+str(i)]+m['b'+str(i)]
        if i+1<int(m['layers']):z=z/(1.+np.exp(-np.clip(z,-36.,36.)))
    return z*m['scale']+m['mean']
