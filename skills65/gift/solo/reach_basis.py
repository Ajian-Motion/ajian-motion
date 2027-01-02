"""I2, a canonical one-arm reach specialist while travelling.
No scene, file identifier, baton timing, or elbow target in the predictor.
"""
import numpy as np
from pathlib import Path
from functools import lru_cache
from types import SimpleNamespace as Record
HERE=Path(__file__).resolve().parent
def norm(x):return np.linalg.norm(x,axis=-1)
def unit(x):return x/np.maximum(1.e-10,norm(x)[...,None])
def safeexp(z):return np.exp(np.clip(z,-40.,40.))
def task_codes(t):
    # Continuous requests interpolate between low side, back and front.
    v=np.clip(t,-1.,1.)
    return np.stack([np.maximum(-v,0.),1.-abs(v),np.maximum(v,0.)],axis=-1)
def components(x,features=2,order=2):
    ph,speed,turn,cadence,intent=x.T
    v=np.clip(speed,.467,4.81)
    rate=np.clip(cadence,.47,1.65)
    u=(v-2.51)/2.14
    drive=np.tanh((v-2.55)/.92)
    corner=np.tanh(turn*.604)
    freq=np.clip((rate-.91)/.55,-1.,1.)
    col=[np.ones(len(v))]
    if features>0:col.extend((u,corner*.6))
    if features>1:col.extend((drive*.7,.75*freq,(.48*corner*corner)))
    if features>2:col.extend((.54*u*corner,.37*(u*u-.46),np.tanh((v-1.47)*2.1)*.56))
    c=np.column_stack(col)
    theta=ph[:,None]*2*np.pi*np.arange(1,order+1)[None,:]
    a=np.column_stack([np.ones(len(x)),np.cos(theta),np.sin(theta)])
    return a,c,task_codes(intent)
def product(a,b):return (a[:,:,None]*b[:,None,:]).reshape(len(a),-1)
def design(x,order,method,mode,*,penalty=False):
    a,c,t=components(x,method,order)
    freq=np.r_[0,np.arange(1,order+1),np.arange(1,order+1)]
    q=(1.+.485*freq**2)
    if mode==1:
        # Full phase-conditioned model for each direction.
        z=product(t,product(a,c))
        p=np.tile(np.repeat(q,c.shape[1]),3)
        p[::a.shape[1]*c.shape[1]]=.0004
    elif mode==2:
        # Shared response to speed, pose-specific response to phase.
        z=np.column_stack([product(t,a),product(a,c[:,1:])])
        p=np.r_[np.tile(q,3),np.repeat(q,c.shape[1]-1)]
        p[:3*a.shape[1]:a.shape[1]]=.0004
    elif mode==3:
        # Shared response with a smaller task-speed correction. Center the
        # role level explicitly, so all three roles are treated equally.
        z=np.column_stack([product(t,a),product(a,c[:,1:]),
                          .43*product(t[:,:2]-t[:,2:],product(a,c[:,1:]))])
        p=np.r_[np.tile(q,3),np.tile(np.repeat(q,c.shape[1]-1),3)]
        p[:3*a.shape[1]:a.shape[1]]=.0004
    elif mode==4:
        z=np.column_stack([t,a[:,1:],c[:,1:]])
        p=np.ones(z.shape[1])
    else:raise ValueError('unknown parameterization')
    return (z,p) if penalty else z
def local_gait(x,order,kind,width):
    phase,speed,yaw,cad,intent=x.T
    # Smooth local basis in speed. Never select a playback record.
    sp=np.clip(speed,.42,4.94)
    vel=np.log(sp+.52)
    centers=np.log(np.array([.49,.89,1.41,2.18,3.42,4.83])+.52)
    dist=(vel[:,None]-centers[None])/width
    kernel=np.exp(-.5*dist*dist)
    kernel/=np.maximum(kernel.sum(1,keepdims=True),1.e-8)
    moving=np.tanh((sp-2.59)/.566)
    base=np.column_stack([np.ones(len(x)),(sp-2.325)/2.63,moving,np.tanh(yaw*.758)*.461])
    moments=task_codes(intent)
    common=np.column_stack([moments,base[:,1:]])
    if kind==1:
        c=np.column_stack([common,kernel*1.17,product(moments,base[:,1:])*.593])
    elif kind==2:
        c=np.column_stack([common,kernel,product(moments,kernel),product(moments,base[:,1:])*.67])
    elif kind==3:
        # Movement-level condition shared between directions; individual
        # frequency response is regularized more heavily than common rhythm.
        c=np.column_stack([common,kernel,product(moments,kernel)*.537,product(moments,base[:,1:])*.42])
    else:raise ValueError('invalid local structure')
    theta=phase[:,None]*np.arange(1,order+1)[None,:]*np.pi*2.
    a=np.column_stack([np.ones(len(x)),np.cos(theta),np.sin(theta)])
    return product(a,c)
def features(x,m):
    if int(m['mode'])==5:return local_gait(x,int(m['order']),int(m['method']),float(m['width']))@m['coeff']
    z=design(x,int(m['order']),int(m['method']),int(m['mode']))
    if int(m['mode'])!=4:return z@m['coeff']
    for i in range(int(m['layers'])):
        z=z@m['w'+str(i)]+m['b'+str(i)]
        if i+1<int(m['layers']):z=z/(1.+safeexp(-z))
    return z*m['scale']+m['center']
def normalized(z):
    y=z.copy()
    for j in (7,10,14,17):y[:,j:j+3]=unit(y[:,j:j+3])
    return y
@lru_cache(maxsize=6)
def lookup(name):
    if name not in ('static','shared','net','final','adaptive','holdout'):raise ValueError('unknown reach predictor')
    with np.load(HERE/'weights'/('flow_'+name+'.npz'),allow_pickle=False)as f:return dict(f)
def predict(inputs,model='final',base=None):
    x=np.atleast_2d(np.asarray(inputs,float))
    if x.shape[1]!=5 or not np.isfinite(x).all():raise ValueError('five numeric inputs per frame')
    m=lookup(model)if isinstance(model,str)else model
    u=features(x,m)
    if 'base'in m and np.any(m['base']):
        if base is None or base.shape!=u.shape or not np.isfinite(base).all():
            raise ValueError('a compatible base gait is required for residual coordination')
        u+=m['base']*base
    u=normalized(u)
    arm=lambda j:Record(up=u[:,j:j+3],fore=u[:,j+3:j+6],flex=u[:,j+6])
    return Record(pitch=u[:,0],bank=u[:,1],yaw=u[:,2],roll=u[:,3],head=u[:,4:6],support=u[:,6],
                  active=arm(7),free=arm(14),endpoint=u[:,21:24],matrix=u)
