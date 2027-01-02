"""Direction-conditional two-hand work cycles.
Inputs: horizontal discharge angle in degrees relative to the scoop,
front-hand lift in m of the reference build, travel per strike in m,
and desired duration in seconds. Returns dimensionless body markers.
"""
import numpy as np
from functools import lru_cache
from pathlib import Path
def columns():
    tags=('foot','root','hip','spine','clav','neck','head','lead','rear','front_limb','back_limb',
          'leadpole','rearpole','lead_foot','rear_foot','lead_thigh','rear_thigh','lead_fore','rear_fore')
    return [t+'_'+k for t in tags for k in 'xyz']+['slope','direction','reach','flex','pitch','kneel','bendLead','bendRear','foldLead','foldRear','grip']
NAMES=columns()
C={n:i for i,n in enumerate(NAMES)}
D={k.split('_x')[0]:slice(i,i+3)for i,k in enumerate(NAMES)if k.endswith('_x')}

def factors(commands,mode):
    side,lift,dist,time=np.asarray(commands,float).T
    side=np.clip(side/59.,-1.39,1.39)
    height=np.clip((lift-.659)/.24,-1.31,1.56)
    steps=np.clip((dist-.412)/.413,-1.,1.411)
    duration=np.clip((time-3.948)/1.15,-1.51,1.26)
    pos=np.maximum(.0,side)
    n=np.ones(len(side))
    if mode==0:return n[:,None]
    if mode==1:return np.column_stack((n,side))
    if mode==2:return np.column_stack((n,side,steps))
    if mode==3:return np.column_stack((n,side,steps,height))
    if mode==4:return np.column_stack((n,side,steps,height,duration))
    if mode==5:return np.column_stack((n,side,steps,height,duration,pos,side*steps))
    if mode==6:return np.column_stack((n,side,steps,side*steps))
    if mode==7:return np.column_stack((n,side,height))
    if mode==8:return np.column_stack((n,side,height,duration))
    if mode==9:return np.column_stack((n,side,steps,duration))
    if mode==10:return np.column_stack((n,steps,duration))
    raise ValueError('unknown motion condition')
def harmonics(phase,n):
    t=np.asarray(phase,float).reshape(-1,1)*2.*np.pi*np.arange(1,n+1)
    return np.column_stack([np.ones(len(t)),np.cos(t),np.sin(t)])
@lru_cache(8)
def load(name):
    if name not in ('steady','direction','full','neural','release','timing','grip','support','stride','unload','transfer'):raise ValueError('unknown module')
    with np.load(Path(__file__).parent/'weights'/('spade_'+name+'.npz'),allow_pickle=False)as z:return dict(z)
def attributes(x,m):
    a=factors(np.atleast_2d(x),int(m['mode']))
    if 'layers'in m:
        a=a[:,1:]
        for i in range(int(m['layers'])):
            a=a@m['w'+str(i)]+m['b'+str(i)]
            if i+1<int(m['layers']):a=a/(1+np.exp(-np.clip(a,-27.,27.)))
        a=a*m['scale']+m['center']
        return a.reshape(len(a),int(m['order'])*2+1,-1)
    return np.einsum('nm,mty->nty',a,m['coeff'])
def predict(x,phase,model='full'):
    m=load(model)if isinstance(model,str)else model
    coef=attributes(x,m)
    phi=harmonics(phase,int(m['order']))
    if len(coef)==1:return phi@coef[0]
    if len(coef)!=len(phi):raise ValueError('one input for the cycle or one input per time')
    return np.einsum('nt,nty->ny',phi,coef)
def warp(u,f):
    """Low-to-low cyclic time warp. Map the requested apex phase to
    the training chart without a velocity break when the loop wraps.
    """
    u=np.asarray(u);p=np.clip(f,.302,.561)
    a=(31./72.-p)/np.sin(np.pi*p)**2
    return u+a*np.sin(np.pi*u)**2
