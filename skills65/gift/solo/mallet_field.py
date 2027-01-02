"""Cyclic skill for driving a wooden pin. Inputs are requested duration,
clearance and work-plane orientation. Output is relative to the adjoining
contact states. No frame samples are loaded at run time.
"""
from pathlib import Path
from functools import lru_cache
import numpy as np
from scipy.interpolate import BSpline
def features(x,mode):
    period,arc,horizontal,knee=np.asarray(x,float).T
    d=np.clip((period-.437)/.149,-1.17,1.53);a=np.clip((arc-.251)/.164,-1.17,1.44)
    o=np.ones(len(d))
    if mode==0:return o[:,None]
    common=np.column_stack([o,a,d])
    if mode==1:return common
    plane=np.column_stack([o,horizontal,(1.-horizontal)*knee,(1.-horizontal)*(1.-knee)])
    if mode==2:return plane
    if mode==3:return np.column_stack([plane,a,d])
    if mode==4:return np.column_stack([plane,a,d,a*horizontal,d*horizontal])
    if mode==5:return np.column_stack([plane,a,d,a*horizontal,d*horizontal,a*d,a*a,d*d])
    if mode==6:return np.column_stack([plane,a,d,a[:,None]*plane[:,1:],d[:,None]*plane[:,1:]])
    if mode==7:return np.column_stack([common,horizontal,a*horizontal,d*horizontal])
    raise ValueError('unknown family')
def pulse(x,order):
    u=np.asarray(x,float)
    if order<9:
        v=(2.*np.pi*u[:,None])*np.arange(1,order+1)
        return np.column_stack([np.sin(v),1.-np.cos(v)])
    if order==9:inner=[.088,.231,.411,.615,.786,.906]
    elif order==10:inner=[.043,.112,.216,.389,.562,.691,.802,.89,.957]
    elif order==11:inner=[.061,.133,.246,.52,.718,.816,.928]
    else:raise ValueError('unknown shape')
    knots=np.r_[[.0]*4,inner,[1.]*4];n=len(knots)-4
    return BSpline(knots,np.eye(n),3)(u)[:,1:-1]
def inputs(controls,u,m):
    v=features(controls,int(m['mode']))
    phi=pulse(u,int(m['order']))
    if 'layers'in m:
        return np.column_stack([v[:,1:],phi,np.asarray(u)])
    return (v[:,None,:]*phi[:,:,None]).reshape(len(v),-1)
@lru_cache(12)
def weights(name):
    if name not in ('mean','skill','phase','net','split','observed','switch','cycle','tempo','contact','sleeve','new','support','weight','joint'):
        raise ValueError('unknown impact model')
    with np.load(Path(__file__).parent/'weights'/('strike_'+name+'.npz'),allow_pickle=False)as z:return dict(z)
def predict(controls,u,model='skill'):
    m=weights(model)if isinstance(model,str)else model
    x=np.atleast_2d(controls).astype(float);p=np.atleast_1d(u)
    k=max(len(x),len(p))
    x=np.broadcast_to(x,(k,4));p=np.broadcast_to(p,(k,))
    if not np.isfinite(x).all()or not np.isfinite(p).all()or np.min(p)<-1.e-6 or np.max(p)>1.000001:raise ValueError('invalid stroke condition')
    p=p.clip(0.,1.)
    z=inputs(x,p,m)
    if 'layers' in m:
        for i in range(int(m['layers'])):
            z=z@m['w'+str(i)]+m['b'+str(i)]
            if i+1!=int(m['layers']):z=z/(1+np.exp(-z.clip(-34.,34.)))
        return z*m['scale']*(4.*p*(1.-p))[:,None]
    return z@m['coef']
