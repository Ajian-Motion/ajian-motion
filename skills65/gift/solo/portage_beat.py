"""Foot time and shape predictors shared by the transport reconstruction.
Parameters are learned from complete foot swings, never per animation or per caller.
"""
import numpy as np
from portage_field import weights
def timing_context(x,side,mode):
    a,b=x[:,1:3].T/1.7
    v=np.sqrt(a*a+b*b+.004)
    one=np.ones(len(x))
    s=np.broadcast_to(side,len(one))
    first=np.column_stack([one,s,a,b])
    if mode==0:return one[:,None]
    if mode==1:return first
    plain=np.column_stack([first,s*a,s*b,v-.73,a*a,b*a])
    if mode==2:return plain
    other=np.column_stack([plain,s*(a*a-b*b),s*a*b,a**3,b**3])
    if mode==3:return other
    dv=(x[:,6:8]-x[:,4:6])/1.7
    curve=(x[:,6:8]+x[:,4:6]-2*x[:,1:3])/1.7
    q=np.column_stack([dv,curve,np.tanh(3.*(x[:,3]-1.12))])
    if mode==4:return np.column_stack([plain,q])
    if mode==5:return np.column_stack([other,q,q*s[:,None]])
    if mode==6:return np.column_stack([other,q,np.sum(dv*dv,axis=1),np.abs(a*s),np.abs(b*s)])
    raise ValueError()
def pace_context(vel,mode):
    x,z=vel.T/1.75
    v=np.sqrt(x*x+z*z+.006)
    first=np.column_stack([np.ones(len(v)),v])
    if mode==0:return first[:,:1]
    if mode==1:return first
    if mode==2:return np.column_stack([first,x,z,x*x])
    if mode==3:return np.column_stack([first,x,z,x*x,x*z,x*x*z,z**3])
    raise ValueError()
def pace(vel,model=None):
    m=weights('plant') if model is None else model
    return (pace_context(vel,int(m['timing']))@m['hz']).reshape(-1)
def foot(x,side,model=None):
    m=weights('plant') if model is None else model
    return timing_context(x,side,int(m['foot']))@m['curve']
def phase_curve(q):
    b=16.*q*q*(1.-q)**2
    d=2.*q-1.
    return np.stack([b,b*d,b*(d*d-.14286),b*d*(d*d-.271)],-1)
def track(q,params):
    shape=phase_curve(q)
    basic=q*q*(3.-2.*q)
    # Longitudinal speed change and lateral deviation vanish at both contacts.
    # Curves are fit with a smooth support-preserving envelope.
    progress=basic+(shape[...,:2]*params[...,2:4]).sum(-1)
    lift=(shape*params[...,4:8]).sum(-1)
    sway=(shape[...,:2]*params[...,8:10]).sum(-1)
    return progress,lift,sway
