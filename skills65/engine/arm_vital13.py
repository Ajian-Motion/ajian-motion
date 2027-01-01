"""Bound a small hand / elbow response while the stance changes.
A heavy-carry source informs coordination, never the grip or property path.
"""
from torso_load13 import *

def hand_dynamics(a,s,model):
    field0=field()if model is None else model
    if 'trunk_mode' not in field0:return None
    trunk={k:field0['trunk_'+k]for k in ('scale','coef','mode')}
    z=carriage_source(a.body,s,a.hz)
    raw=response(z,a.hz,trunk)
    mask=a.p.support*(1.-smoother(a.v,3.077,3.926))
    # Use only channels with repeatable gains across gait families.
    # A forward palm shift was unreliable, so keep the hand's original
    # placement along the route. Damping also avoids carrying this small
    # load model outside its working speed range.
    scale=np.array([.022,.014,.0,.017,.011,.014])
    curves=smooth(raw,.022*a.hz)
    strength=mask[:,None]*field0['trunk_gain']
    values=strength*scale*np.tanh(curves/np.maximum(scale,.001))
    return values

def holding_response(a,s,center,elbow,model):
    data=hand_dynamics(a,s,model)
    if data is None:return center,elbow,a.zero,a.zero
    dx,dy,dz,ex,ey,ez=data.T
    return center+mv(a.axes,V(s*dx,dy,dz)),elbow+ey,ex,ez
