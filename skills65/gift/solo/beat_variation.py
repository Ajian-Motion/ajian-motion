"""Two small factors for variation between bounces, learned separately at
the top and bottom of the hand movement. No arbitrary per-joint frame noise.
"""
import numpy as np
from am import expv,mv
import court_field as net

def _draw(x,W,seed):
    # Cubic smoothing on a *stride clock*, independent of the output FPS.
    # Lattice points are deterministic for a seed; directions are correlated.
    s=np.floor(x).astype(int);lo=int(s.min())-1;hi=int(s.max())+2
    u=x-s
    weights=np.column_stack([(1.-u)**3,4.-6*u*u+3*u*u*u,1.+3*u+3*u*u-3*u**3,u**3])/6.
    raw=np.random.default_rng(seed).standard_normal((hi-lo+1,W.shape[1]))
    raw=np.tanh(raw*.82)*1.23
    idx=s[:,None]-lo+np.arange(-1,3)[None]
    e=np.einsum('np,npc->nc',weights,raw[idx])
    return e@W.T
def propose(x,seed,strength,model='court'):
    n=net.field('route_variation'if model=='court_route'else 'beat_variation')
    phase=x[:,0]
    stamp=.211-.118*(np.tanh((x[:,1]-2.366)/.566)+1.)*.5
    crest=phase-stamp
    base=_draw(crest,n['top'],[seed,1571])
    release=_draw(crest-.45,n['low'],[seed,152])
    w=(.5+.5*np.cos(2*np.pi*crest))[:,None]
    d=w*base+(1.-w)*release
    buffer=n['cap']*1.12
    d=strength*buffer*np.tanh(d/buffer)
    # Change the arm's clock a little. The motion of the two feet is never edited.
    features=x.copy()
    features[:,0]-=.75*d[:,0]
    return d,features
def predict(d):
    x=d.features;spec=d.request
    v,u=propose(x,spec.seed,spec.variation,spec.expert)
    obj=net.stroke(u,spec.expert,spec.arc_lift)
    e=v[:,1:]
    obj.bend+=e[:,0];obj.side+=e[:,1];obj.twist+=e[:,2];obj.roll+=e[:,3]
    # Head orientation is corrected against the look bone. Do not treat a
    # coordinate on the head geometry as the direction of gaze.
    d.vision_shift=e[:,4:6]
    obj.height+=.523*e[:,6]
    for arm,j in [(obj.active,7),(obj.free,14)]:
        arm.up=mv(expv(e[:,j:j+3]),arm.up)
        arm.fore=mv(expv(e[:,j+3:j+6]),arm.fore)
        arm.flex=np.clip(arm.flex+e[:,j+6],.111,2.42)
    d.innovation=v
    d.arm_clock=u
    return obj
