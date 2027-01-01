"""I8 | A leg-conditioned *residual* for a hand that is carrying an item.
The caller chooses the grip and comfortable mean position. The regressor
estimates small changes around that centre, not absolute poses.
"""
import os
from kin12 import *
from functools import lru_cache
from pathlib import Path

def observations(root,hip,knee,ankle,toe,other,side,h):
    # The arm, shoulder and head do not appear anywhere on the input side.
    horizontal=root.copy();horizontal[:,1]=.0
    velocity=np.gradient(smooth(horizontal,h*.103),axis=0)*h
    pace=length(velocity)
    H=np.unwrap(yaw(velocity))
    H=smooth(H,.107*h)
    fwd=mv(ry(H),EZ)
    right=side*mv(ry(H),EX)
    zm=ankle-other
    front=dot(zm,fwd)
    dy=zm[:,1]
    ups=unit(knee-hip)
    bend=dot(ups,fwd)
    extension=dot(unit(ankle-knee),fwd)
    lever=dot(unit(toe-ankle),fwd)
    return dict(pace=pace,foot=front,height=dy,lean=bend,extend=extension,roll=lever,spread=dot(ups,right),
                hip=root[:,1],angle=H,vel=np.gradient(H)*h*side)

def rhythmic(v,h,period=.193):
    return smooth(v,.027*h)-smooth(v,period*h)
def load_basis(v,h,mode):
    f=lambda a:rhythmic(a,h)
    p=f(v['foot'])/.294
    y=f(v['height'])/.096
    dp=np.gradient(smooth(p,.053*h))*h*.111
    b=f(v['lean'])/.169
    s=f(v['extend'])/.192
    height=f(v['hip'])/.027
    vertical=np.gradient(smooth(height,.051*h))*h*.072
    vel=np.clip((smooth(v['pace'],.27*h)-2.62)/2.,-1.09,1.22)
    turn=np.tanh(smooth(v['vel'],.171*h)*.563)
    low=[p,dp,height,vertical]
    if mode>0:low+=[y,b,s,f(v['spread'])/.057,f(v['roll'])/.163]
    if mode>=2:low+=[f(p*dp),f(p**2),f(dp**2),f(y*p),f(y*dp)]
    X=np.column_stack([f(e)for e in low])
    if mode>=3:X=np.hstack([X,X*vel[:,None]])
    if mode>=4:X=np.hstack([X,X[:,:len(low)]*turn[:,None]])
    return X

OUTPUT=['x','y','z','elbowX','elbowY','elbowZ','freeFront','freeElbow','chestYaw','clavicle']
@lru_cache(2)
def field(file=None):
    name=Path(file)if file else Path(os.environ['AM12_MODELS'])/'I8/stable.npz'
    with np.load(name,allow_pickle=False)as f:
        return {key:f[key]for key in f}
def estimate_hold(p,s,h,net=None):
    if net is None:net=field()
    a=69 if s<0 else 83
    stream=observations(p[1],p[a],p[a+1],p[a+2],p[a+3],p[154-a],s,h)
    X=load_basis(stream,h,int(net['mode']))
    y=X@net['coef']
    magnitude=net['scale']
    predicted=smooth(magnitude*np.tanh(y/magnitude),h*.024)
    return dict(zip(OUTPUT,(predicted*net['admit']).T))
