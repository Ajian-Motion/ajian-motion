"""Re-use the learned 11.5 two-hand statistics and learned residual.
Only incoming wrist intent and the two moving ankles enter the network."""
from action12 import *
from functools import lru_cache
from scipy.ndimage import map_coordinates
COORDS=('shift','lower','advance','lean','side','twist','slope','pelvis','roll','left','right')
CONTROL_SCALE=np.array([.079,.086,.112,15.,8.,15.,7.,13.,6.,.155,.155])
CONTROL_MIN=np.array([-.36,-.07,-.46,-24.,-40.,-64.,-29.,-51.,-25.,-.34,-.34])
CONTROL_MAX=np.array([.36,.47,.48,79.,40.,64.,29.,51.,25.,.525,.525])
SWAP_IN=np.array([-1.,1.,1.,1.,-1.,-1.,1.,-1.,-1.,1.])
SWAP_OUT=np.array([-1.,1.,1.,1.,-1.,-1.,-1.,-1.,-1.,1.,1.])
@lru_cache(1)
def coord_net():
    with np.load(model_folder()/'I6/whole115.npz',allow_pickle=False)as n:return dict(n)
def undo_flip(y):
    z=y*SWAP_OUT;z[:,[-2,-1]]=z[:,[-1,-2]]
    return z
def policy_one(net,x,hz):
    b=net['grid']
    c=(x[:,:5]-[-1.25,-2.,-.25,-.60,-1.32])/[.205,.20,.184,.277,.284]
    c=np.clip(c,.0,np.array(b.shape[:-1])-1).T
    base=np.stack([map_coordinates(b[...,j],c,order=1,mode='nearest')for j in range(len(COORDS))],1).astype(float)
    n=len(x);i=np.arange(n);a=[x]
    for lead in (2./15,5./15):
        k=max(1,round(lead*hz))
        fore=x[np.minimum(n-1,i+k)];rear=x[np.maximum(0,i-k)]
        a.extend([.5*(fore-rear),.5*(fore+rear)-x])
    input0=np.clip((np.hstack(a)-net['u'])/net['s'],-3.8,3.8)
    p=np.tanh(input0@net['w0']+net['b0'])
    p=np.tanh(p@net['w1']+net['b1'])
    return base,p@net['w2']+net['b2']
def estimate_support(x,hz,mode='trained'):
    assert x.ndim==2 and x.shape[1]==10 and mode in ('trained','statistics')
    net=coord_net()
    b,p=policy_one(net,x,hz);r,q=policy_one(net,x*SWAP_IN,hz)
    y=.5*(b+undo_flip(r))
    if mode=='trained':y=np.clip(y+.5*CONTROL_SCALE*(p+undo_flip(q)),CONTROL_MIN,CONTROL_MAX)
    return y
def body_response(left,right,feet,h,hz,mode='trained'):
    l,r=[f['ank']for f in feet]
    foot=smooth(.5*(l+r),.139*hz)
    level=smooth(np.minimum(l[:,1],r[:,1]),.065*hz)
    to=ry(-h)
    leg=length(L[70])+length(L[71])
    arm=length(L[8])+length(L[9])
    trunk=.36342084591382395
    mid=mv(to,(left+right)*.5-foot)
    mid[:,1]=.5*(left[:,1]+right[:,1])-level-leg-trunk
    v=mv(to,np.gradient(foot,axis=0)*hz)
    a=mv(to,r-l)
    x=np.column_stack([mid/arm,mv(to,right-left)/arm,a[:,0]/leg,a[:,2]/leg,v[:,0]/leg,v[:,2]/leg])
    y=estimate_support(smooth(x,.04*hz),hz,mode)
    mix0=shift(y,.042*hz)
    result=smooth(mix0,.068*hz)*.73+smooth(shift(y,.069*hz),.137*hz)*.27
    return dict(zip(COORDS,result.T))
def shift(v,samples):
    return sample(np.arange(len(v),dtype=float),v,np.arange(len(v),dtype=float)+samples)

