"""Support-aware knee swivel for a change of travel direction.
Resolve the swing leg against its loaded neighbour. Respect the contact by
allowing the hip to orient the free knee instead of pushing the ankle.
"""
from carve13 import *
from feet12 import bend_chain

@dataclass
class Passage(Carve):
    separation:float=.16
    rotate:float=.29
    angular_falloff:float=.048
    effort:float=.976

def gap(a,r,theta):
    knees=[];ankles=[]
    hip=r[1]
    for k,(f,l)in enumerate(zip(a.feet,(69,83))):
        at=a.root+mv(hip,L[l])
        v=mv(ry(a.h+f['pole']+theta[:,k]),EZ)
        m,u=bend_chain(at,f['ank'],v,length(L[l+1]),length(L[l+2]))
        knees.append(m);ankles.append(u)
    return np.stack(knees,1),np.stack(ankles,1)

def near_gap(knee,ankle):
    # Closest points of paired line segments. A short fixed-point iteration
    # includes crossed shins without tracking a dense grid at every timestep.
    u=ankle[:,0]-knee[:,0];v=ankle[:,1]-knee[:,1]
    r=knee[:,1]-knee[:,0]
    a=dot(u,u);b=dot(u,v);c=dot(v,v);d=dot(u,r);e=dot(v,r)
    x=np.clip((c*d-b*e)/np.maximum(.00000001,a*c-b*b),0.,1.)
    y=np.clip((b*x-e)/c,0.,1.)
    x=np.clip((b*y+d)/a,0.,1.)
    return x,y,r+v*y[:,None]-u*x[:,None]

def knees_before_exit(a,r,b):
    hz=a.p.hz;n=len(a.t);d=a.cut
    original=np.zeros((n,2))
    local=a.R[:,:,0]
    free=np.column_stack([1.-np.clip(f['lock'],0,1)for f in a.feet])
    q=original.copy()
    width=b.separation+.004*d.fast
    for _ in range(2):
        k,ank=gap(a,r,q)
        i,j,span=near_gap(k,ank)
        sep=length(span)
        # Allow projected crossings at different depths; reserve greater
        # width at the knee than at the ankle.
        close=(width-.042*np.minimum(1.,.5*(i+j)))
        if np.all(sep>close):break
        f=np.maximum(.0,close-sep)
        side=dot(span,local)
        sidewant=.59*close
        fixed=.012*np.logaddexp(.0,(sidewant-side)/.012)
        f=mix(f,fixed, .72*(1.-smoother(sep,close*.9,close*1.31)))
        f*=1.-smoother(sep,close*.87,close*1.37)
        f*=d.active
        # Linearized separation change at each joint. Do not force
        # an inward twist if the foot already points shallowly out.
        dk=(gap(a,r,q+.001)[0]-k)*1000.
        direction=unit(.52*unit(span)+.74*local)
        gain=dot(dk,direction[:,None,:])*np.stack((1.-i,1.-j),1)
        gain[:,0]*=-1.
        weight=(.61+.39*free)**2
        power=(gain*gain*weight).sum(1)
        shift=(gain*weight)*(f/np.maximum(.0062,power))[:,None]
        delta=np.clip(shift,[-b.rotate,-.027],[.027,b.rotate])
        q=smooth(np.clip(q+delta*b.effort,-b.rotate,b.rotate),b.angular_falloff*hz)
        if np.max(abs(q))<.0005:break
    a.clear13=q
    if np.max(abs(q))<.0002:return
    for j,f in enumerate(a.feet):f['pole']+=q[:,j]
    solve_legs(a,a.feet,r)

def bend_and_go(params=None,debug=False,*,model=None,adjust=None):
    q=Redirect(**params)if isinstance(params,dict)else params or Redirect()
    b=adjust or Passage()
    a=prep(q,learned()if model is None else model,b)
    r=locomote(a,b)
    knees_before_exit(a,r,b)
    x=finish(a,r)
    return (x,a)if debug else x
