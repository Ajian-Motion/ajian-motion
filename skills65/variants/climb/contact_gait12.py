"""Place a walking/running boundary stride at an explicit stance phase."""
from action12 import *
from body12 import solve
def stride_at(t,phase,speed,hz,seed,origin=(0.,0.,0.),angular=(),rates=(),arm=1.,life=.85,style=None):
    if not len(t) or t[0]>0 or t[-1]<0: raise ValueError('origin is outside interval')
    shift=lambda keys:tuple((float(x-t[0]),float(v))for x,v in keys)
    p=Walk(seconds=float(t[-1]-t[0]),speed=speed,phase=0.,seed=seed,arm=arm,life=life,version='D_multi',hz=hz,
        gait=style or ('run'if speed>1.84 else 'walk'),angles=shift(angular),speeds=shift(rates))
    k=Timeline(p)
    current=np.interp(0.,t,k.phi[k.window])
    ph=float((phase-current)%1.)
    x,l=solve(replace(p,phase=ph),True)
    path=l.path[l.window]
    center=sample(t,path,[0.])[0]
    delta=np.asarray(origin)-center
    x[:,:3]+=delta
    b,r=fk(x)
    f={s:{k:np.array(li[k][l.window])for k in ('p','toe','yaw','pole','lift','phase','lock','newbend')}
       for s,li in zip((-1,1),l.feet)}
    return SimpleNamespace(root=x[:,:3],p=b,r=r,t=t,feet=f,path=path+delta,
        phase=l.phi[l.window],h=l.h[l.window],rate=l.v[l.window],hz=hz)

