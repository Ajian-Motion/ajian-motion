"""Empty-handed counterbalance on top of a single generated stance trajectory."""
from kin12 import *
from balance_response13 import direction,infer
from catch_balance13 import RecoverStop,balance_stop
from dataclasses import dataclass,asdict
from action12 import arm_vectors
from arm_margin13 import reserve
@dataclass
class FreeRecovery(RecoverStop):
    react:float=.77
    delay:float=.0
    height_response:float=.0
    give_space:float=.0
def align_arm(x,a,net,power,lag=0.,lift=0.):
    if power==0.:return x
    p,r=fk(x);t=a.t;h=a.hz
    pred=infer(p,t,net)
    facing=direction(p)
    weights=smoother(a.relative,-.142,.253)*(1.-smoother(a.u,.534,.93))
    base=ry(facing)
    strength=np.clip(.55+.5*a.p.force,.57,1.)*power
    out=x.copy()
    for j,s in [(7,-1),(33,1)]:
        v=pred[s]
        shoulder=mv(tr(base),v[:,:3])
        lower=mv(tr(base),v[:,3:])
        # Preserve the motion of the same wrist relative to the forearm, and
        # use the learned direction only while the arms are balancing.
        old=mv(tr(base),unit(p[j+1]-p[j]))
        fore=mv(tr(base),unit(p[j+2]-p[j+1]))
        def local(q):
            when=t-lag
            v=smooth(q,.06*h)
            return unit(np.column_stack([np.interp(when,t,a)for a in v.T]))
        up=local(shoulder);down=local(lower)
        up[:,0]=s*np.maximum(.061,s*up[:,0])
        over=np.maximum(.0,-.68-down[:,1])+.02
        surge=weights*np.clip(.38+.69*a.p.force,.0,1.)
        push=lift*surge
        up[:,1]+=push*(.067+.122*abs(up[:,0]))
        down[:,1]+=push*(.05+.23*over)
        b=unit(up);c=unit(down)
        # Average directions on the sphere; bound the arm's angular response
        # if a fast step would otherwise snap the hand to the other side.
        gain=np.clip(strength,.0,1.)
        uu=unit(mix(old,b,gain))
        vv=unit(mix(fore,c,gain))
        W=weights*.98
        target={j-1:r[j-1]}
        arm_vectors(target,s,facing,uu,vv,curl=.15)
        rot0=blend(r[j],target[j],W)
        rot1=blend(r[j+1],target[j+1],W)
        # Shoulder and elbow only; each local wrist and finger frame is unchanged.
        for k,value in [(j,tr(r[j-1])@rot0),(j+1,tr(rot0)@rot1)]:
            world=tr(B[par[k]])@value@B[k]
            slot=3+index[k]*4
            qq=quat(world)
            src=x[:,slot:slot+4]
            qq=np.where((dot(qq,src)<.0)[:,None],-qq,qq)
            out[W>0,slot:slot+4]=qq[W>0]
    return fixq(out)
def reactive(cfg,debug=False,stop_net=None,arm_net=None):
    q=FreeRecovery(**cfg)if isinstance(cfg,dict)else cfg
    if not .0<=q.react<=1. or abs(q.delay)>.122 or not .0<=q.height_response<=1.2:raise ValueError('Unsupported free-arm response')
    x,a=balance_stop(q,True,stop_net)
    x=align_arm(x,a,arm_net,q.react,q.delay,q.height_response)
    if q.give_space:
        if not 0.<q.give_space<=1.:raise ValueError('Invalid clearance weight')
        rho=smoother(a.relative,-.179,.247)*(1.-smoother(a.u,.869,.992))
        x=reserve(x,a.t,rho*q.give_space)
    return (x,a)if debug else x
