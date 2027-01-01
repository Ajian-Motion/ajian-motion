"""Interpret drift in the character's forward frame. Preserve each planted foot."""
from catch_arm13 import *
from dataclasses import replace
from types import SimpleNamespace as NS
from action12 import envelope
from feet12 import bend_chain
from scipy.interpolate import CubicSpline
@dataclass
class RecoverDirected(FreeRecovery):
    policy:str='address'
    transfer:float=1.
    tails:float=1.
def carry(x,a,gain):
    if not gain:return x
    t=a.relative
    z=t-a.catch
    pred=a.q.path
    if a.p.right:pred=pred*[-1.,1.,1.]
    residual=x[:,:3]-pred
    h=a.hz
    gate=smoother(z,-.397,-.145)*(1.-smoother(z,.246,.548))
    sig=.071*h
    # Smooth only the lateral and longitudinal departure from the speed
    # command at weight change. Keep the vertical load and all foot targets.
    correction=smooth(residual,sig)-residual
    correction[:,1]=0.
    correction=.031*np.tanh(correction/.031)
    dv=np.gradient(residual,t,axis=0)
    risk=float(np.max(length(dv*gate[:,None])))
    intensity=gain*ease(risk,.28,.72)
    if not intensity:return x
    p,r=fk(x)
    shift=correction*(intensity*gate)[:,None]
    demands=[]
    for j in (69,83):
        hip=p[j];d=hip+shift-p[j+2]
        cap=np.maximum(LEG-.0022,length(hip-p[j+2]))
        y=np.sqrt(np.maximum(.002,cap*cap-length(flat(d))**2))
        demands.append(d[:,1]-y)
    dy=envelope(np.maximum(*demands),.042*h,.00034)
    shift[:,1]-=dy*smoother(gate,.001,.166)
    for j in (69,83):
        hk=p[j+1]-p[j];target=p[j+2]
        ori=unit(target-p[j])
        v=hk-ori*dot(ori,hk)[:,None]
        hip=p[j]+shift
        swivel=mv(align(ori,unit(target-hip)),v)
        knee,foot=bend_chain(hip,target,unit(swivel),length(L[j+1]),length(L[j+2]))
        r[j]=align(hk,knee-hip)@r[j]
        r[j+1]=align(target-p[j+1],foot-knee)@r[j+1]
    out=fixq(from_world(x[:,:3]+shift,r))
    for j in ids:
        if j in (69,70,71,83,84,85):continue
        k=3+4*index[j];out[:,k:k+4]=x[:,k:k+4]
    out[gate==.0]=x[gate==.0]
    a.pass_reaction=NS(shift=shift,risk=risk,intensity=intensity)
    return fixq(out)
def recovery_lag(x,a,gain):
    if gain<=0.:return x
    q=a.p;t=a.relative
    # A hand on the catching side can drop to assist. The opposite arm
    # returns later to oppose the roll, until the next step takes weight.
    rapid=ease(q.speed,1.69,3.01)
    danger=ease(q.force,.44,1.)
    side=ease(abs(q.turn),7.,24.)
    intensity=gain*np.clip(.59*rapid+.41*side,.0,1.)*(.7+.3*danger)
    if intensity<=.0001:return x
    p,r=fk(x)
    phase=t-a.peak
    tail=t-a.catch
    gate=smoother(phase,-.281,.103)*(1.-smoother(tail,.116,.782))
    big=1 if q.right else -1
    y=x.copy()
    for i,s in [(7,-1),(33,1)]:
        primary=(s==big)
        duration=(.135 if primary else .07)*intensity
        delay=duration*gate
        stamp=t-delay
        # Delay only generated shoulder and elbow action. Use the current
        # trunk axis and keep wrist/finger poses in their original local frame.
        for j in [i,i+1]:
            k=3+4*index[j]
            q0=x[:,k:k+4]
            w=CubicSpline(t,q0)(stamp)
            y[:,k:k+4]=unit(w)
        # Deliver a few extra degrees of opening on the falling side, while
        # angular momentum is high. Return follows the body's foot clock.
        parent=r[i-1]
        slot=3+4*index[i]
        local=B[par[i]]@mat(y[:,slot:slot+4])@tr(B[i])
        impulse=smoother(phase,-.285,.035)*(1.-smoother(tail,.178,.597))
        ang=np.clip((.215 if primary else .078)*intensity*impulse,.0,.24)
        roll=xyz(t*.0,t*.0,s*ang)
        result=quat(tr(B[par[i]])@roll@local@B[i])
        orig=y[:,slot:slot+4]
        y[:,slot:slot+4]=np.where((dot(orig,result)<0.)[:,None],-result,result)
    return fixq(y)
def catch_direction(cfg,debug=False,stop_net=None,arm_net=None):
    p=RecoverDirected(**cfg)if isinstance(cfg,dict)else cfg
    if p.policy not in ('address','legacy'):raise ValueError('Expected address or legacy')
    if not .0<=p.tails<=1. or not .0<=p.transfer<=1.:raise ValueError('Recovery settings must be in [0, 1]')
    q=p
    if p.policy=='address':
        # The underlying field is evaluated on the actor's left side. It is
        # reflected once at the very end, including the disturbed shoulder.
        q=replace(p,drift=abs(p.drift)*(1. if p.right else -1.))
    x,a=reactive(q,True,stop_net,arm_net)
    if p.finish=='stand':
        x=carry(x,a,p.transfer)
        x=recovery_lag(x,a,p.tails)
        if q.give_space and p.tails:
            x=reserve(x,a.t,smoother(a.relative,-.147,.25)*(1.-smoother(a.u,.89,.991)),.086)
    return (x,a)if debug else x
