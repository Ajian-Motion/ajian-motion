"""Read the requested trajectory before generating a pose. Predict the distribution
of viable support phases, then adjust the oscillator once at the entrance.
The alpha channel expresses how much evidence the local study supplies.
"""
from bend13 import *
from transfer13 import features,distribution,ring,energy,PHASES,weights
from types import SimpleNamespace
EVAL_T=np.linspace(-.66,.66,67)
def path_summary(t,h,v,center,sign):
    # Express the same path in a frame where the turn is to the right.
    tau=EVAL_T+center
    angle=np.interp(tau,t,h);pace=np.interp(tau,t,v)
    return features((angle-angle[len(tau)//2])*sign,pace,EVAL_T)[0]
def predict(model,s):
    design=s.copy()
    # Clip features only for predicting the prior. Never change actual
    # travel speed or direction to increase reported confidence.
    design[0]=np.clip(design[0],.64,3.21)
    design[1]=np.clip(design[1],.51,2.1)
    design[2]=np.clip(design[2],-.42,.43)
    design[3]=np.clip(design[3],.682,1.083)
    design[4]=np.clip(design[4],.43,.875)
    p=distribution(model,design[None,:])[0]
    z=np.sum(p*np.exp(2j*np.pi*PHASES))
    uncertainty=abs(z)
    # Evidence in the fast group falls off markedly. Do not invent
    # certainty in a preferred support when velocity exceeds the range.
    trust=(1.-smoother(s[0],1.93,3.226))*(1.-.82*smoother(abs(s[2]),.217,.62))
    trust*=smoother(s[1],.25,.685)*(1.-.874*smoother(s[1],2.12,2.89))
    trust*=smoother(s[3],.47,.716)
    trust*=smoother(uncertainty,.206,.621)
    return p,float(trust)
def timing(p):
    # Pick the highest density mode, preserving a minority mode when
    # needed. The sub-bin estimate is continuous around the circular seam.
    j=int(np.argmax(p));u,v,w=np.log(np.maximum(1e-7,p[[(j-1)%len(p),j,(j+1)%len(p)]]))
    d2=u-2*v+w
    return ((j+np.clip(.5*(u-w)/min(-1e-6,d2),-.5,.5))/len(p))%1.
def actuator(q,target):
    # Coarse alignment against the running and walking oscillators,
    # in cycles. Fine calibration remains separate.
    center=.263-.019*smoother(q.apex,1.19,2.98)
    return float((target+center+.50*(q.turn>0))%1.)
def strategy(t,h,v,q,clock,net,override=None):
    pre=path_summary(t,h,v,q.centre,np.sign(q.turn))
    w=net if net is not None else weights()
    p,trust=predict(w,pre)
    candidate=timing(p)
    if override is not None:
        candidate=override
        trust=1.
    goal=actuator(q,candidate)
    delta=float(ring(goal-clock))
    correction=delta*trust
    return SimpleNamespace(confidence=trust,request=pre,weights=p,old=clock,raw=goal,delta=correction,guess=candidate,new=(clock+correction)%1.)
class TurnClock(Timeline):
    def __init__(self,q,net,override=None,unchanged=False):
        self.bend=q;self.net=net;self.override=override;self.unchanged=unchanged
        super().__init__(command(q))
        if len(self.p.angles) and np.ptp(self.heading)>1.e-6:
            from steer12 import learned_turn
            learned_turn(self)
    def decode(self):
        q=self.bend
        reference=float(np.interp(q.centre,self.t,self.phi)%1.)
        ctrl=strategy(self.t,self.heading,self.v,q,reference,self.net,self.override)
        self.support13=ctrl
        if not self.unchanged:
            # Free starting foot for an independent clip. When a previous
            # pose pins the incoming phase the linked solver handles timing.
            self.phi=self.phi+ctrl.delta
        super().decode()
def phase_only(params,debug=False,*,net=None,override=None,unchanged=False):
    q=Bend(**params)if isinstance(params,dict)else params
    a=TurnClock(q,net,override,unchanged)
    y=render(a)
    return (y,a)if debug else y
