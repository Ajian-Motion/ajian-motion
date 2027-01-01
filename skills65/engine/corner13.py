"""M8 turn planner. One generated performance per hypothesis. No lookups,
in-place retiming, or stored reference frames at runtime.
The high-level caller specifies the route, locomotion and any incoming phase.
"""
from stepping13 import *
from upper13 import response as upper_response, upper_model
from touchdown13 import solve_approach
from contact13 import data as lift_model
from typing import Optional
@dataclass
class Corner(Bend):
    plan:str='select'
    entry_free:bool=True
    # Zero upper gain leaves the familiar torso response active.
    upper:float=1.
    repair:str='adaptive'
    flags:str='mix'
    def checked(self):
        super().checked()
        if self.plan not in ('base','swing','forecast','select','outer','phase'):
            raise ValueError('Bad policy')
        if self.repair not in ('plain','adaptive','brake','place')or self.flags not in ('mix','constant','profile'):
            raise ValueError('Bad contact model')
        if type(self.entry_free)is not bool or not 0<=self.upper<=1.1:raise ValueError('Bad control')
        return self
def decision(q,obs,config):
    # The old timing remains a candidate whenever the scene does not
    # require a particular foot. Do not force a mirrored shift at speed.
    if not q.entry_free or q.plan=='swing':return [None]
    if q.plan=='outer':return [0.]
    if q.plan in ('forecast','phase'):return ['forecast']
    degree=config.confidence
    s=[None]
    if degree>.054:
        s.append('forecast')
        phase=config.guess
        width=.054+.047*(1.-degree)
        # Preserve freedom around the observed modal timing. Check both
        # sides, particularly when the original clock lies between modes.
        s+=[(phase-width)%1.,(phase+width)%1.]
        if degree<.64:s.append(phase)
    elif q.apex>1.67:
        # At running speed a confident foot preference is often absent.
        # Try two adjacent clocks without assuming a change of gait.
        s.extend([float((config.old-.5*(q.turn>0)-.254+shift)%1.)for shift in (-.131,.131)])
    return s
def rate(x,a,ctrl,prior):
    q=a.bend;t=a.t[a.window];n=q.hz
    tau=t-q.centre
    m=abs(tau)<(.5*q.width+.193)
    # The peak of a velocity signal alone need not be a gesture. Use the
    # commanded time centre for scoring, not the time the foot happened to land.
    p,r=fk(x,full=False);h=a.h[a.window]
    delta=mv(ry(-h),p[85]-p[71])
    side=np.sign(q.turn)
    stride=delta[:,2]*side
    weight=np.exp(-.5*(tau/.088)**2);weight/=weight.sum()
    being=np.arctan2(np.dot(stride,weight),np.dot(np.gradient(stride,t),weight)/(2*PI*1.2))/(2*PI)
    model_pref=float(-energy(prior.weights,being))*prior.confidence
    g=np.stack([ground(p,r,j)for j in (71,85)],1)
    v=length(np.gradient(smooth(g,n*.017),t,axis=0))
    alt=np.min(g[:,:,:,1],axis=2)
    walk=np.column_stack([f['lock'][a.window] for f in a.feet])
    near=m[:,None]&(walk<.24)&(alt<.025)
    under=smoother(.02-alt,.0,.015)*near*smoother(v.min(2),1.05,2.42)
    skim=float((under*under).sum()/n)
    # Use the minimum of the points that are actually low, not a free
    # point on a rolling heel. Gate by the planned lock window.
    motion=np.min(np.where(g[:,:,:,1]<.017,v,10.),axis=2)
    lock=m[:,None]&(walk>.94)&(alt<.012)
    drift=float(np.mean(np.minimum(1.4,motion[lock])**2))if np.any(lock)else .20
    knee_gap=length(p[70]-p[84])
    ankle_gap=length(p[71]-p[85])
    knee_overlap=float(np.maximum(.088-knee_gap[m],0.).max())
    foot_overlap=float(np.maximum(.093-ankle_gap[m],0.).max())
    v0=np.gradient(smooth(x[:,:3],n*.055),t,axis=0)
    flow=mv(ry(-h),v0)
    acc=np.abs(np.gradient(np.gradient(x[:,1],t),t))
    accel=np.percentile(acc[m],97)
    paths=np.mean((length(flat(v0))[m]-a.v[a.window][m])**2)
    leg_speed=[]
    for j in (69,83):
        a0=angle(p[j+1]-p[j],p[j+2]-p[j+1])
        dv=np.gradient(a0,t)/RAD
        leg_speed.append(np.max(np.abs(np.gradient(dv,t)[m])))
    # Penalise spikes, accidental reversals and clear collisions. Do not
    # simply pick the slowest, least expressive clock.
    shock=max(leg_speed)
    ratio=float(np.mean(flow[m,2]<.38*a.v[a.window][m]))
    risk=2.7*skim+.97*drift+.61*paths+.0048*accel+.019*(max(0.,shock-16660.)/10900.)**2
    risk+=27.*knee_overlap+35.*foot_overlap+1.587*ratio
    adjust=abs(float(ring(ctrl.new-prior.old)))
    preference=.693*model_pref
    preserve=adjust*(.09+.296*(1.-prior.confidence))
    return dict(score=float(risk+preference+preserve),fitness=float(risk),data=float(preference),effort=preserve,
        observed=float(being),delta=adjust,confidence=prior.confidence,leadMin=float(np.min(flow[m,2])),skim=skim,
        contact=drift,spike=float(shock),jerk=float(accel),spacing=float(ankle_gap[m].min()))
def plan(q,net,upper,lift):
    # Generate one impulse clock, then independently re-solve the complete
    # body for each candidate. Every candidate shares the same path and seed.
    initial=TurnClock(q,net,None,unchanged=True)
    c=initial.support13
    c.delta=.0;c.new=c.old
    turns=decision(q,None,c)
    trials=[];states=[]
    for choice in turns:
        if choice is None:a=initial
        elif choice=='forecast':a=TurnClock(q,net)
        else:a=TurnClock(q,net,choice)
        ctrl=a.support13
        if any(abs(float(ring(ctrl.new-s)))<.012 for s in states):continue
        states.append(ctrl.new)
        ctrl.confidence=c.confidence
        if q.plan not in ('phase','swing')and q.upper>0:upper_response(a,upper,q.upper)
        if q.plan=='phase':
            x=render(a)
        else:x=solve_approach(a,lift,q.repair,guard=q.flags)
        val=rate(x,a,ctrl,c)
        if not np.isfinite(x).all() or not np.isfinite(val['score']):raise ValueError('Unstable motion')
        trials.append((val,x,a,choice))
    j=min(range(len(trials)),key=lambda k:trials[k][0]['score'])
    v,x,a,foo=trials[j]
    a.choice=j;a.scores=[dict(vv,option=opt)for vv,_,__,opt in trials]
    return x,a

def corner(args=None,debug=False,*,models=None):
    q=Corner(**args)if isinstance(args,dict)else args or Corner()
    q.checked()
    if q.plan=='base':return baseline(q,debug)
    if models is None:models=(weights('M8'),upper_model('M8'),lift_model('M8'))
    x,a=plan(q,*models)
    a.events=[['进弯前',q.before-.302],['开始转向',q.before],['换重心',q.centre],['出弯',q.before+q.width]]
    return (x,a)if debug else x
