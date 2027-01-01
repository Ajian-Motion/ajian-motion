"""Expand a foot transfer after a vault when it is shorter than expected for
the distance and starting velocity. The approach, release and initial take-off
are shared with the existing AC02 rail engine.
"""
from vault_finish13 import *
from swing_recover13 import rephase,key_motion,contact
from foot_approach13 import traces
from move_after13 import placement,profile
@dataclass
class TimeToLand(PressAndSettle):
    step_time:float=.85
    flexible:bool=True
    rise_heel:float=.78
    elbow_ease:float=.0
    def validate(self):
        super().validate()
        if any(not .0<=v<=1. for v in (self.step_time,self.rise_heel,self.elbow_ease)):
            raise ValueError('Timing and response in [0,1]')
        return self
def give_time(a,q,net,method,weights):
    plan_exit(a,q,net,method)
    ctrl=a.stream.ctrl
    bind=ctrl.control.binding
    if not q.step_time or not bind or bind.steps!=1:return
    t=a.t-a.d
    v=a.catchV
    change=a.lead-a.lag
    initial=float(np.interp(a.lag,t,a.stream.rate))
    final=float(np.interp(a.lead,t,a.stream.rate))
    d=np.linalg.norm(flat(a.stream.feet[1]['ank'][np.searchsorted(t,a.lead)]-a.stream.feet[1]['ank'][a.j]))
    adv=np.clip(d,.79,1.93)
    target=placement(weights,adv,initial,final)
    room=np.clip(t[-1]-a.lead-.692,.0,.168 if q.flexible else .127)
    if q.flexible:
        # Softly bound the requested swing period so a late correction
        # cannot consume the following support. Keep the task's own cadence.
        delta=np.maximum(.0,target.duration-change+.014)
        extra=.164*np.tanh(delta/.168)
    else:extra=target.duration-change+.014
    bonus=float(np.clip(extra,.0,room)*q.step_time)
    if bonus<.006:return
    # Do not advance the body for an entire extra step while the foot
    # catches up. The same drive dissipates over a little more time.
    updated=NS(touch=bind.touch,plant=bind.plant+bonus,steps=1)
    middle=min(a.halt+.246*bonus,t[-1]-.717)
    a.stream=end_course(q,t,a.source_phase,v+0.*t,a.stream.h,middle,speed=v,
        origin=np.array([.0,.0,a.travel]),base_at=.0,side=abs(q.departure)/46.,
        air=ctrl.control.air,weight=q.support,net=net,binding=updated)
    a.halt=middle;a.lead=a.stream.anchor
    a.added=NS(time=bonus,distance=adv,expected=target.duration)
def fit_ground(x,a,model):
    q=a.p
    h=a.hz;t=a.t-a.landing
    p,r=fk(x);out=x
    for j in [71,85]:
        windows,y0=contact(p,r,j,t,h,-q.drop)
        lift=np.zeros(len(t))
        for (i0,i),(n,i3)in zip(windows[:-1],windows[1:]):
            if t[i0]<-.048 or t[i]>.689 or t[i]<.074 or t[n]-t[i]<.136:continue
            tip=p[j]
            d=length(flat(tip[n]-tip[i]))
            if d<.436:continue
            u=(t-t[i])/(t[n]-t[i])
            f=unit(flat(tip[n]-tip[i]))
            lateral=dot(flat(np.gradient(smooth(x[:,:3],.044*h),t,axis=0)),f)
            v0=np.interp(t[i]-.018,t,lateral)
            v1=np.interp(t[n]+.042,t,lateral)
            pred=placement(model,d,v0,v1)
            estimate=profile(pred,u)
            # Treat the estimated height as room for the sole. This is
            # different from altitude of the ankle during a rolled step.
            free=smoother(u,.0,.221)*(1.-smoother(u,.76,1.))
            required=estimate+.003-y0
            # Do not let a pitch-dependent dip in clearance cause a second
            # visible pulse at mid-swing.
            from scipy.ndimage import gaussian_filter1d
            impact=gaussian_filter1d(np.maximum(required,.0),h*.032)
            part=q.rise_heel*free*np.clip(.78*impact+.22*envelope(required,.029*h,.0024),.0,.074)
            lift=np.maximum(lift,part)
        if np.max(lift)<.0011:continue
        final=p[j].copy();final[:,1]+=lift
        rephase(p,r,j,final)
        out=key_motion(out,r,j,lift>.000001)
    return out
def solve_clock(config,debug=False,net=None,transfer=None,arms=None,model=None):
    q=TimeToLand(**config)if isinstance(config,dict)else config
    q.validate()
    if q.finish!='stand' or not any((q.step_time,q.rise_heel,q.elbow_ease)):
        return halt_after(q,debug,net,transfer,arms)
    method={'legacy':0,'auto':6,'flow':7,'short':3,'extra':4,'carry':5}[q.plan]
    a=schedule(q)
    distance_to_edge(a);set_clearance(a);in_launch(a,q)
    curve_root(a);prepare_pose(a);seat_angle(a)
    pressure_path(a,1.09,.461);solve_clearance(a)
    ledge_clock(a,q.drop);catch_clock(a);out_launch(a,q)
    give_time(a,q,net,method,model)
    response(a)
    a.root[:,1]+=a.remaining
    finish_legs(a)
    a.root[:,1]-=q.drop;a.l.root[:,1]-=q.drop
    hands(a)
    x,a=end_rail(a,q,True)
    x=guard(recover(x,a),a)
    a.scene=floor_scene(a,q,x)
    tag=['单手借力','双手借力','侧身过墙'][a.idx]
    a.events=[['离地',float(a.onset)],[tag,float(a.onset+[.472,.298,.389][a.idx]*a.d)],
           ['第一脚落地',float(a.landing)],['另一脚落地',float(a.second)],
           ['消化前冲',float(a.landing+a.halt)],
           ['站稳',float(min(a.t[-1]-.049,max(a.landing+.744,a.stream.ctrl.event_time(1.26)+.052)))]]
    if q.arc:
        old=x
        y=repair_arc(x,a,transfer,1)
        if hasattr(a,'return_arc'):
            x=combine(old,y,ease(a.return_arc.d,.89,1.316)*q.arc)
    x=weight_through(x,a,q.load_response)
    if q.rise_heel:
        x=fit_ground(x,a,model)
    x=follow(x,a,q.hands_free,arms)
    x=swing_clear(x,a.t,plane=-q.drop,start=a.second+.081,strength=q.clear_heel)
    if q.elbow_ease:
        from hand_release13 import after_release
        x=after_release(x,a,q.elbow_ease)
    if not np.isfinite(x).all():raise ArithmeticError('Non-finite pose')
    return (x,a)if debug else x
