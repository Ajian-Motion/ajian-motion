"""Carry level running effort into the first riser, and use a count of short steps
on the lower landing to rebuild stride length, at continuous phase.
This controller never changes the specified stair positions or pivot height."""
from landing12 import QuickReturn,set_passes
from energy_stairs12 import *
from switchrun12 import return_run
from kin12 import lin
@dataclass
class ThroughReturn(QuickReturn):
    approach:float=4.49
    before:int=7
    after:int=9
    runout:float=4.31
    small_steps:int=2
    carry_in:float=1.
    drive_out:float=1.
    def closed(self):
        super().closed()
        if self.small_steps not in (2,3) or self.after<self.small_steps+3:
            raise ValueError('Use 2 or 3 quick steps and leave at least three further steps')
        if self.before<4 or not (0.<=self.carry_in<=1. and 0.<=self.drive_out<=1.):
            raise ValueError('Need at least four incoming steps and response weights in [0,1]')
        return self
def seconds(speed):
    return 60./np.interp(speed,[1.97,2.4,3.4,4.2,5.,5.6],[168.,174.,192.,204.,211.,220.])
def plan(g,p,q):
    k=g['k']
    old=np.diff(g['times'],prepend=g['times'][0]-(g['times'][1]-g['times'][0]))
    if p.rise>0.:
        on=k<=0;u=k[on].astype(float)
        # The next actual tread gives the target horizontal speed. Spread
        # shortening over the last flat steps and preserve the last push.
        tau=old[k==1][0];v=p.skip*p.tread/tau
        cruise=q.approach
        slow=1.-smoother(u,-3.64,-1.)
        fade=smoother(u,-2.54,2.02)if p.skip==2 else smoother(u,-3.31,1.723)
        dt0=seconds(cruise)
        du=mix(dt0,tau,smoother(u,-3.59,1.16))
        du*=1.+.24*(np.clip(old[on]/du,.94,1.05)-1.)*slow
        target=mix(cruise,v,fade)
        width=target*du
        width[-1]=np.clip(width[-1],.466 if p.skip==1 else .682,.739 if p.skip==1 else .945)
        set_passes(g,on,mix(old[on],du,q.carry_in),mix(g['wide'][on],width,q.carry_in),p)
        # Increase cadence slightly over the first two risers. The horizontal
        # projection recedes as the pelvis climbs, and the first loaded leg
        # does not need a separate slow pass between the two gaits.
        all_dt=np.diff(g['times'],prepend=g['times'][0]-.3)
        first=(k==1)|(k==2)
        shorten=(.066 if p.skip==2 else .07)*q.carry_in
        new_dt=np.maximum(.214,all_dt[first]*(1.-shorten*np.array([1.,.379])))
        set_passes(g,first,new_dt,g['wide'][first].copy(),p)
    else:
        on=k>g['n'];u=k[on]-g['n']
        n=q.small_steps;v=q.runout
        end=v*seconds(v);floor=p.tread
        # The first few placements stay short but do not pause. The final
        # short step is already a push, before the arms and legs open up.
        tau=old[k==g['n']][0];r=lin(u,1,n)
        tiny=np.clip(floor+.023,.305,.377)+.036*(n-2)*r+.061*r
        openup=smoother(u,n-.54,n+2.88)
        # Short stride duration follows the descent, longer flight on the flat.
        tempo=smoother(u,n-.893,n+2.92)
        w=mix(tiny,end,openup)
        dt=mix(np.clip(tau*.97+.003,.199,.244)+.003*r,seconds(v),tempo)
        set_passes(g,on,mix(old[on],dt,q.drive_out),mix(g['wide'][on],w,q.drive_out),p)
def power(a,q):
    b=a.passClock;hz=a.p.hz;g=a.schedule
    if a.p.rise>0:
        w=smoother(b,-3.89,-1.77)*(1.-smoother(b,-.74,1.32))*q.carry_in
        # Keep the waist inclined through the last flat contact. Distribute the
        # contribution between pelvic pitch and thoracic pitch while facing the steps.
        fwd=a.y['pitch']*.73+.031+a.extra_lean
        target=.437+.019*smoother(b,-1.92,.69)
        delta=.908*w*(target-smooth(fwd,.103*hz))
        a.add_hip_pitch+=delta*.779
        a.extra_lean+=delta
        a.eyes+=.029*w
        a.y['chest_yaw']*=1.+.084*w
    else:
        u=b-g['n'];n=q.small_steps
        w=smoother(u,-.36,n-.21)*(1.-smoother(u,n+.877,n+3.29))*q.drive_out
        w*=ease(q.runout,2.6,4.23)
        # Recover the flat-running hip lead across all the short steps.
        # Applying the entire 14cm offset at once would add a false
        # horizontal surge on the first contact.
        shift=-.055*smoother(u,-.49,1.16)*(1.-smoother(u,n-.92,n+1.59))*q.drive_out
        a.depth+=shift
        a.root[:,2]+=shift
        # Anticipate the longer stride with the trunk while the step is
        # still compact. Let it reach the regular running pitch gently.
        impulse=np.exp(-((u-n+.185)/1.23)**2)
        prepare=impulse*(1.-smoother(u,n+.18,n+.978))
        extra=(.065*prepare-.028*smoother(u,n+.24,n+1.17))*w
        a.add_hip_pitch+=w*.069+.66*extra
        a.extra_lean+=w*.091+extra
        a.eyes-=w*.038+.47*extra
        a.y['chest_yaw']*=1.+.169*w
        # Counter-swing starts with the push, without the hand reaching out first.
        for pre in ('l_','r_'):
            for part,amt in [('up_arm',.138),('fore',.126)]:
                term=a.y[pre+part];term+=amt*w*(term-smooth(term,.211*hz))
def through(spec,debug=False):
    if isinstance(spec,dict):spec=ThroughReturn(**spec)
    return return_run(spec,debug)

