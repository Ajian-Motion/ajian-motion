"""When a pause is specified, request a true zero in the speed plan.
Keep the feet fully planted while weight, gaze and hands bridge the stop.
Low-frequency movement within the stance is deliberately retained.
"""
from restart13 import *
from dataclasses import asdict

@dataclass
class Hold(CatchGo):
    pause_type:str='wait'
    active_hands:float=.83
    def closed(self):
        super().closed()
        if self.pause_type not in ('wait','pass') or not .0<=self.active_hands<=1.23:
            raise ValueError('pause_type must be wait or pass')
        if len(self.turns) and any(abs(b[1]-a[1])>75. for a,b in zip(self.turns,self.turns[1:])):
            raise ValueError('large-angle reversal should use a change-of-direction task')
        return self

def held_path(a):
    # Keep the speed ramps in the original physical clock, redraw only the
    # near-rest shoulders, then re-integrate and solve the contact times.
    t=a.t;p=a.p;v=a.v.copy();n=p.hz
    delays=[v[1] for v in p.levels if v[0]==.0]
    assert len(delays)==len(a.stops)
    for delay,s in zip(delays,a.stops):
        s.dwell=float(delay)
        if s.before is None or s.after is None:continue
        i=s.before;j=s.after
        shoulder=min(.291,max(.131,min(s.at-i.tc,j.tc-s.at)-delay*.5-.065))
        free=abs(t-s.at)-.5*delay
        warp=smoother(free,.0,shoulder)
        v*=warp
    a.command_hold=v.copy();a.v=v
    a.s=integrate(v,t)
    a.route_length=float(a.s[a.window][-1]-a.s[a.pad])
    h=interpolate((a.s-a.s[a.pad])/max(a.route_length,.001),p.turns,p.heading)*RAD
    a.heading=h
    a.heading_speed=np.gradient(h,t)
    a.heading_slow=smooth(h,.092*p.hz)
    a.path=integrate(V(v*np.sin(h),a.q0,v*np.cos(h)),t)
    a.path-=a.path[a.pad].copy()
    for s in a.stops:
        s.pos=sample(t,a.path,[s.at])[0]
        s.h=sample(t,a.heading_slow,s.at)
        s.S=sample(t,a.s,s.at)
        for event in (s.before,s.after):
            if not event:continue
            plus=event.way>0
            high=event.hi
            # Find the push/brace footprint by remaining travel, not clip time.
            if plus:area=.27+.11*event.drive+.048*ease(high,3.1,5.11)
            else:area=.242+.071*event.drive+.064*ease(high,3.16,5.17)
            area=min(area,np.interp(event.tc,t,abs(a.s-s.S))+.128)
            time=np.interp(s.S+area*event.way,a.s,t)
            timing=event.tc+event.lag
            event.tm=mix(time,np.clip(timing,time-.043,time+.043),event.drive*.63)
            event.dist=abs(np.interp(event.tm,t,a.s)-s.S)
            event.stop=s


def arm_contact(a,s):
    t=a.t;p=a.p;w=s.alert
    i=s.before;j=s.after
    if not (i and j):return
    u=t-s.at
    # Start the next counter-swing while the feet still agree about support.
    fast0=ease(i.hi,1.45,3.892);fast1=ease(j.hi,1.4,3.741)
    energy=p.active_hands*p.readiness
    incoming=1.-smoother(t,s.at-.194,s.at+.098)
    pause=abs(u)-.5*s.dwell
    free=smoother(pause,.02,.319)
    ready=smoother(t,i.tm-.141,i.tm+.261)*(1.-smoother(t,j.tm-.281,j.tm+.229))
    pair=ready*energy
    warm=.668+.332*w
    armweight=.14+.71*mix(fast0,fast1,1.-incoming)
    lead=smoother(t,i.tm+.044,j.tm+.12)
    force=1.-smoother(s.dwell,.236,.803)
    wait=(1.-force)*free+force
    activity=wait*pair*warm
    a.armrest*=1.-np.clip(activity*.93,.0,1.)
    a.armlife=mix(a.armlife,.889+.11*armweight,.84*activity)
    a.eyes+=.018*activity*(.5-lead)
    for side in (-1,1):
        k='r_'if side==1 else'l_'
        sgn=side*s.sign
        # Relax after brake contact, open the leading shoulder before the
        # first new step. The forearm follows later than the shoulder.
        amount=-sgn*(.076+.254*armweight)
        swing=amount*(1.-2.*lead)
        follow=amount*(1.-2.*np.interp(t-.057,t,lead))
        high=-(.202+.261*armweight)+swing
        fore=.241+.42*armweight+follow
        for tag,dest in [('up_arm',high),('fore',fore),('out_arm',.205+.067*armweight)]:
            a.y[k+tag]=mix(a.y[k+tag],dest,activity*.533)
    if p.pause_type=='wait':
        # The body can shift within a stationary footprint. Do not let the
        # arm and hip preparation masquerade as significant forward travel.
        steady=1.-smoother(pause,-.023,.167)
        depth0=np.interp(s.at,t,a.depth)
        lean0=np.interp(s.at,t,a.sway)
        a.depth=mix(a.depth,depth0,.696*steady)
        a.sway=mix(a.sway,lean0,.4*steady)
        a.root=a.path+mv(a.R,V(a.sway,0,a.depth))
class WaitMotion(Transit):
    def angular(self,t):
        pace(self)
        p=self.p
        if p.pause_type=='wait':held_path(self)
        else:
            for d,s in zip([r[1]for r in p.levels if r[0]==0.],self.stops):s.dwell=float(d)
    def phase_profile(self):
        super().phase_profile()
        for s in self.stops:arm_contact(self,s)
def stop_go(params=None,debug=False,*,model=None):
    q=Hold(**params) if isinstance(params,dict)else params or Hold()
    q.closed()
    if q.plan=='base':return course(q,debug)
    a=WaitMotion(q,templates()if model is None else model)
    x=resolve(a)
    if not np.isfinite(x).all():raise ArithmeticError('nonfinite stance')
    return (x,a)if debug else x
