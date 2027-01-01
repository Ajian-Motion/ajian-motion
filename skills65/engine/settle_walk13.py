"""Schedule a stop on an existing locomotor phase rather than play a second move.
Time inputs are seconds from the beginning of the requested action. The caller
may supply a gait clock and a path; generated upper/lower-body motion continues
to use a single time axis.
"""
from course12 import Course,CourseTime,ramp,pace,step_clock
from phase12 import integrate
from course_pose12 import coordinate,finish
from settle_field13 import plan
from kin12 import *
from dataclasses import replace
from types import SimpleNamespace as NS
from scipy.interpolate import PchipInterpolator
def extend(t,values,tt,grad=False):
    x=np.interp(tt,t,values)
    if grad:
        x+=np.minimum(.0,tt-t[0])*(values[2]-values[0])/(t[2]-t[0])
        x+=np.maximum(.0,tt-t[-1])*(values[-1]-values[-3])/(t[-1]-t[-3])
    return x
def step_params(q,at,duration,v,side,loss,air,weight,net=None):
    # A speed of zero is a terminal condition here, never a "same speed" sentinel.
    pred=plan(v,abs(side),loss,air,net)if weight else None
    sharp=np.clip(.466+.224*loss+.117*air,.16,.973)
    c=Course(hz=q.hz,version='D_multi',levels=((v,1.),(.0,1.)),seed=q.seed,arm=q.arm,life=q.life,sharp=sharp,
       stance=.177+.04*loss+.032*air,brake=.942-.067*loss)
    width,split=c.stance,.062+.091*ease(v,1.28,2.57)
    half=ramp(c,v,.0,.0).dt
    if weight:
        pulse=pred.entry+pred.tail
        effect=np.clip(.971*pulse,.411,.864)
        half=mix(half,effect,.724*weight)
        # A balanced plant is usually more compact than a catch after
        # a disturbance. First estimate the full base, then cap for AC02.
        width=mix(width,np.clip(pred.width,.145,.335),.722*weight)
        split=mix(split,np.clip(pred.offset,.048,.312),.81*weight)
    half=min(half,at-.029,duration-at-.058)
    if half<.265:raise ValueError('Too little time for a complete braking stride')
    width=float(np.clip(width*getattr(q,'space',1.),.126,.358))
    cmd=replace(c,levels=((v,at-half,.0),(.0,duration-at-half)),brake=half/ramp(replace(c,brake=1.),v,.0,.0).dt,
        stance=float(np.clip(width,.131,.297)))
    actual=np.clip(cmd.brake,.55,1.54)
    cmd=replace(cmd,brake=actual)
    half=ramp(cmd,v,.0,.0).dt
    if not half+.001<at<duration-half-.01:raise ValueError('Insufficient approach or time to settle')
    cmd=replace(cmd,levels=((v,at-half,.0),(.0,duration-at-half)))
    return NS(p=cmd,d=pred,half=half,at=at,weight=weight,width=width,split=split,v=v,air=air,loss=loss)
def response_terms(a):
    s=a.stops[0];e=s.before
    term=a.control;z=term.d;g=term.weight
    if not g:return
    # Fields control the amplitude of a briefly lower, forward-supporting body.
    # The old walk/run signals already contain the normal braking response.
    t=a.t
    sigma=(t-term.at)/term.half
    curve=smoother(sigma,-.86,-.142)*(1.-smoother(sigma,.407,1.516))
    bend=np.clip(z.absorb-.041-.039*e.drive,-.008,.116)
    more=curve*g*np.clip(.22+.28*term.air+.13*term.loss,.0,.81)
    a.low_hip+=more*bend
    a.bias-=more*.013
    fold=np.clip((z.pitch-.47*z.bow)*RAD,-.078,.198)
    a.lean_f+=fold*more
    a.extra_lean+=fold*more*(1.-a.lean_w)
    a.lean_rib+=fold*more
    a.armlife*=1.-.071*g*curve*term.loss
class BrakingCycle(CourseTime):
    def __init__(self,ctl,t0,phase,rate,heading):
        self.control=ctl;self.sampleT=t0;self.rawphase=phase;self.rawSpeed=rate;self.rawAngle=heading
        super().__init__(ctl.p)
    def angular(self,t):
        ctl=self.control
        pace(self)
        s=self.stops[0];e=s.before
        g=ctl.weight
        h=self.p.hz
        raw=extend(self.sampleT,self.rawSpeed,t)
        yaw0=extend(self.sampleT,self.rawAngle,t)
        base=ctl.v
        phase=(t-ctl.at)/ctl.half
        velocity=self.v/base
        if g:
            # The learned response is normalized to half forward velocity.
            bias=np.clip((ctl.d.tail-ctl.d.entry)/(ctl.d.entry+ctl.d.tail),-.282,.287)
            knots=np.linspace(-1.,1.,len(ctl.d.speed))
            p=knots+bias*np.abs(knots)*(1.-np.abs(knots))
            pulse=PchipInterpolator(p,ctl.d.speed)(np.clip(phase,-1.,1.))
            pulse=smooth(pulse,.063*h)
            velocity=mix(velocity,pulse,g*.753)
        corrected=smooth(raw,.025*h)*np.clip(velocity,.0,1.)
        self.v=np.maximum(.0,corrected)
        self.s=integrate(self.v,t)
        self.route_length=float(self.s[self.window][-1]-self.s[self.pad])
        self.heading=yaw0
        self.heading_speed=np.gradient(yaw0,t)
        self.heading_slow=smooth(yaw0,.048*h)
        self.path=integrate(V(self.v*np.sin(yaw0),self.q0,self.v*np.cos(yaw0)),t)
        self.path-=self.path[self.pad].copy()
        s.pos=self.path[-1].copy()
        s.h=self.heading_slow[-1]
        s.S=self.s[-1]
        # Anticipate the final footprint from the remaining braking distance.
        dist=min(.253+.079*e.drive+.024*ease(base,3.,4.6),np.interp(e.tc,t,s.S-self.s)+.104)
        if g:
            blend=mix(dist,ctl.d.reach+.047,g*(.34+.09*ctl.loss))
            dist=max(.132,min(.42,blend))
        tim=np.interp(s.S-dist,self.s,self.t)
        e.tm=np.clip(tim,ctl.at-.264,ctl.at+.201)
        if getattr(ctl,'binding',None) is not None:
            e.tm=ctl.binding.plant
        e.dist=float(s.S-np.interp(e.tm,t,self.s))
    def phase_profile(self):
        ctl=self.control;t=self.t
        step_clock(self)
        s=self.stops[0];e=s.before
        # Quantize only which foot takes the braking load. Spread the
        # remaining fraction over available early strides, without a phase cut.
        original=2.*extend(self.sampleT,self.rawphase,t,True)
        anchor=getattr(ctl,'binding',None)
        reach=t-e.tm
        at=float(np.interp(-.214,reach,original-self.tau))
        offset=int(np.round(at))
        ramp=smoother(reach,-.798,.081)
        v=np.gradient(self.tau,t)
        new=original-offset
        time=mix(new,self.tau,ramp)
        # A very short high-speed landing may provide less phase margin.
        if np.min(np.gradient(time,t))<.411:
            time=mix(new,self.tau,ease(reach,-1.075,.19))
        zero=float(np.interp(.0,reach,time))
        time-=zero*smoother(reach,-.281,.0)*(1.-smoother(reach,.0,.245))
        if anchor is not None:
            # The free leg already came through the air. Retiming an
            # existing landing cannot assign the next support arbitrarily.
            offset=(anchor.steps+1)%2
            time=self.tau.copy()
            if anchor.steps:
                at=float(np.interp(anchor.touch,t,time))
                need=-anchor.steps+.128
                if at>-.034:raise ArithmeticError('Unavailable landing time')
                factor=np.clip(need/at,.756,1.214)
                fade=smoother(t,anchor.touch-.374,anchor.touch-.031)*(1.-smoother(t,e.tm+.04,e.tm+.247))
                time*=1.+fade*(factor-1.)
        self.tau=time
        self.cad=self.c0=np.gradient(time,t)*60.
        if self.cad.min()<1.:raise ArithmeticError('non-positive stop cadence')
        lead=bool(offset%2)
        self.p=replace(self.p,left_lead=lead)
        e.s=-1 if lead else 1
        e.k=0;s.sign=e.s
        s.bias=ctl.split
        s.width=ctl.width
        self.phi=(time+(offset%2))*0.5
        self.decode()
        coordinate(self)
        response_terms(self)
def end_course(q,t,phase,rates,heading,focus,*,speed,origin=None,base_at=0.,side=0.,loss=0.,air=0.,weight=1.,net=None,binding=None):
    tc=np.asarray(t)-t[0]
    index=focus-t[0]
    ctl=step_params(q,index,tc[-1],speed,side,loss,air,weight,net)
    ctl.binding=binding
    a=BrakingCycle(ctl,tc,phase,rates,heading)
    x=finish(a)
    win=a.window
    if len(t)!=len(x):raise ArithmeticError('control grid size mismatch')
    path=a.path[win].copy()
    if origin is not None:
        from phase12 import sample
        shift=origin-sample(t,path,[base_at])[0]
        x[:,:3]+=shift;path+=shift
    b,r=fk(x)
    f={}
    for s,j,c in zip((-1,1),(71,85),a.feet):
        f[s]={k:np.array(c[k][win])for k in ('p','toe','yaw','pole','lift','phase','lock','newbend')}
        f[s]['ank']=b[j]
    position=a.phi[win]
    position+=float(np.round(phase[0]-position[0]))
    return NS(root=x[:,:3],p=b,r=r,t=t,feet=f,path=path,phase=position,phi=position,
       h=a.h[win],rate=a.v[win],hz=q.hz,fps=q.hz,ctrl=a,anchor=a.stops[0].before.tm+t[0])
