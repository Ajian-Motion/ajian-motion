"""Seat release, stance transfer, and the first walking step from a raised footrest."""
from barstep13 import *
from phase_stool13 import side_response
from course12 import CourseTime,integrate
from course_pose12 import finish
# Walking cadence is still predicted by the common leg model. The first
# step has less fore-aft travel, since it is also a step down.
class TakeTime(CourseTime):
    def __init__(self,c,first):
        self.first=first
        super().__init__(c)
    def angular(self,t):
        super().angular(t)
        ramp0=self.stops[0].after
        self.v*=mix(self.first,1.,smoother(t,ramp0.tm-.174,ramp0.tm+.681))
        self.s=integrate(self.v,t)
        self.route_length=float(self.s[self.window][-1]-self.s[self.pad])
        self.path=V(self.q0,self.q0,self.s-self.s[self.pad])
        self.stops[0].pos=self.path[self.pad].copy()
        self.stops[0].S=self.s[self.pad]
        ramp0.dist=abs(np.interp(ramp0.tm,t,self.s)-self.s[self.pad])
def slow_first(cfg,fraction):
    b=TakeTime(cfg,fraction)
    return finish(b),b
def handover(a,model,learn):
    tc=a.rise+.225*a.outlag
    span=a.step-tc
    u=(a.t-tc)/span
    a.u0=u
    a.first_at=tc
    a.takeSpan=span
    a.law=side_response(u,a.p.yaw,a.p.footbar,span,model)if learn else {}
def value(a,name,time):return float(np.interp(time,a.u0,a.law[name]))
def take_foot(a,learn,width):
    p=a.p;k=a.stanceSide;s=a.exit;z=a.zero;t=a.t
    u=a.u0;v=a.v;h=p.hz
    side_peak=float(np.clip(value(a,'fx',.267),.251,.355))if learn else .301
    ahead_peak=float(np.clip(value(a,'fz',.241),-.017,.148))if learn else .084
    # Preserve a gap outside the rail, not a wide straddle exit.
    xlim=.222+p.width*.419
    x=mix(xlim,side_peak,learn*.779)+.013+.034*ease(p.yaw,77.,98.)+.027*ease(a.pace,1.09,1.5)
    x=np.clip(x+width,.245,.399)
    depth=mix(.092,ahead_peak,.511*learn)+.045*(1.-ease(p.yaw,57.,91.))
    # A wider exit direction leaves the shoe less forward.
    target=V(s*x,.0,np.clip(depth,.032,.162))
    power=smoother(u,-.907,-.304)
    a.touch=target
    old=a.feet[k];want=a.wfeet[k]
    idx=round((a.depart-.092)*h)
    offset=(target-want['ank'][idx])*V(1.,.0,1.)
    a.wroot+=offset
    for f in a.wfeet:f['ank']+=offset
    # First support. The toe clears the side, descends, and receives weight.
    # Retain any walking transfer that has already been generated.
    stance=V(s*.5*p.width,p.footbar,a.footZ+.013*s)
    go=smoother(u,-.812,-.043)
    along=smoother(u,-.727,-.012)
    rot=smoother(u,-.811,-.044)
    tuck=4.*go*(1.-go)
    shift=smoother(u,-.462,.034)
    if learn:
        coeff=learn*.48
        low=np.maximum.accumulate(np.clip(1.-a.law['foot'],0.,1.))
        load=smoother(u,-.564,-.306)*smoother(.127-u,.0,.263)
        shift=mix(shift,np.maximum.accumulate(mix(shift,low,load)),coeff)
    yaw_end=want['yaw'][idx]
    yaw0=mix(old['yaw']*0.+s*.058,yaw_end,rot)
    heel=.124*tuck+.126*smoother(u,-.346,-.049)*(1.-smoother(u,.0,.335))
    toe=heel*.527
    hh,df=rocker(heel,toe)
    spread=V(s*(.024+.016*ease(a.turn*s,1.1,1.53))*tuck,.0,.061*tuck)
    shape=V(mix(stance[0],target[0],go),hh+p.footbar*(1.-shift)+.056*tuck,mix(stance[2],target[2],along))
    shape+=spread+mv(ry(yaw0),V(.0,.0,df))
    middle=smoother(u,-1.04,-.811)
    capture=smoother(u,.03,.338)
    old['ank']=combine(old['ank'],combine(shape,want['ank'],capture),middle)
    for f,signal in [('yaw',yaw0),('p',heel),('toe',toe)]:
        old[f]=mix(old[f],mix(signal,want[f],capture),middle)
def exit_foot(a,carry=.0):
    u=a.u0;v=a.v;t=a.t;p=a.p;s=-a.exit
    k=1-a.stanceSide
    old=a.feet[k];new=a.wfeet[k];h=a.hz
    # The other foot comes through in one arc, from the bar directly to the
    # first walking footprint, without a second pause beside the support.
    start=V(s*.5*p.width,.0,a.footZ+.013*s)
    idx=min(len(u)-1,int(round((a.step+.111)*h)))
    end=new['ank'][idx]
    mark=.233+carry
    progress=smoother(u,mark,1.072)
    touch=smoother(u,.531+carry*.41,1.036)
    lift=smoother(u,mark-.054,mark+.203)*(1.-smoother(u,mark+.257,.877))
    bow=4.*progress*(1.-progress)
    # Free the toe before cutting across the front edge.
    lead=smoother(u,mark-.042,mark+.186)*(1.-smoother(u,mark+.266,.84))
    dist=length(flat(end-start))
    push=np.clip(.056+.11*dist,.09,.178)
    nose=V(.024*s*bow,.0,push*(.536*lead+.464*bow))
    yaw0=mix(.058*s,new['yaw'][idx],smoother(u,mark+.023,.936))
    heel=.165*lift-.136*np.exp(-((u-.923)/.132)**2)
    toe=.641*heel
    hh,df=rocker(heel,toe)
    point=combine(start,end*V(1.,0.,1.),progress)
    point[:,1]=hh+p.footbar*(1.-touch)+.032*lift
    point+=nose+mv(ry(yaw0),V(.0,.0,df))
    use=smoother(u,mark-.321,mark-.113)
    # A shared landing anchor avoids shoe drift from an orientation blend.
    take=smoother(u,.884,1.164)
    old['ank']=combine(old['ank'],combine(point,new['ank'],take),use)
    for f,signal in [('yaw',yaw0),('p',heel),('toe',toe)]:
        old[f]=mix(old[f],mix(signal,new[f],take),use)
def learn_trunk(a,learn,advance):
    p=a.p;u=a.u0;v=a.v;t=a.t;s=a.exit;r=a.r
    delta=abs(a.turn)
    go=smoother(u,-.33,1.116)
    rise=smoother(u,.034,.982)
    # Approach the landing area at an angle. The new walking path gradually
    # takes charge with forward velocity instead of pulling to a second stop.
    base=a.root.copy()
    gain=abs(a.touch[0])/.414
    horizontal=a.root.copy()
    horizontal[:,0]*=1.-(1.-gain)*smoother(u,-.91,-.031)
    horizontal[:,2]+=.025*smoother(u,-.607,.291)
    enter=smoother(u,-1.1,-.415)*(1.-smoother(u,.41,1.11))
    if learn:
        angle0=a.law
        dx=s*limit(angle0['X'],-.035,.518,.023)
        dz=limit(angle0['Z'],-.112,.18,.018)
        horizontal[:,0]=mix(horizontal[:,0],dx,enter*.763*learn)
        horizontal[:,2]=mix(horizontal[:,2],dz,enter*.59*learn)
    w=smoother(u,.119,.995)
    a.root=combine(horizontal,a.wroot,w)
    height=base[:,1]
    if learn:
        band=limit(a.law['Y'],-.03,.143,.006)
        wait=np.interp(-.814,u,base[:,1])
        scale=np.clip((.899-wait)/.071,.506,1.734)
        height=mix(height,wait+band*scale,enter*learn*.67)
    a.root[:,1]=mix(height,a.wroot[:,1],rise)
    a.root[:,1]-=.015*4.*w*(1-w)
    a.base_bar=base
    # The initial turn is distributed over the head, ribcage and pelvis.
    # A dropped foot is not a signal to instantly face the outgoing path.
    h=a.h.copy()
    y=atan_h(r[3]@EX);eye=atan_h(r[5]@EX)
    load=smoother(u,-1.163,-.487)*(1.-smoother(u,.533,1.304))
    buffer=4.*go*(1.-go)
    yaw_hip,yaw_rib,yaw_head,turn=(a.zero.copy()for _ in range(4))
    if learn:
        lo=limit(a.law['yaw']*RAD,-.22,delta+.095,.06)
        mid=limit(a.law['rack']*RAD,-.31,delta+.176,.069)
        hi=limit(a.law['head']*RAD,-.61,delta+.173,.067)
        yaw_hip=wrap(s*lo-h)*.774*load*learn
        yaw_rib=wrap(s*mid-y)*.811*load*learn
        yaw_head=wrap(s*hi-eye)*.787*load*learn
        turn=limit(a.law['lean']*RAD-a.pitch,-.202,.166,.028)*load*learn*.851
    push=advance*smoother(u,-.452,-.024)*(1.-smoother(u,.187,.596))
    yaw_rib+=s*.153*push
    yaw_head+=s*.141*push
    turn+=.041*buffer*advance-.064*push
    lower=h+yaw_hip
    upper=y+yaw_rib
    a.h=mix(lower,a.wy,smoother(u,.433,1.236))
    a.axes=ry(a.h)
    for j in a.wmap:
        if j>=69:continue
        if j==1:angle,bend,d=yaw_hip,.396,smoother(u,.433,1.236)
        elif j==2:angle,bend,d=mix(yaw_hip,yaw_rib,.538),.983,smoother(u,.288,1.273)
        elif j in (4,5):angle,bend,d=(mix(yaw_rib,yaw_head,.68)if j==4 else yaw_head),(.35 if j==4 else .095),smoother(u,.636,1.483)
        elif j>=7 and j!=32:
            arm=1 if j>=33 else -1
            angle,bend,d=yaw_rib*.72+yaw_hip*.28,.42,smoother(u,.263,1.284)
            if arm==s:
                bend=-.142
        else:angle,bend,d=yaw_rib,1.,smoother(u,.298,1.163)
        temp=ry(angle)@ry(y)@xyz(turn*bend,.0,.0)@ry(-y)@r[j]
        r[j]=combine_rot(temp,a.wmap[j],d)
    for f,g in zip(a.feet,a.wfeet):
        work=smoother(u,-.964,-.742)
        w=smoother(u,.496,1.094)
        pole=limit(wrap(f['yaw']-a.h),-1.152,1.152,.056)*.691+f['s']*(.055+.127*a.level)
        f['pole']=mix(f['pole'],mix(pole,g['pole'],w),work)
def active_stool(q,speed=1.17,model=None,learn=.87,advance=.747,pace=.737,carry=.0,width=.0,offset=.431,takeoff=.941):
    a=plan_steps(q,speed,offset,takeoff,lambda u:slow_first(u,pace))
    stool_body(a);stool_feet(a);stool_arms(a)
    handover(a,model,learn)
    take_foot(a,learn,width);exit_foot(a,carry)
    learn_trunk(a,learn,advance)
    return finish_steps(a)
