"""I4a. Swing a hinged door into free space while already walking.
All geometry is decided before pose generation. The player's unaltered
walk clock determines when the hand and door pass the hinge."""
from force_hand12 import *
from entrance_field12 import response,rate_open
from pass_by12 import prepare_pass,PassBy
from objects12 import flat_room,object_motion,place_parts,cylinder,box
from kin12 import atan_h,lin,fk
@dataclass
class SwingDoor:
    speed:float=1.456
    kind:str='lever'
    hand:str='right'
    finish:str='through'
    latch:str='same'
    height:float=.984
    width:float=1.013
    offset:float=.19
    open_angle:float=91.
    entry:float=.0
    depart:float=.0
    reach_at:float=1.412
    duration:float=3.826
    phase:float=.276
    life:float=.906
    seed:int=82
    hz:int=60
    def closed(self):
        assert self.kind in ('lever','palm')
        assert self.hand in ('left','right') and self.latch in ('same','opposite')
        assert self.finish in ('through','stop')
        if self.finish=='stop':assert self.entry==0 and self.depart==0 and self.speed<=1.756
        assert .704<=self.speed<=(1.895 if self.kind=='lever'else 2.092)
        assert .865<=self.width<=1.183 and .125<=self.offset<=.27
        assert 82.<=self.open_angle<=111. and abs(self.entry)<=43. and abs(self.depart)<=52.
        assert .816<=self.height<=1.32 and 30<=self.hz<=120
        assert .938<=self.reach_at<=8.4 and self.reach_at+1.765<=self.duration<=18.1
        return self
def arrive_still(p,c):
    from course12 import Course,course,ramp
    goal=Course(speed=p.speed,seed=p.seed,hz=p.hz,phase=p.phase,life=p.life,brake=1.151,readiness=.55)
    r=ramp(goal,p.speed,.0,0.)
    progress=.536+.057*ease(p.speed,.775,1.478)
    dwell=c-r.t1*progress
    rest=p.duration-(dwell+r.t1)
    x,b=course(replace(goal,levels=((p.speed,dwell),(.0,rest))),True)
    k=b.window
    t=b.t[k];h=b.heading[k]
    pre={j:z[k].copy()for j,z in b.world.items()}
    return SimpleNamespace(t=t,hz=p.hz,zero=t*0.,heading=h,v=b.v[k],path=b.path[k],axes=ry(h),base=x,root=x[:,:3].copy(),
         pre=pre,r={j:z.copy()for j,z in pre.items()},brake=r.t1+dwell)
def open_clock(p):
    c=round(p.reach_at*p.hz)/p.hz
    speed=p.speed;hz=p.hz
    rate=rate_open(speed)
    lateral=()if not(p.entry or p.depart)else ((.0,p.entry),(c-.833,p.entry),(c+.123,.0),
                (c+.862,.0),(min(c+1.566,p.duration-.1),p.depart),(p.duration,p.depart))
    stop=p.finish=='stop'
    if stop:
        a=arrive_still(p,c)
        rate*=.824
    else:
        a=prepare_pass(PassBy(speed=p.speed,hz=hz,angles=lateral,seconds=p.duration,
                     phase=p.phase,gait='walk',life=p.life,seed=p.seed,targets=()))
    i=round(c*hz);t=a.t;z=a.zero
    lever=p.kind=='lever'
    side=1 if p.hand=='right' else -1
    crossing=p.latch=='opposite'
    sign=side*(-1 if crossing else 1)
    r=a.r
    # The lead leg is inferred from gait geometry, without access to the
    # nearest reference frame or the prescribed timing of either ankle.
    ahead=estimate(a.root,r,85)-estimate(a.root,r,71)
    support=np.clip(ahead[i,2]*side/.469,-1.,1.)
    u=(t-c)*rate
    f=response(u,speed,lever,crossing,False,support)
    radius=p.width-.196 if lever else p.width-.192
    high=p.height if lever else max(1.053,p.height)
    nudge=.023 if lever else -.025
    reach_nom=.411-.067*abs(p.height-.986)/.27-.062*crossing if lever else .362-.06*crossing+.254*(high-1.197)
    # The jamb is fixed from the path, not the actual moving hand.
    dist=reach_nom+.087 if lever else reach_nom+.027
    if stop:
        dist-=.062+.027*crossing if lever else .017
    threshold=np.array([a.path[i,0],.0,a.path[i,2]+dist])
    x=sign*p.offset
    hinge=threshold+EX*(x-sign*radius)
    # Smooth take-up of the hinge while the lever is still descending.
    # The last part glides independently after the fingers have let go.
    travel=((t-c)*speed-nudge)/radius
    if stop:
        # After the lead foot arrives, the hands impart a final forward
        # impulse. The door continues to swing after contact ends.
        left=np.clip(a.path[-1,2]-a.path[i,2],.09,.33)
        drive=.674+.328*(speed-1.14)+.485*(left-.16)
        travel=((t-c)*drive-.009*lever)/radius
    ramp=.211 if lever else .153
    # Integrate a monotonic fifth-order angular speed take-up.
    # A smooth acceleration avoids a hard speed overshoot as the hand
    # unlocks the lever. The door coasts after release.
    v0=lin(travel,-.024,ramp-.024)
    phi=(2.5-3.*v0+v0*v0)*v0**4*ramp
    advance=phi+np.maximum(travel+.024-ramp,.0)
    open0=p.open_angle*RAD
    angle0=advance*1.233-.171*np.logaddexp(0.,(advance*1.233-open0)/.171)
    angle0=np.maximum(angle0,.0)
    angle0+=.026*np.exp(-((travel-1.847)/.29)**2)
    # Move with a progressive grip, leave early when reaching across.
    release_bias=.601 if lever else .356
    theta_off=release_bias+(.167 if crossing and lever else .0)
    if stop:
        spare=.111-.056*crossing-.037*ease(1.062-high,.051,.176) if lever else .143-.033*crossing
        theta_off=min(theta_off,(spare+left*.835)/radius)
    leaves=np.interp(theta_off,np.maximum.accumulate(angle0),t)
    end=leaves-c
    rot=ry(-sign*angle0)
    # Driver and latch are independent rigid parts on the same clock.
    drop=np.clip(.057+.013*crossing+.031*(1.-speed/1.52),.052,.077)
    pressed=smoother(u,-.046,.214)*(1.-smoother(t,leaves-.12/rate,leaves+.158/rate))
    pivot=hinge+mv(rot,V(sign*(radius+.126),high,-.092))
    leverRot=rot@xyz(.0,.0,sign*np.arcsin(drop/.126)*pressed)
    grip=pivot+mv(leverRot,-sign*.126*EX)
    pad=hinge+mv(rot,V(sign*radius,high,-.043))
    main=grip if lever else pad
    a.p=p;a.c=c;a.i=i;a.end=leaves;a.clock=u;a.time=t-c;a.side=side;a.sign=sign
    a.crossing=crossing;a.lever=lever;a.hinge=hinge;a.press=pressed
    a.base0=threshold;a.rot=rot;a.opening=angle0;a.f=f;a.path_goal=main
    a.bar=leverRot;a.hub=pivot;a.rate=rate;a.endpoint=high;a.radius=radius
    a.bearing=atan_h(mv(r[1],EX))
    return a
def door_body(a):
    p=a.p;pre=a.pre;s=a.side;h=a.heading;t=a.t;z=a.zero;hz=a.hz
    dt=a.time;u=a.clock;v=(t-a.end)*a.rate
    i=a.i;lever=a.lever
    f=a.f
    guide=mv(pre[5],EZ)
    gaze=wrap(yaw(guide)-h)
    over=smoother(u,-.933,-.488)*(1.-smoother(v,-.281,.196))
    focus=mv(tr(a.axes),a.path_goal-a.root)
    headTurn=limit(np.arctan2(focus[:,0],np.maximum(.424,focus[:,2])),-.761,.761,.047)
    eyes=limit(np.arctan2(1.441-focus[:,1],np.maximum(.526,length(flat(focus)))),-.517,.783,.032)
    z0=np.arcsin((-guide[:,1]).clip(-1.,1.))
    attention=over*(1.-smoother(u,-.044,.257))
    face=mix(gaze,headTurn,attention*.786+.148*over)
    elev=mix(z0,.62*eyes+.38*limit(f.look,-.12,.594),.847*attention+.087*over)
    active=smoother(u,-.644,-.096)*(1.-smoother(v,.073,.591))
    go=smoother(u,-.51,.054)*(1.-smoother(v,-.055,.382))
    roll=np.arcsin(np.clip(mv(pre[3],EX)[:,1],-1.,1.))
    bend=np.arcsin(np.clip(-mv(pre[3],EZ)[:,1],-1.,1.))
    # Use the reliable relative shoulder/hip counter-rotation. Absolute
    # heading from turning approaches is not appropriate to a straight door.
    old=wrap(atan_h(mv(pre[3],EX))-h)
    hip=wrap(a.bearing-h)
    gap=limit(f.waist,.075,.626,.053)
    wish=limit(gap*.553+.107+.127*a.crossing+.029*a.lever,.16,.549,.038)
    torso=(.23*hip+.142*old-s*wish)*active+old*(1.-active)
    dy=1.-a.endpoint
    lean=limit(.562*f.lean+.086+dy*.814+.061*a.crossing,.036,.41,.057)
    reachLow=ease(1.086-a.endpoint,.056,.237)
    if not a.lever:reachLow=1.-ease(a.endpoint,1.077,1.226)
    tilt=mix(bend,.678*lean+.322*bend+.113*reachLow,active)
    bank=limit(s*(.512*f.roll-.262*dy),-.205,.212,.036)
    roll0=mix(roll,bank*.787+.213*roll,active)
    # Lead the action with the rib cage, let the pelvis retain foot timing.
    top=ry(h+torso)@xyz(tilt,.0,roll0)
    extra=go*a.crossing*ease(1.022-a.endpoint,.016,.152)*float(a.lever)
    waist=ry(h+.462*torso+.538*hip)@xyz(.69*tilt,0.,.487*roll0+s*.294*extra)
    top=ry(-s*.196*extra)@top
    a.r[2]=combine_rot(pre[2],waist,active)
    a.r[3]=top
    for k,weight in ((4,.52),(5,1.)):
        target=ry(h+mix(torso,face,weight))@xyz(mix(tilt,elev,weight),.0,.312*roll0)
        a.r[k]=soften(combine_rot(pre[k],target,np.maximum(over,active)),hz*.036)
    for b in (-1,1):
        j=wrist(b)-3
        protract=.251*go if b==s else -.025*active
        lift=(.651*limit(a.endpoint-1.029,-.173,.227)-.159*reachLow)*go if b==s else z
        a.r[j]=top@tr(pre[3])@pre[j]@xyz(z,-b*protract,b*(lift-.132*extra))
    # Preserve swing of the free arm but let it retreat slightly when the
    # opposite shoulder is advancing.
    other=wrist(-s)-2
    rot=expv(mv(a.axes,V(.152*go,z,(-s)*.113*go)))
    for j in range(other,other+18):
        a.r[j]=rot@pre[j]
    a.body=active;a.rotChest=torso;a.watch=attention
def door_arm(a):
    s=a.side;j=wrist(s);p=a.p;hz=a.hz;i=a.i;u=a.clock
    dt=a.time;t=a.t;z=a.zero;v=(t-a.end)*a.rate
    lever=a.lever
    before=smoother(u,-.499,-.025)
    release=v/(1.+(.19+.229*a.crossing)*(1. if not lever else .365)*(.46+.54*ease(p.speed,1.06,1.76)))
    after=1.-smoother(release,.025,.66)
    engage=smoother(u,-.678-.112*a.crossing,-.039)*after
    gate=smoother(u,-.143,-.006)*(1.-smoother(v,-.056,.141))
    a.engage=engage
    # Keep contact in world space. Outside the useful segment the
    # interception travels with the body so that free swing can resume.
    f=a.f
    base=mv(tr(a.axes),a.path_goal-a.root)
    k=int(round(a.end*hz))
    origin=base[i];leave=base[k]
    x=s*limit(.166+.33*before-.32*before**2,.115,.254,.04)
    targetX=mix(x,origin[0],smoother(u,-.481-.19*a.crossing,-.062))
    prelift=-.025+(a.endpoint-.787)*smoother(u,-.588-.101*a.crossing,-.089)
    prelift+=.064*np.exp(-((u+.165)/.156)**2)*lever
    targetY=.812+prelift-a.root[:,1]
    targetZ=.141+.036*f.forward+(origin[2]-.126)*smoother(u,-.535-.128*a.crossing,-.141)
    beforePath=V(targetX,targetY,targetZ)
    afterPath=V(mix(leave[0],s*.202,smoother(release,-.094,.476)),
               a.endpoint-a.root[:,1]+.027-(a.endpoint-.846)*smoother(release,.054,.519),
               leave[2]-(leave[2]-.083)*smoother(release,.006,.549))
    # The outgoing elbow comes back first. Do not drive its wrist down
    # through the lever on release.
    warm=smoother(u,-.103,.028);exit=smoother(v,-.023,.208)
    local=combine(combine(beforePath,base,warm),afterPath,exit)
    goal=a.root+mv(a.axes,local)
    if not lever:goal-=mv(a.rot,EZ)*(.014*np.exp(-((u-.009)/.046)**2))[:,None]
    guide=mv(a.axes,V(s*(.226+.107*gate+.134*a.crossing),-.961+.11*gate,-.351-.174*a.crossing))
    retain=1.-smoother(release,-.018,.335)
    if lever:
        held=smoother(u,-.162,.122)*(1.-smoother(v,-.107,.092))
        # Orient the cylinder in the thumb direction, relaxing its angle
        # toward the natural pronation of an open hand after release.
        desired=combine_rot(a.axes,a.bar,before*retain)
        axis=-s*mv(desired,EX)
        inward=mv(desired,unit(V(-s*.119,z-1.,.246-.148*held)))
        a.touch=bar_pose(s,a.root,a.r,goal,axis,inward,guide,engage,held,i,hz,
                           straight=.248,soft=.036)
    else:
        normal=mv(combine_rot(a.axes,a.rot,before*retain),EZ)
        axis=unit(V(-s*.316,z+1.,z+.065))
        axis=mv(a.axes,axis)
        a.touch=push_pose(s,a.root,a.r,goal,normal,axis,guide,engage,gate,i,hz,straight=.251,soft=.035,caps=(.361,.568,.226))
    a.error=length(a.touch.point-a.path_goal)
    a.use=(t>=a.c)&(t<=a.end)
    a.grip=gate
def door_unit(a):
    from objects12 import GREEN,GOLD,WOOD,BROWN,DEEP,GLAZE
    p=a.p;s=a.sign;w=p.width
    teal=[.201,.489,.465];dull=[.159,.412,.401];light=[.368,.631,.572]
    # Cut-outs let both the wrist and face remain visible from the far side.
    # Geometry is shared across hands and view angles.
    parts=[]
    def bar(dx,y,z,width,h,thick,col):
        parts.append(box([dx*s,y,z],[width,h,thick],col))
    for v in (.052,w-.052):
        bar(v,1.013,.0,.103,2.01,.052,teal)
    for height,v in ((.094,.165),(.935,.104),(1.97,.103)):
        bar(.5*w,height,.0,w-.185,v,.057,teal)
    bar(.5*w,.51,.0,w-.204,.742,.043,dull)
    bar(.5*w,.527,-.024,w-.302,.618,.016,teal)
    bar(.5*w,1.44,.0,.042,.905,.036,teal)
    bar(.5*w,1.538,.0,w-.188,.048,.037,light)
    bar(.5*w,1.03,.0,w-.188,.117,.035,teal)
    for v in (.216,1.765):
        bar(.041,v,.0,.057,.172,.079,GOLD)
    if a.lever:
        rot=xyz(np.pi*.5)
        bar(w-.07,a.endpoint,-.032,.106,.231,.014,DEEP)
        parts+=[cylinder([s*(w-.07),a.endpoint,-.058],.034,.063,GOLD,rot),
                 cylinder([s*(w-.07),a.endpoint-.079,-.042],.019,.018,GOLD,rot)]
    else:
        bar(a.radius,1.268,.0,.193,.541,.061,teal)
        bar(a.radius,a.endpoint,-.029,.151,.312,.026,[.934,.686,.366])
    cap=[cylinder([-s*.091,.0,.0],.016,.215,GOLD,xyz(0.,.0,.5*PI)),
         cylinder([-s*.19,.0,.0],.018,.028,BROWN,xyz(.0,.0,.5*PI))]
    scene=flat_room('开门',lo=-1.582,hi=a.root[-1,2]+1.586,width=6.4)
    outer=[]
    for v in (-.048,w+.048):
        outer+= [box([v*s,1.064,.0],[.087,2.128,.126],WOOD),box([v*s,.067,.0],[.118,.134,.151],BROWN)]
    outer+=[box([.5*s*w,2.093,.0],[w+.216,.099,.161],WOOD),
        box([.5*s*w,2.153,.0],[w+.244,.026,.173],BROWN)]
    scene['blocks']+=place_parts(a.hinge,ID,outer)
    t=a.t
    scene['objects']=[object_motion('门扇',t,np.broadcast_to(a.hinge,(len(t),3)),a.rot,parts)]
    if a.lever:scene['objects'].append(object_motion('把手',t,a.hub,a.bar,cap))
    a.scene=scene
    a.events=[['看向门',max(.0,a.c-.763/a.rate)],['抬手',a.c-.461/a.rate],
             ['压把手'if a.lever else'掌推',a.c],['门扇转动',a.c+.074/a.rate],
             (['站稳',a.brake]if p.finish=='stop'else ['进门',float(t[np.argmin(abs(a.root[:,2]-a.base0[2]))])]),['松手',a.end],['自然落手'if p.finish=='stop'else'恢复摆臂',a.end+.536/a.rate]]
    a.events.sort(key=lambda v:v[1])
def swingdoor(cfg,debug=False):
    p=SwingDoor(**cfg)if isinstance(cfg,dict)else cfg
    a=open_clock(p.closed())
    door_body(a)
    door_arm(a)
    door_unit(a)
    x=fixq(from_world(a.root,a.r))
    if not np.isfinite(x).all():raise ValueError('door nonfinite')
    assert np.array_equal(a.base[:,:3],x[:,:3])
    return (x,a)if debug else x
if __name__=='__main__':
    for params in [SwingDoor(),SwingDoor(hand='left'),SwingDoor(kind='palm',height=1.18),SwingDoor(latch='opposite')]:
        x,a=swingdoor(params,True);u=a.use
        print(params.kind,params.hand,params.latch,len(x),np.quantile(a.error[u],[.3,.9,1.]).round(3),a.end-a.c)

