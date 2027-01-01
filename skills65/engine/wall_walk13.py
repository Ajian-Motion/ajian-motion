"""Wind down support against a rear wall before returning to ordinary gait.

All controls are task-space quantities. No reference pose or actor trajectory
is available here. Measurements learned from wall releases gate the change in
support. Foot placement uses the same rig geometry as normal locomotion.
"""
from kin12 import *
from route12 import Travel,travel
from feet12 import bend_chain
from wall_signal13 import decode_motion,wall_parameters
from blocks12 import ledges,box
from dataclasses import dataclass,asdict
from types import SimpleNamespace as NS

@dataclass
class WallWalk(Travel):
    version:str='D_multi'
    depth:float=.177
    raised:float=0.
    part:float=1.
    scale:float=1.
    drive:float=1.
    mood:float=1.
    freedom:float=1.
    momentum:float=1.
    def validate(self):
        if self.gait!='walk' or self.version!='D_multi' or self.bearing_profile or abs(self.heading)>1.e-5:
            raise ValueError('Wall start currently requires a forward walk')
        if not .10<=self.depth<=.271 or not (self.raised==0. or .32<=self.raised<=.618):
            raise ValueError('Use depth .10–.271 m. Raised ankle 0 or .32–.618 m')
        if not .69<=self.speed<=1.715 or not 1.4<=self.distance<=14. or not .12<=self.stance<=.246:
            raise ValueError('Speed .69–1.715 m/s, distance 1.4–14 m, stance .12–.246 m')
        if not .78<=self.scale<=1.38 or not 0.<=self.part<=1. or not .0<=self.drive<=1.31 or not .0<=self.mood<=1. or not .0<=self.freedom<=1.27 or not 0.<=self.momentum<=1.12:
            raise ValueError('Invalid wall response settings')
        return self
def route_args(params,extra):
    return Travel(**{k:v for k,v in asdict(params).items()if k in asdict(Travel()) and k!='wait'},wait=params.wait+extra)
def axes(r):
    v=mv(r,EY)
    return np.arctan2(v[...,2],v[...,1])
def tilt(r,goal,amount):
    return xyz(amount*wrap(goal-axes(r)))@r
def signal(q,p0,p1,net):
    if q.part<=0:return {}
    return decode_motion(p0,p1,q.depth,net)
def maximum_forward(position,hz):
    return smooth(np.maximum.accumulate(position),hz*.058)
def plan_motion(q,coef):
    props=bool(q.raised)
    p=.538+q.depth*.525+.087*props
    span=p*q.scale*(1.269-.216*min(1.7,q.speed))
    extra=span*(.711+.107*props)
    x,a=travel(route_args(q,extra),True)
    t=a.t[a.window];u=a.tau[a.window];h=q.hz
    at=lambda k:np.interp(k,u,t)
    depart=at(-1.108)
    tc=depart-.078*span
    phase=(t-tc)/span
    amp=smoother(phase,-1.27,-.163)
    end=at(-.304)
    p,r=fk(x)
    s=-1 if q.left_lead else 1
    j=71 if q.left_lead else 85
    w=156-j
    lead=p[j];bearing=p[w]
    # Locate the first true swing from the lower-level controller.
    moved=abs(lead[:,2]-lead[0,2])
    exit0=t[np.where(moved>.045)[0][0]]
    toe=ground(p,r,j)[:,:,1].min(1)
    after=np.where((toe<.012)&(u>-.663))[0]
    arrive=t[after[0]]if len(after)else at(-.23)
    y=signal(q,phase,props,coef)
    def target(key,base,amount=1.):
        if not y:return np.zeros_like(t)+base
        return mix(base,y[key],amount*q.part)
    progress=smoother(phase,-.589,.568)
    progress=target('travel',progress,.767)
    progress=smooth(progress,h*.03)
    # Moving to the supporting side begins before lifting the unloaded heel.
    pre=1.-smoother(u,-1.198,-.369)
    resume=1.-smoother(u,-.866,.165)
    release=1.-smoother(phase,-.32,.777)
    move=1.-smoother(phase,-.485,.438)
    early=1.-progress
    impulse=q.drive*amp*(1.-smoother(phase,.13,.831))
    energy=(.66+.267*q.speed)*np.clip(q.depth/.162,.78,1.432)
    baseZ=bearing[0,2]
    root=x[:,:3].copy()
    root[:,2]-=(q.depth+x[0,2]-baseZ)*early
    side0=(.033 if props else .051)+(.09 if props else .18)*q.stance
    want=target('base_x',side0,.528)
    want=np.clip(want,.013 if props else .041,.225*q.stance+.064)
    restx=bearing[0,0]+s*want
    root[:,0]=mix(root[:,0],restx,move*.836+.104*early)
    root[:,0]-=s*(.011+.006*props)*impulse
    normal=.904-.075*(q.depth-.110)/.235
    init=target('height',normal,.62)
    offset=np.clip(.911-init,.008,.087)
    root[:,1]-=early*offset
    root[:,1]-=.0065*impulse
    if q.momentum:
        # The shoulders return as the trunk travels over the support foot.
        # A slow walk gets more time to uncurl, even with the same wall pose.
        moved=maximum_forward(root[:,2]-baseZ+q.depth,h)
        loaded=amp*(1.-smoother(moved,.058,.418+.17*props))
        cue=np.clip(q.momentum*(.318+.682*props),0.,1.)
        impulse=mix(impulse,q.drive*loaded,cue)
        resume=mix(resume,1.-smoother(u,-.726,.482),cue)
    return NS(q=q,x=x,t=t,h=h,u=u,phase=phase,a=a,dt=span,prop=props,depart=depart,at=at,exit0=exit0,
       arrive=arrive,p=p,r=r,s=s,j=j,w=w,root=root,R=dict(r),early=early,pre=pre,resume=resume,release=release,
       progress=progress,impulse=impulse,energy=energy,baseZ=baseZ,target=target,signal=y,tc=tc)

def torso_release(u):
    r=u.R;t=u.t;p=u.p;q=u.q;h=u.h
    active=u.resume
    effort=u.impulse*u.energy
    prop=float(u.prop)
    # A moving exit needs more forward launch than returning to standing.
    # Use the learned timing but add drive for the requested walk speed.
    tilt1=u.target('hip_tilt',-.131-.038*prop,.768)
    tilt2=u.target('spine',-.111+.058*prop,.79)
    tilt3=u.target('pitch3',.118+.063*prop,.76)
    add=effort*(.129+.115*prop+.029*q.freedom*(.64+prop))
    shift=1.-smoother(u.phase,.018,.842)
    breathe=q.mood*(.011*np.sin(3.26*t+q.seed*.004)+.006*np.sin(5.84*t+.89))
    def shape(k,v,amount,lo,hi):
        ang=smooth(np.clip(v,lo,hi),.039*h)
        r[k]=tilt(r[k],ang,amount)
    shape(1,tilt1+.58*add+breathe*.46,active,-.29,.175)
    shape(2,tilt2+1.43*add+breathe,active,-.294,.496)
    shape(3,tilt3+.71*add+breathe,active,-.032,.573)
    # Keep the character attending to the route rather than copying an
    # unrelated prop, gaze or facial performance from the training poses.
    ahead=np.interp(t+.089,t,u.impulse)
    head0=.063+.051*prop+.138*effort-.096*ahead+breathe*.72
    neck0=mix(.094,.191,prop)+.273*effort+breathe
    shape(4,neck0,active*.849,-.038,.48)
    shape(5,head0,active*.917,-.058,.251)
    yawcue=u.s*(.058*u.early-.116*ahead)*q.mood
    r[4]=ry(.46*yawcue)@r[4]
    r[5]=ry(yawcue)@r[5]
    release=smoother(u.phase,-.263,.512)*(1.-smoother(u.u,-.693,.0))
    armturn=smoother(u.phase,-.46,.415)*(1.-smoother(u.u,-.381,.16))
    bias=q.freedom*(.045*shift-.137*release)
    r[3]=ry(u.s*(.034*shift-.041*u.impulse+bias))@r[3]
    r[2]=ry(u.s*bias*.64)@r[2]
    for s,j in [(-1,7),(1,33)]:
        side=s*u.s
        carry=r[3]@tr(u.r[3])
        r[j-1]=carry@r[j-1]
        load=(.076+.05*prop)*u.early
        soft=.67*u.target('arm',.002)*(.5+.5*q.mood)
        swing=add*.4
        lead=active*(soft+.038*side+.12*prop*max(0.,side))
        # A slight anterior carriage keeps elbows clear of the wall.
        # The hand on the swing-leg side leaves the thigh slightly before
        # the foot drops. The free arm counters the incoming step.
        release_arm=side*armturn*(.143+.033*prop)
        high=-(load+lead+.62*swing)+side*.031*u.impulse
        form=-(.154+.04*prop)*u.early-.86*lead+.081*side*effort
        settle=(.065+.080*prop)*max(0.,side)
        form-=q.freedom*(settle+.135)*u.early
        high+=q.freedom*(.053*shift+.73*release_arm)
        form+=q.freedom*(release_arm-.035*effort)
        swing_wide=q.freedom*.079*release
        top=xyz(high,0.,s*((.026+.064*prop)*u.early+swing_wide))
        low=xyz(form,0.,s*((.018+.044*prop)*u.early+.41*swing_wide))
        r[j]=top@r[j]
        r[j+1]=low@r[j+1]
        set_world_parent(r,j+2,low@r[j+2])

def keep_floor(pole,ank,roll,toe):
    # Sole height against the local plane at any pitch.
    y=np.column_stack([mv(roll,o)[:,1]for o in [[0.,-T[pole,1]+.001,-.025],[0.,-T[pole,1]+.001,.041]]]+
      [mv(roll,L[pole+1])[:,1]+mv(toe,o)[:,1] for o in [[0.,-T[pole+1,1]+.002,.001],[0.,-T[pole+1,1]+.005,.055]]])
    return .0015-y.min(1)
def clear_legs(u):
    p=u.p;r=u.R;q=u.q;s=u.s;t=u.t;h=u.h;j=u.j;ank=p[j]
    feet={71:p[71].copy(),85:p[85].copy()}
    a=feet[j]
    # Locate the plane from the rear of the AC02 pelvis and shoulder blades,
    # then use that same plane for both the ankle solve and the viewer.
    c=u.root[0]+r[1][0]@L[2]+r[2][0]@L[3]
    cL=c+r[3][0]@L[6]+r[6][0]@L[7]
    cR=c+r[3][0]@L[32]+r[32][0]@L[33]
    u.wall=float(min((cL[2]+cR[2])*.5-.067,u.root[0,2]-.095))
    foot_time=(t-u.depart)/max(.225,u.arrive-u.depart)
    if u.prop:
        loose=smoother(foot_time,-.093,.657)
        toe0=1.389+.125*ease(q.raised,.352,.605)
        toe_axis=ry(.069*s)@xyz(toe0,0.,-.088*s)
        foot_axis=ry(.053*s)@xyz(toe0-.176,0.,-.073*s)
        heelZ=(toe_axis@np.array([0.,-.074,-.025]))[2]
        toeZ=(toe_axis@L[j+1]+foot_axis@np.array([0.,-.015,.055]))[2]
        behind=u.wall-min(heelZ,toeZ)+.001
        up0=1.-smoother(foot_time,-.063,.841)
        fall=u.target('prep_height',up0,.67)
        alpha=1.-smoother(foot_time,-.136,.839)
        pos=mix(up0,fall,.63)
        load=np.clip(mix(1.,pos,smoother(foot_time,-.13,.055)),.0,1.)
        load*=1.-smoother(foot_time,.536,.842)
        load=smooth(load,.026*h)
        r[j]=blend(r[j],toe_axis,alpha)
        r[j+1]=blend(r[j+1],foot_axis,alpha)
        a[:,0]=mix(a[:,0],p[u.w][0,0]+s*.125,1.-loose)
        a[:,2]+=(behind-ank[0,2])*(1.-loose)
        a[:,1]+=load*(q.raised-ank[0,1])
        low=keep_floor(j,a,r[j],r[j+1])
        a[:,1]+=(.0028*np.logaddexp(0.,(low-a[:,1])/.0028))*(1.-smoother(foot_time,.77,1.))
    else:
        trail=min(.159,q.depth*.65)
        a[:,2]+=(u.baseZ-trail-ank[0,2])*(1.-smoother(foot_time,-.025,.729))
    # A newly tilted pelvis also moves the top of the thigh. Share any
    # resulting lack of reach between the hips, before solving both legs.
    maxY=[]
    for k in [69,83]:
        line=mv(r[1],L[k]);D=u.root+line-feet[k+2]
        top=np.sqrt(np.maximum(.036,(LEG-.0038)**2-length(flat(D))**2))+feet[k+2][:,1]-line[:,1]
        maxY.append(top)
    soft=.0031
    overflow=soft*np.logaddexp(0.,(u.root[:,1]-np.minimum(*maxY))/soft)*u.resume
    u.root[:,1]-=np.maximum(smooth(overflow,.042*h),overflow*.98)
    u.reach=overflow
    for idx,(side,k) in enumerate([(-1,69),(1,83)]):
        prim=u.a.feet[idx]
        hint=prim['pole'][u.a.window]
        bent=side*(.104+.076*(k+2==j)+.043*int(u.prop))
        pole=mix(hint,bent,u.pre)
        direct=ry(u.a.h[u.a.window]+pole)
        hip=u.root+mv(r[1],L[k])
        knee,target=bend_chain(hip,feet[k+2],mv(direct,EZ),length(L[k+1]),length(L[k+2]))
        twist=ry(u.a.h[u.a.window]+pole*.71)
        r[k]=align(mv(twist,L[k+1]),knee-hip)@twist
        r[k+1]=align(mv(twist,L[k+2]),target-knee)@twist
    u.foot=feet
def scene_for(u,x):
    z0=u.wall
    panel=ledges([], [0.], z0-.216, x[:,2].max()+1.41,width=3.2,name='起步与背部支撑')
    panel['blocks']+=[box([.0,1.051,z0-.074],[3.14,2.102,.148],[.622,.734,.707]),
       box([.0,.068,z0-.011],[3.12,.136,.028],[.333,.475,.46]),
       box([.0,2.117,z0-.074],[3.184,.036,.178],[.809,.772,.669])]
    u.wall=z0
    return panel
def leave_wall(config,debug=False,coeff=None):
    q=WallWalk(**config)if isinstance(config,dict)else config
    u=plan_motion(q.validate(),coeff)
    torso_release(u)
    clear_legs(u)
    x=fixq(from_world(u.root,u.R))
    # Return to the original gait without changing its foot clock.
    w=1.-smoother(u.u,-.188,.588)
    q0=u.x[:,3:].reshape(-1,51,4)
    q1=x[:,3:].reshape(-1,51,4)
    q1=np.where(dot(q0,q1)[:,:,None]<0,-q1,q1)
    x[:,3:]=unit(mix(q0,q1,w[:,None,None])).reshape(len(x),-1)
    x[:,:3]=mix(u.x[:,:3],x[:,:3],w[:,None])
    x[w==0]=u.x[w==0]
    u.scene=scene_for(u,x)
    u.events=[['准备离墙',float(u.tc-.814*u.dt)],['转移重心',float(u.tc)],['迈步',float(u.exit0)],
             ['第一步落地',float(u.arrive)],['接回行走',float(u.at(.281))],['临近终点',float(u.at(u.a.n-.5))]]
    assert np.isfinite(x).all()and u.events[-1][1]<=u.t[-1]
    return (x,u)if debug else x
