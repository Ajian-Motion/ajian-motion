"""I6. Reusable two-hand long tools. The controller receives one bar,
a pair of grip distances, a work envelope and a rhythm. Positions are
in AC02 metres. No motion files, pose streams or subject IDs at inference."""
from tool_clock12 import *
from work_grip12 import *
from stations12 import angle_look
from objects12 import *
from kin12 import fixq,from_world,fk
@dataclass
class Yardwork:
    kind:str='mop'
    cycles:int=4
    front:str='left'
    turn:float=.0
    move:float=.0
    change:int=0
    range:float=1.
    tempo:float=1.
    width:float=.0
    stagger:float=.0
    spacing:float=.0
    handle:float=.0
    fan:float=9.
    life:float=.947
    mode:str='trained'
    seed:int=896
    hz:int=60
    def closed(self):
        assert self.kind in ('mop','sweep','push','rake')
        assert self.front in ('left','right')
        assert self.mode in ('trained','statistics','kinematic')
        assert 1<=self.cycles<=12 and 0<=self.change<self.cycles
        assert .72<=self.tempo<=1.369 and .68<=self.range<=1.174
        assert .0<=self.life<=1.32 and .0<=self.fan<=15.
        assert self.width==0. or .197<=self.width<=.374
        assert self.stagger==0. or .075<=self.stagger<=.486
        assert self.spacing==0. or .249<=self.spacing<=.404
        assert self.handle==0. or 1.002<=self.handle<=1.237
        assert abs(self.turn)<=52. and -.22<=self.move<=.27
        assert self.cycles>1 or abs(self.turn)<=15. and self.move==.0
        assert 30<=self.hz<=120
        return self
TOOLS={'mop':(.267,.403,1.131,.347,.125),
       'sweep':(.242,.109,1.132,.316,.108),
       'push':(.282,.359,1.073,.331,.114),
       'rake':(.302,.329,1.136,.345,.182)}
def plan(p):
    sg=1 if p.front=='left'else -1
    width,step,length0,gap,rear=TOOLS[p.kind]
    step=p.stagger or step
    width=p.width or width
    length0=p.handle or length0
    gap=p.spacing or gap
    transition=abs(p.turn)>15. or abs(p.move)>.012
    k=(p.change or (p.cycles+1)//2) if transition else 0
    amount=1. if transition else .0
    a=pulse_plan(p.kind,p.cycles,p.hz,p.tempo,p.life,p.seed,k,amount)
    a.p=p;a.sg=sg;a.tool=p.kind;a.handle=length0;a.spacing=gap
    a.width=width;a.stagger=step;a.exchange=k
    a.sample=history(a)
    a.work=warp_ahead(a.pulse,a.hz,.0,.026)
    a.chest=drive_at(a,.046 if p.kind!='sweep' else .025)
    a.hips=drive_at(a,.083 if p.kind!='sweep'else .048)
    heel={'mop':.208,'rake':.174,'push':.153,'sweep':.027}[p.kind]
    active=ease(a.work,.05,.985)*heel*p.range
    move0=p.move
    plant_transfer(a,sg,width,step,active.copy(),k,p.turn,move0,rear)
    a.hub=a.move
    # A stationary fan is driven mainly by pelvis and thorax. Crossing
    # the fan boundary starts a foot exchange during the return stroke.
    t=a.t
    lanes=np.cos(.921+np.arange(p.cycles)*2.113)
    yaw0=sg*(p.fan*lanes+.861*a.rand[0,:p.cycles])*RAD
    if p.cycles>1:
        v=yaw0[0]+a.zero
        for j in range(1,p.cycles):
            tm=a.at[2*j]
            v+=(yaw0[j]-yaw0[j-1])*smoother(t,tm-.61*a.period[2*j-1],tm+.28*a.period[2*j])
    else:v=a.zero.copy()
    if not transition:v+=p.turn*RAD*smoother(t,a.at[0],a.at[-1])
    a.lane=v
    return a
def implement(a):
    p=a.p
    sg=a.sg;t=a.t;z=a.zero;g=a.work
    # A single rigid shaft. The high hand goes back towards the abdomen
    # on the pull. The lower one cannot slide independently down the shaft.
    lane=a.lane
    scale=p.range*(1.+.044*vary(a,1))
    f=g*scale
    act=a.hop
    wobble=(.61*np.sin(3.488*t+.162*p.seed)+.39*np.cos(1.28*t+p.seed*.32))*p.life
    k=a.tool
    if k=='mop':
        high=V(.116-.052*f+.008*wobble,1.046-.107*f+.009*wobble,.156+.418*f+.01*act)
        angle0=(-29.4+7.1*g+1.2*vary(a,2))*RAD
        headH=.046+.053*act
    elif k=='sweep':
        # A low, short brush arc with a lighter return stroke.
        f=(g-.5)*scale
        high=V(.068+.053*f+.008*wobble,1.133+.017*a.crest-.016*f,.31+.068*f+.009*wobble)
        angle0=(-19.-98.*f+1.133*vary(a,2))*RAD
        headH=.116+.037*(a.i%2)*a.crest+.047*act
    elif k=='push':
        high=V(.208-.148*f+.01*wobble,.994-.057*f+.006*wobble,.177+.345*f)
        angle0=(-24.+3.*g+2.3*vary(a,2))*RAD
        headH=.071+.015*(a.i%2)*a.crest+.042*act
    elif k=='rake':
        high=V(.206-.13*f+.006*wobble,.987-.044*f+.011*wobble,.128+.342*f)
        angle0=(-26.+4.447*g+1.64*vary(a,2))*RAD
        # Moving outward clears the ground. The tines drag on the way in.
        headH=.062+.094*(1.-a.i%2)*a.crest+.042*act
    high[:,0]*=sg
    headH=np.broadcast_to(headH,len(t))
    # Parameterising height with a soft limit avoids a vertical rod
    # flipping through the face on a shortened custom handle.
    high[:,1]=limit(high[:,1],headH+.512*a.handle,headH+.963*a.handle,.028)
    swing=a.h+lane
    direction=angle0*sg+swing
    top=a.move+mv(ry(swing),high)
    axial=(top[:,1]-headH)/a.handle
    axis=mv(ry(direction),V(.0,axial,-np.sqrt(np.maximum(.0001,1.-axial*axial))))
    a.top=top;a.grip=top-a.spacing*axis;a.axis=axis
    a.base=top-a.handle*axis
    a.direction=direction
    # The linkage pivots beneath the pole. The cleaning pad travels
    # in the work lane even though the upper hand is off the centreline.
    a.face=a.h+.718*lane+sg*(.043-.082*g)
    a.requests={}
    for s in (-1,1):
        front=s==-sg
        if front:
            pole=V(1.176*s,-.372+z,-.527)
            pressure=V(-.53*s,-.894+z,-.287)
            target=a.grip
        else:
            pole=V((.327 if k in ("rake","push")else .543)*s,-.318-.131*g,-1.217)
            pressure=V(-s,-.167+z,-.416)
            target=a.top
        a.requests[s]=simple_request(target,axis,mv(ry(swing),pressure),mv(ry(swing),pole),
                                     bend=.263,smooth=.024 if k!='sweep' else .019,tilt=-.479)
    a.sensors=guesses(a)
    a.policy=({k:a.zero for k in COORDS} if p.mode=='kinematic'
              else body_response(*a.sensors,a.feet,a.h,a.hz,mode=p.mode))
def posture(a):
    p=a.p;z=a.zero;sg=a.sg;g=a.chest;q=a.hips
    # The motion model is a shared prior. A footbar, a power grip or a
    # wide step may require a different arm solve from the mean estimate.
    u=a.policy;b=a.sample
    weight=1. if p.mode!='kinematic' else .0
    def law(k,span):
        x=u[k]
        return limit(x-np.mean(x),-span,span,.055*span)*weight
    def level(k,x,band):
        return limit(u[k]-x,-band,band,.062*band)*weight
    noise=p.life*(.62*np.sin(3.81*a.t+p.seed*.16)+.38*np.cos(1.67*a.t+.21*p.seed))
    tool=a.tool
    if tool=='mop':
        cx=.024-.093*q;cz=-.055+.195*q*p.range
        y=.847-.027*q
        pitch=22.6+24.5*g*p.range
        hip=12.1+19.5*q
        twist=31.-9.13*g;turn=12.+5.6*q;roll=11.4+4.5*g
    elif tool=='push':
        cx=.033-.094*q;cz=-.048+.151*q*p.range
        y=.842-.026*q
        pitch=38.2+14.6*g*p.range
        hip=22.+11.5*q
        twist=28.7-14.8*g;turn=14.+3.3*q;roll=13.2+2.66*g
    elif tool=='rake':
        cx=.018-.086*q;cz=-.067+.162*q*p.range
        y=.842-.031*q
        pitch=29.1+16.5*g*p.range
        hip=18.+14.3*q
        twist=36.-15.*g;turn=13.+7.3*q;roll=11.4+4.5*g
    else:
        cx=.019-.037*q;cz=.031-.024*q
        y=.881-.006*q
        pitch=19.7+3.7*g
        hip=7.8+3.4*q
        twist=14.2-12.9*g;turn=3.4-3.7*q;roll=4.6+1.08*g
    a.correction=V(z,z,z);a.bendAdj=z.copy();a.twistAdj=z.copy()
    local=V(sg*(cx+.343*b['body_x'])+.37*law('shift',.059)+.03*a.lane,
             y+.21*b['height']-.169*level('lower',.082,.089)+.004*noise,
             cz+.33*b['body_z']+.253*law('advance',.081))
    a.nominal=a.move+mv(a.axes,local)+footing_bias(a)
    a.pitch=(pitch+.392*b['lean']+.31*law('lean',15.)+.13*level('lean',29.,15.)+1.46*noise)*RAD
    a.hipPitch=(hip+.42*b['hip']+.134*law('lean',16.)+.827*noise)*RAD
    a.turn=sg*(turn+.39*b['heading'])*RAD+.483*warp_ahead(a.lane,a.hz,.127)+.212*law('pelvis',27.)*RAD
    a.twist=sg*(twist+.241*b['twist'])*RAD+.93*warp_ahead(a.lane,a.hz,.079)+.291*law('twist',18.)*RAD
    a.roll=(sg*(roll+.209*b['slant'])+.165*law('slope',13.)+.66*noise)*RAD
    a.side=(-sg*(3.146+2.63*g)+.341*law('side',9.)+.141*b['bend'])*RAD
    a.rollHip=sg*(3.3+.83*g)*RAD+.31*law('roll',5.)*RAD
    a.target=warp_ahead(a.base,a.hz,.153,.135)
    a.target[:,1]+=.137
def build_spine(a,eyes):
    p=a.p;z=a.zero
    a.root=a.nominal+mv(a.axes,a.correction)
    pitch=a.pitch+a.bendAdj
    r=spine(a.h,pitch,a.hipPitch+.689*a.bendAdj,hip_yaw=a.turn+.318*a.twistAdj,
           twist=a.twist+a.twistAdj,side=a.side,shoulders=a.roll,hip_roll=a.rollHip,
           gaze=a.lane*.39,view=.608+.21*a.chest,head_roll=a.roll*.19)
    a.r=r
    r[0]=np.broadcast_to(ID,(len(z),3,3))
    for s in (-1,1):
        i=wrist(s)-3
        front=s==-a.sg
        pro=(.207+.116*a.chest)if front else (-.056+.121*a.chest)
        r[i]=r[i]@xyz(z,-s*pro,s*(-.111-.049*a.chest))
    a.pay=legs_from_anchors(a.root,r,a.feet,a.hz,min_angle=.152,soft=.071,heading=a.h)
    if not eyes:return
    for s in (-1,1):
        high=ray(.22+z,s*(.29+z))
        fore=ray(.832+z,.02*s+z)
        arm_vectors(r,s,a.h,high,fore,curl=.36)
    a.pre=r.copy()
    angle_look(a,a.target,z+.834,span=1.135,limit_down=1.138)
def balance(a):
    for _ in range(4):
        build_spine(a,False)
        err=shoulder_errors(a)
        d=err.offset
        x,z=d[:,0],d[:,2]
        adj=.762*d
        adj[:,1]*=.687
        charge=limit(.989*z-.794*d[:,1],-.098,.118,.011)
        a.correction+=smooth(adj,.062*a.hz)
        a.correction[:,0]=limit(a.correction[:,0],-.093,.093,.013)
        a.correction[:,2]=limit(a.correction[:,2],-.117,.117,.013)
        a.correction[:,1]=limit(a.correction[:,1],-.132,.047,.008)
        a.bendAdj=limit(a.bendAdj+.714*charge,-.16,.285,.012)
        lean=err.lr[:,2]-.42*err.lr[:,1]
        a.twistAdj=limit(a.twistAdj+smooth(lean*.649,.042*a.hz),-.233,.239,.018)
    build_spine(a,True)
    both_hands(a)
def run_yard(p):
    a=plan(p.closed());implement(a);posture(a);balance(a)
    return a
def yard(cfg,debug=False):
    if isinstance(cfg,dict):cfg=Yardwork(**cfg)
    a=run_yard(cfg)
    from implement_scene12 import yardroom
    a.scene=yardroom(a)
    k=a.tool
    marks=[]
    for i in range(a.n):
        m,n={'mop':('送到前方','收回身前'),'sweep':('向侧面扫','扫回'),'push':('向外推','收回'),'rake':('移耙','回拉')}[k]
        if i<2 or i==a.n-1:marks.extend([(m,a.at[2*i+1]),(n,a.at[2*i+2])])
    if a.transfer:
        j0,j1,j2=a.step_at
        marks.extend([('换向迈步',j0),('后脚跟上',j1),('换好站位',j2)])
    filtered=[]
    for label,t in sorted(marks,key=lambda v:v[1]):
        if filtered and t-filtered[-1][1]<.145:continue
        filtered.append([label,round(float(t),4)])
    a.events=filtered
    x=fixq(from_world(a.root,a.r))
    assert np.isfinite(x).all()
    return (x,a) if debug else x

