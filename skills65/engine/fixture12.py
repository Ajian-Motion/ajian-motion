"""A stationary power grip can be composed with a moving palm or shaft.
The non-dominant hand is solved from its own target on every frame."""
from worktop12 import *
from bench_scene12 import tube,HORIZ,COTTON,ORANGE,LINE,THREAD,STEEL
from kin12 import blend,align,xyz
@dataclass
class Fixture:
    kind:str='wipe'
    active:str='right'
    height:float=.769
    offset:float=.0
    depth:float=.495
    orientation:float=.0
    rounds:int=4
    radius:float=1.
    pressure:float=.63
    tempo:float=1.
    width:float=.314
    life:float=.942
    direction:int=1
    mode:str='trained'
    seed:int=971
    hz:int=60
    def closed(self):
        assert self.kind in ('wipe','stir')and self.active in ('left','right')
        assert self.direction in (-1,1)and .69<=self.height<=.886 and .398<=self.depth<=.59
        assert abs(self.orientation)<=23. and abs(self.offset)<=.141 and .208<=self.width<=.393
        assert .718<=self.tempo<=1.34 and .713<=self.radius<=1.09 and .0<=self.life<=1.21
        assert 2<=self.rounds<=10 and .0<=self.pressure<=1.
        assert 30<=self.hz<=120 and self.mode in ('trained','statistics','kinematic')
        return self
@lru_cache(1)
def calibration():
    with np.load(model_folder()/'I7/cloth.npz',allow_pickle=False)as m:return m['cloth']
def station(p):
    wipe=p.kind=='wipe';k=1 if p.active=='right'else -1
    rng=np.random.default_rng(p.seed+3317)
    profile=calibration()
    m=.5*(profile[0]+profile[1])
    speed=(m[1]+.081,m[1]-.037)if wipe else (.548,.498)
    a=pulse_plan(p.kind,p.rounds,p.hz,p.tempo,p.life,p.seed,custom=speed,start=.456,end=.612)
    a.p=p;a.sg=k;a.wipe=wipe;a.surface=p.height;a.plate=.0
    a.pos=V(p.offset,.0,p.depth)
    a.rot=ry(p.orientation*RAD)
    a.gate=smoother(a.t,.04,a.at[0]+.12)*(1.-smoother(a.t,a.at[-1]-.06,a.t[-1]-.061))
    # Progress is monotone throughout the working interval. A hand-drawn
    # curve would otherwise stop at the boundary of every half-stroke.
    u=.5*(a.i+a.u);u=smooth(u,.072*a.hz)
    a.theta=2.*PI*u
    a.motion=u
    a.rate=a.theta+.067*np.sin(2.*a.theta)*p.life
    wrap=np.sin(PI*a.u[:,None]*np.arange(1,4))
    w=limit(a.u+wrap@m[2:],.0,1.,.026)
    a.advance=smooth(np.where(a.i%2==0,w,1.-w),.025*a.hz)
    a.press=a.advance if wipe else .5-.5*np.cos(a.rate)
    a.stern=warp_ahead(a.press,a.hz,.054,.044)
    a.dynamics=warp_ahead(a.press,a.hz,.027,.041)
    a.step=warp_ahead(a.press,a.hz,.092,.074)
    a.breath=(.66*np.sin(a.t*3.46+p.seed*.033)+.34*np.cos(a.t*2.54-p.seed*.17))*p.life
    a.heel=(.088 if wipe else .031)*a.step
    plant_transfer(a,-k,p.width,.186 if wipe else .117,a.heel,outward=.182)
    a.target={};a.requests={};a.signals={}
    return a
def place(a):
    p=a.p;z=a.zero;h=a.surface;k=a.sg
    def fixed(x,y,z):return a.pos+mv(a.rot,V(x,h+y,z))
    # Balancing hand holds a low wooden cross handle in both tasks.
    a.stay=fixed(-k*.235,(.106 if a.wipe else .121)+z,-.054 if a.wipe else -.013)
    anchor=simple_request(a.stay,mv(a.rot,V(k,z,z)),mv(a.rot,V(k*.14,-1.+z,-.366)),
        mv(a.rot,V(-k*.854,-.53+z,-1.04)),bend=.291,smooth=.032,tilt=-.257)
    a.requests[-k]=anchor
    a.signals[-k]=a.stay+mv(a.rot,V(-k*.012,.017+z,-.065))
    if a.wipe:
        # Adjacent swaths overlap. The forward hand can change lanes
        # without reversing velocity in both axes simultaneously.
        lane=k*(.116+.119*p.direction*np.sin(PI*(a.motion/a.n-.5))+
            .048*np.sin(a.theta+.177)+.01*vary(a,3))
        r=p.radius*(1.+.066*vary(a,0))
        step=(a.advance-.5)*.248*r
        front=step+.009*vary(a,1)
        a.pressure=.85+.15*np.sin(PI*a.advance)**2
        yaw0=p.orientation*RAD+k*(-.337+.109*np.cos(a.theta)+.095*vary(a,2))
        # Clip the outer corners, not the centre. Keep the lateral
        # acceleration continuous around the turn at the tray rim.
        turn=yaw0-p.orientation*RAD
        margin=.339-.0675*np.cos(turn)-.072*abs(np.sin(turn))
        edge=.258-.072*np.cos(turn)-.0675*abs(np.sin(turn))
        lane=limit(lane,-margin,margin,.016)
        front=limit(front,-edge,edge,.009)
        a.cloth=fixed(lane,.046+z,front)
        a.yaw=yaw0
        finger=mv(ry(yaw0),EZ)
        tip=a.cloth+.012*EY-.024*finger
        a.finger=finger
        a.normal=V(z,-1.+z,z)
        a.goal=tip
        a.signals[k]=tip-.043*finger+.071*EY
        a.guide=mv(a.rot,V(k*(.73+.152*a.press),-.372+z,-.836))
        a.watch=a.cloth+.073*finger
    else:
        # The spoon tip moves on a smaller radius than the handle. Keep
        # the lifting stroke inside the bowl until clear of the far rim.
        cos=np.cos(a.rate);sin=np.sin(a.rate)*k*p.direction
        release=smoother(a.t,a.at[-1]-.08,a.t[-1]-.071)
        initial=1.-smoother(a.t,.0,a.at[0]+.042)
        u=1.-.44*release-.414*initial
        span=.083*u*p.radius*(1.+.063*vary(a,0))
        a.bowl=fixed(.019*k,.0,.0)
        tip=a.bowl+mv(a.rot,V(span*sin,.048+.014*np.sin(a.theta-.42)+.098*release+.049*initial,-span*cos))
        lean=V(k*(.297+.049*vary(a,2))+.094*sin,1.+z,-.253-.127*cos)
        axis=unit(mv(a.rot,lean))
        # Move the centre of the stirring circle slightly away from the
        # handle when the inclined shaft needs clearance at the rim.
        tip+=mv(a.rot,V(-k*.008,z,.011))
        span=(a.surface+.162-tip[:,1])/axis[:,1]
        reach=tip+span[:,None]*axis-a.bowl
        reach[:,1]=.0
        dist=length(reach)
        tip-=unit(reach)*(.006*np.logaddexp(.0,(dist-.137)/.006))[:,None]
        a.spoon=tip;a.axis=axis
        a.rotation=align(np.broadcast_to(EY,(len(z),3)),axis)@ry(a.rate*.17)
        goal=tip+.236*axis
        guide=mv(a.rot,V(k*.747,-.583+z,-.829))
        inside=mv(a.rot,V(-k+.0*z,-.169,-.397))
        a.requests[k]=simple_request(goal,axis,inside,guide,bend=.349,smooth=.031,tilt=-.428)
        a.goal=goal
        a.signals[k]=goal+mv(a.rot,V(.016*k,z-.014,-.078))
        a.watch=a.bowl+mv(a.rot,V(.48*span*sin,.069+z,-.3*span*cos))
    a.policy={i:z for i in COORDS}if p.mode=='kinematic'else body_response(a.signals[-1],a.signals[1],a.feet,a.h,p.hz,mode=p.mode)
def follow(a):
    p=a.p;k=a.sg;z=a.zero
    def cue(key,limit0):
        b=a.policy[key]
        return limit(b-b.mean(),-limit0,limit0,.15*limit0)
    g=a.stern;q=a.step;effort=p.pressure;w=a.wipe
    target=warp_ahead(a.goal,a.hz,.082,.092)
    drift=target[:,0]-target[:,0].mean()
    work=warp_ahead(a.gate,a.hz,.132,.104)
    h=(.783-p.height)/.11;dz=(p.depth-.484)/.118
    smoothB=a.breath;ang=p.orientation*RAD
    if w:
        pitch=27.1+11.6*h+4.3*dz+12.4*g+4.9*effort*work
        dy=.864-.028*h-.023*q
        lean=11.+6.2*h+9.4*q
        reach=.061+.069*q+.042*dz
        yaw=.069+.187*g
        roll=.039+.069*g+.033*work
    else:
        pitch=15.3+6.5*h+2.2*dz+4.4*g+2.4*work
        dy=.883-.017*h-.008*q
        lean=4.9+3.2*h+3.33*q
        reach=.029+.028*q+.038*dz
        yaw=.017+.074*g
        roll=.016+.033*g
    a.nominal=V(.317*p.offset+.187*drift+.25*cue('shift',.061)-k*.012,
       dy-.145*cue('lower',.049)+.0032*smoothB,
       reach+.37*cue('advance',.062)+.008*work)
    a.pitch=(pitch+1.24*smoothB+.219*cue('lean',13.))*RAD
    a.hipPitch=(lean+.15*cue('lean',15.))*RAD
    a.turn=.291*ang-.28*k*yaw+.247*drift+.11*p.offset+.202*RAD*cue('pelvis',17.)
    a.twist=.518*ang-k*yaw+.56*drift+.68*p.offset+.317*RAD*cue('twist',19.)
    a.roll=-k*roll+.106*cue('slope',9.1)*RAD+.011*smoothB
    a.side=.515*p.offset+.403*drift+.016*k+.223*cue('side',7.)*RAD
    a.legroll=a.roll*.277+.005*smoothB
    a.offset=V(z,z,z);a.backadd=z.copy();a.twistadd=z.copy()
def touch(a,s,apply):
    if s in a.requests:
        return grasp_arm(a,s,a.requests[s],apply)
    state=a.r if apply else a.r.copy()
    on=a.zero+1.
    if not apply:
        j=wrist(s);origin=estimate(a.root,a.r,j-2);tip=a.signals[s]
        # A first estimate in the travel direction. Palm heel and all
        # fingers get a calibrated support-plane solve on the last pass.
        _,_,elbow,end=aim_joint(origin,tip,a.guide,s,straight=.262,fold=2.321,fade=.022)
        return SimpleNamespace(excess=tip-end)
    v=push_pose(s,a.root,state,a.goal,a.normal,a.finger,a.guide,on,.13*on,len(on)//2,a.hz,
         straight=.252,soft=.025,caps=(.376,.417,.215),slide=True)
    v.palm=palm_directions(s,v.hand)[1]
    return v
def solve(a):
    for _ in range(5):
        pose(a,False)
        errs=[touch(a,s,False).excess for s in [-1,1]]
        l,r=errs
        w=length(l)/np.maximum(.001,length(l)+length(r))
        bias=combine(r,l,w);d=smooth(bias*.761,.074*a.hz)
        a.offset=limit(a.offset+d,[-.124,-.148,-.121],[.124,.063,.139],.013)
        a.backadd=limit(a.backadd+.652*(bias[:,2]-.77*bias[:,1]),-.195,.293,.026)
        a.twistadd=limit(a.twistadd+.841*smooth(l[:,2]-r[:,2]-.37*(l[:,1]-r[:,1]),.048*a.hz),-.314,.31,.015)
    pose(a,False)
    z=a.zero
    for s in [-1,1]:
        arm_vectors(a.r,s,a.h,ray(.142+z,s*(.28+z)),ray(.856+z,s*(.072+z)),curl=.263)
    a.pre=a.r.copy()
    angle_look(a,warp_ahead(a.watch,a.hz,.127,.159),z+.831,span=.918,limit_down=1.302)
    a.hands={s:touch(a,s,True)for s in [-1,1]}
def geometry(a):
    h=a.surface;t=a.t;k=a.sg
    room=flat_room('按稳托盘擦拭'if a.wipe else'扶稳锅把搅拌')
    room['blocks']+=stand_table(a.pos,h,a.p.orientation*RAD,width=1.038,depth=.634)
    upright=[]
    pos=a.stay[0]-h*EY
    station=a.pos+h*EY
    def at(u):return mv(tr(a.rot),u-station).tolist()
    x,y,z=at(a.stay[0])
    parts=[tube([x-.073,y,z],[x+.073,y,z],.0128,WOOD)]
    for sign in (-1,1):
        parts.append(tube([x+.07*sign,y,z],[x+.07*sign,.034 if a.wipe else .079,z],.0087,DEEP))
    if a.wipe:
        parts.extend([box([.0,.012,.0],[.702,.024,.534],GREEN),
           box([.0,.026,.0],[.681,.009,.512],GLAZE)])
        for j in [-1.,1.]:
            parts.extend([box([.348*j,.031,.0],[.008,.027,.538],DEEP),
             box([.0,.031,.264*j],[.696,.027,.008],DEEP)])
        pad=[box([.0,.0,.0],[.135,.027,.144],ORANGE),box([.0,.008,.0],[.122,.014,.133],COTTON),
            box([-.046,.016,.0],[.006,.002,.132],LINE)]
        room['objects']=[object_motion('折叠布巾',t,a.cloth,ry(a.yaw),pad)]
    else:
        c=at(a.bowl)
        parts.extend([turn_part(c,[[.0,.0],[.0,.129],[.018,.144],[.071,.158],[.154,.165],[.157,.164,GOLD],
            [.161,.16],[.16,.153,GLAZE],[.027,.134,GLAZE],[.027,.0]],GREEN,detail=44),
            cylinder([c[0],.079,c[2]],.146,.008,[.904,.635,.239],n=44),
            tube([x-.081,.081,z],[x+.081,.081,z],.018,DEEP),
            tube([x,.078,z],[c[0],.078,.0],.016,DEEP)])
        shaft=[cylinder([.0,.186,.0],.0115,.302,WOOD),cylinder([.0,.299,.0],.0125,.068,ORANGE),
            round_shape([0.,.028,.0],.026,1.732,WOOD),cylinder([0.,.337,.0],.012,.005,GOLD)]
        room['objects']=[object_motion('长柄木勺',t,a.spoon,a.rotation,shaft)]
    room['blocks'].extend(place_parts(station,a.rot,parts))
    return room
def bimanual(cfg,debug=False):
    if isinstance(cfg,dict):cfg=Fixture(**cfg)
    a=station(cfg.closed());place(a);follow(a);solve(a);a.scene=geometry(a)
    a.events=[['压稳托盘'if a.wipe else'扶稳锅柄',round(float(a.at[0]),4)]]
    for i in range(a.n):
        if i<2 or i==a.n-1:
            a.events.extend([[n,round(float(a.at[2*i+j]),4)]for j,n in enumerate(('向前擦','顺弧线收回')if a.wipe else('搅过远端','转回身前'),1)])
    a.events.append(['收力'if a.wipe else'提勺',round(a.t[-1]-.058,4)])
    x=fixq(from_world(a.root,a.r));assert np.isfinite(x).all()
    return (x,a)if debug else x

