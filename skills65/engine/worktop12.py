"""Two-hand vertical press and horizontal rolling. The task provides
the mechanism and the direction of the palms. The same learned body
and grip solver respond to both hands. No matching source is needed."""
from tool_clock12 import *
from work_grip12 import *
from stations12 import angle_look
from objects12 import *
from kin12 import fixq,from_world,fk
@dataclass
class Worktop:
    kind:str='pump'
    cycles:int=4
    lead:str='left'
    height:float=.0
    handle:float=.0
    width:float=.261
    grip:float=.0
    range:float=1.
    offset:float=.0
    tempo:float=1.
    load:float=.65
    life:float=.89
    yaw:float=.0
    mode:str='trained'
    seed:int=744
    hz:int=60
    def closed(self):
        assert self.kind in ('pump','roll')and self.lead in ('left','right')
        assert 1<=self.cycles<=14 and .68<=self.range<=1.129
        assert self.height==0. or .585<=self.height<=.749 if self.kind=='pump' else self.height==0. or .668<=self.height<=.908
        assert self.handle==0. or .296<=self.handle<=.482
        assert .196<=self.width<=.337 and (self.grip==0 or .162<=self.grip<=.348)
        assert abs(self.offset)<=(.07 if self.kind=='pump'else .179)
        assert abs(self.yaw)<=22. and .723<=self.tempo<=1.324
        assert .0<=self.life<=1.31 and .0<=self.load<=1.11
        assert self.mode in ('trained','statistics','kinematic')
        assert 30<=self.hz<=120
        return self
def program(p):
    pump=p.kind=='pump'
    profile=(.436+.137*p.load,.389+.046*p.load)if pump else(.516+.127*p.load,.484+.045*p.load)
    a=pulse_plan(p.kind,p.cycles,p.hz,p.tempo,p.life,p.seed,custom=profile,start=.323,end=.476)
    sg=1 if p.lead=='left'else -1
    a.sg=sg;a.p=p;a.ispump=pump
    a.L=p.load
    a.width=p.grip or (.226 if pump else .314)
    a.surface=p.height or (.616 if pump else .793)
    a.angle=p.yaw*RAD
    a.press=warp_ahead(a.pulse,a.hz,.0,.019)
    a.stern=drive_at(a,.049)
    a.step=drive_at(a,.091)
    a.dynamics=drive_at(a,.029)
    a.relax=drive_at(a,-.039)
    a.breath=.63*np.sin(a.t*3.816+p.seed*.471)+.37*np.cos(a.t*2.674-p.seed*.02)
    heel=(.046 if pump else .086)*a.step
    plant_transfer(a,sg,p.width,.225 if pump else .206,heel,outward=.181)
    a.plate=.028 if pump else 0.
    if pump:
        f=a.feet[int(sg<0)]
        f['ank'][:,1]+=a.plate
    return a
def target(a):
    p=a.p;z=a.zero;g=a.press
    swing=vary(a,1)
    # One rigid handle on a guided stem. The optional offset changes the
    # entire pump location, keeping the shoe on the plate.
    if a.ispump:
        h=a.surface
        start=min(h+.452,1.142)
        length0=(start-h)*p.range
        a.reach=length0
        dz=p.handle or .397
        a.counter=V(p.offset,.0,dz)
        # Fixed bottom. A stronger press has a longer deceleration.
        brake=.027*(.42+p.load)*np.sin(PI*g)**2
        stroke=1.-g+brake
        center=a.counter+V(.0,h+stroke*length0,.0)
        yaw0=z+p.yaw*RAD
        a.plateAt=V(-a.sg*p.width*.5,.0,.117)
        a.watch=center+V(-a.sg*.014,-.115,.051)
    else:
        long=p.handle or .36
        a.beam=.042
        a.reach=.289*p.range
        a.radius=.143
        a.boardAt=V(p.offset,a.surface,long+.135)
        step=a.reach*g*(1.+.036*swing)
        squash=.0043*np.sin(PI*g)**2
        yaw0=p.yaw*RAD+.028*a.breath+.024*vary(a,3,.0,.033)
        lateral=.016*vary(a,2)+.009*p.life*np.sin(2.14*a.t)
        a.centreHeight=a.surface+.029+.023+a.beam
        center=a.boardAt+mv(ry(yaw0),V(lateral,a.centreHeight-a.surface-squash,step-.123))
        a.watch=center+mv(ry(yaw0),V(lateral,.0,.077))
        a.spin=step/a.beam
    a.center=center;a.barYaw=yaw0
    a.bar=mv(ry(yaw0),EX)
    a.requests={}
    for s in (-1,1):
        target0=center+s*a.bar*(.5*a.width)
        # Thumb sides face the middle. Overhand pressure is down, with
        # enough pronation for the forearm to descend during the stroke.
        axis=-s*a.bar
        pitch=(.173+.073*g)if a.ispump else(.166+.233*g)
        inward=mv(ry(yaw0),V(.04*s,-.99+z,-pitch))
        k=.946 if a.ispump else .776
        guide=mv(ry(yaw0),V(s*(k+.193*g),-.592-.092*g,-.87))
        req=simple_request(target0,axis,inward,guide,bend=.238,smooth=.024,tilt=-.134)
        a.requests[s]=req
    a.sensors=guesses(a)
    a.policy={k:z for k in COORDS}if p.mode=='kinematic'else body_response(*a.sensors,a.feet,a.h,p.hz,mode=p.mode)
def respond(a):
    p=a.p;z=a.zero;sg=a.sg;g=a.stern;load=a.step;power=p.load
    u=a.policy
    def varying(k,spread):
        return limit(u[k]-np.mean(u[k]),-spread,spread,.045*spread)
    side=sg*1.
    press=a.dynamics
    smoothVary=a.breath*p.life
    route=warp_ahead(a.center[:,0],p.hz,.114,.079)
    r=warp_ahead(a.center[:,2],p.hz,.08,.081)
    if a.ispump:
        # With one foot holding the base, the pelvis moves forward and
        # down before full compression. Let the upper back return last.
        high=.891-.159*max(.0,1.006-a.surface-a.reach)
        effort=(.642-a.surface)/.12
        shift=side*(-.012-.028*load)
        advance=.014+(.064+.031*power)*load
        lower=high-(.061+.039*power+.031*effort)*load
        lean=13.+(.59+.41*power)*(29.+6.1*effort)*g
        hips=4.+(.83+.19*power)*(20.+4.1*effort)*load
        roll=sg*(.015+.019*load)
        torque=.018*sg+.03*sg*load
    else:
        deficit=(.793-a.surface)/.117
        shift=.011*side-.019*side*load
        advance=.017+(.079+.022*power)*load+.27*(r-.52)
        lower=.872-.023*load-.032*deficit
        lean=19.+13.*deficit+(.85+.15*power)*g*19.*p.range
        hips=8.+5.2*deficit+15.*load*p.range
        roll=sg*(.026+.024*load)
        torque=sg*(.017+.044*load)
    phase=.074*vary(a,1,.0,.043)
    effort=.67+.33*press
    a.nominal=V(shift+.354*route+.30*varying('shift',.052),lower-.185*varying('lower',.071)+.0042*smoothVary,
                advance+.34*varying('advance',.067)+.0047*phase)
    a.pitch=limit((lean+.437*varying('lean',17.)+1.73*smoothVary)*RAD,.061,1.174,.049)
    a.hipPitch=(hips+.123*varying('lean',17.)+.61*smoothVary)*RAD
    a.turn=.231*a.barYaw+.242*varying('pelvis',19.)*RAD+.042*sg*effort+.127*route
    a.twist=.597*a.barYaw+.431*varying('twist',18.)*RAD+torque+.593*route
    a.roll=roll+.178*varying('slope',6.)*RAD+.014*smoothVary
    a.side=.496*route+.209*varying('side',7.)*RAD-.27*roll
    a.legroll=.22*roll+sg*a.plate*.431-.012*sg*load+.005*smoothVary
    a.offset=V(z,z,z)
    a.backadd=z.copy();a.twistadd=z.copy()
def pose(a,hands=False):
    p=a.p;z=a.zero
    root=(a.nominal+a.offset).copy()
    r=spine(a.h,a.pitch+a.backadd,a.hipPitch+.716*a.backadd,hip_yaw=a.turn,
         twist=a.twist+a.twistadd,hip_roll=a.legroll,shoulders=a.roll,side=a.side,view=.751+.191*a.dynamics,
         gaze=a.twist*.45,head_roll=a.roll*.36)
    r[0]=np.broadcast_to(ID,(len(a.t),3,3))
    for s in [-1,1]:
        j=wrist(s)-3
        r[j]=r[j]@xyz(z,-s*(.187+.06*a.press),-s*(.083+.066*a.stern))
    a.root=root;a.r=r
    a.pay=legs_from_anchors(root,r,a.feet,a.hz,min_angle=.154,soft=.064)
    if not hands:return
    for s in [-1,1]:
        arm_vectors(r,s,a.h,ray(.061+z,s*(.277+z)),ray(z+.923,s*(.06+z)),curl=.384)
    a.pre=r.copy()
    angle_look(a,warp_ahead(a.watch,a.hz,.088,.158),z+.768,span=.802,limit_down=1.224)
    both_hands(a)
def solve_press(a):
    # A shared reachable envelope from both hands. No isolated reach IK
    # stopping the handle or pausing the actor at a stroke boundary.
    for _ in range(4):
        pose(a)
        q=shoulder_errors(a)
        v=q.offset
        d=smooth(v*.714,.063*a.hz)
        d[:,1]*=.922;d[:,0]*=1.13
        a.offset=limit(a.offset+d,[-.115,-.136,-.109],[.115,.06,.164],.011)
        impulse=.97*v[:,2]-.61*v[:,1]
        a.backadd=limit(a.backadd+.67*impulse,-.19,.237,.017)
        a.twistadd=limit(a.twistadd+.83*(q.lr[:,2]-.32*q.lr[:,1]),-.241,.241,.013)
    pose(a,True)
def worktop(cfg,debug=False):
    if isinstance(cfg,dict):cfg=Worktop(**cfg)
    a=program(cfg.closed());target(a);respond(a);solve_press(a)
    a.events=[]
    for i in range(a.n):
        n,m=('压到底','提起') if a.ispump else ('向外滚','擀回')
        if i<2 or i==a.n-1:a.events+=[[n,round(float(a.at[2*i+1]),4)],[m,round(float(a.at[2*i+2]),4)]]
    from bench_scene12 import table_scene
    a.scene=table_scene(a)
    x=fixq(from_world(a.root,a.r))
    assert np.isfinite(x).all()
    return (x,a) if debug else x

