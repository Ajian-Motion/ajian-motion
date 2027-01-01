"""Single-handed pickup and placement on AC02. Intent sets the object,
support height and destination. Statistical fields handle body timing.
Task geometry, the support footprint and the rest mesh constrain the reach."""
from pickup_field12 import *
from shelf_field12 import *
from grip12 import *
from objects12 import flat_room,stand_object,object_offset,stand_table,object_motion
from rest12 import Idle,standing
from space12 import guard_leg
from lower12 import pass_thigh
from kin12 import lin
@dataclass
class Acquire:
    item:str='cup'
    action:str='lift'
    x:float=.213
    z:float=.481
    height:float=.842
    radius:float=.034
    size:float=.0
    grip:str='auto'
    hand:str='auto'
    pace:float=1.
    urgency:float=.17
    step:str='auto'
    start:str='stand'
    width:float=.217
    stagger:float=.033
    before:float=.613
    after:float=1.04
    life:float=.927
    hip_hinge:float=.762
    seed:int=1281
    hz:int=60
    def closed(self):
        assert .0<=self.hip_hinge<=1.
        assert self.item in ('cup','orange','ball','bottle')
        assert self.action in ('lift','put','stow')
        assert self.grip in ('auto','over','side')
        assert self.hand in ('auto','right','left')
        assert self.step in ('auto','still','step')
        assert self.start in ('stand','low')
        assert .0259<=self.radius<=.0461 and (self.size==.0 or .063<=self.size<=.287)
        assert .139<=self.width<=.319 and abs(self.stagger)<=.198
        assert .371<=self.before<=12. and .446<=self.after<=12.
        assert .692<=self.pace<=1.454 and .0<=self.urgency<=1. and 30<=self.hz<=120
        assert .0<=self.height<=1.452 and .0<=self.life<=1.372
        assert .238<=np.hypot(self.x,self.z)<=.868 and self.z>=-.173
        if self.start=='low':assert self.height<.721
        return self
def hand_direct(plan):
    use_left=(plan.hand=='left')or (plan.hand=='auto' and plan.x<0.)
    return -1 if use_left else 1
def dimensions(p):
    if p.item in ('cup','bottle'):return p.size or (.119 if p.item=='cup'else .192)
    return p.radius*2.
def item_type(p):
    return 'fruit'if p.item in ('orange','ball')else 'vessel'
def pick_layout(p):
    p=p.closed()
    sign=hand_direct(p)
    kind=item_type(p)
    radius=p.radius
    h=dimensions(p)
    off=object_offset(p.item,radius,h)
    y=off+p.height
    goal=np.array([p.x*sign,y,p.z])
    az=np.arctan2(goal[0],goal[2])
    if az<-.817 or az>1.946:
        raise ValueError('Turn toward the target first or use the other hand')
    length0=np.hypot(goal[0],goal[2])
    down=ease(.937-y,.0,.728)
    floor=ease(.563-y,.0,.451)
    high=ease(y,1.097,1.513)
    outward=ease(az,.184,1.43)
    # Near and far are a continuum relative to arm length, not a clip id.
    reach=np.hypot(goal[0]-.107,goal[2]-.023)+.042*outward
    near=1.-ease(reach,.368,.576)
    low=float(p.start=='low')
    if low:down=down*.529;floor=floor*.58
    urgency=p.urgency
    query=(np.clip(y,.015 if low else .36,1.61),outward,near,urgency,low)
    pred=reach_parameters(*query)
    placing=p.action=='put';stow=p.action=='stow'
    face='over' if kind=='fruit'else 'side'
    if p.grip!='auto':face=p.grip
    if kind=='vessel' and face=='over':raise ValueError('Use a side hold on a tall vessel')
    return SimpleNamespace(p=p,sign=sign,goal=goal,y=y,az=az,reach=reach,radius=radius,height=h,offset=off,
        pitchUp=high,down=down,floor=floor,low=low,near=near,lat=outward,query=query,given=pred,
        phi=length0,placing=placing,stow=stow,kind=kind,face=face,dir=mv(ry(az),EZ),hz=p.hz)
def step_length(a):
    p=a.p
    available=.449+.051*a.down-.026*a.pitchUp-.067*a.floor+.043*a.lat
    if a.kind=='vessel':available-=.009
    if p.step=='still':return .0
    dist=a.reach-available-.358*p.stagger
    v=(.027+max(.0,1.004*dist)+.268*a.given['support'])*ease(dist,-.023,.119)
    v+=.017*ease(dist+.236*p.urgency,.068,.282)
    if p.step=='step':v=max(v,.147)
    if a.low:v*=.674
    if v<(.078 if a.floor>.28 else .049):v=.0
    return float(np.clip(v,.0,.483))
def pick_clock(a):
    p=a.p;hz=p.hz
    a.step=step=step_length(a)
    long=ease(step,.04,.367)
    # Median duration with small conditioning. Whole-body shifts lengthen
    # the approach on this rig. No instantaneous teleport is required.
    base=.558+.068*a.placing+.052*a.stow+.176*long+.054*a.lat+.183*a.pitchUp
    descent=.232*a.down+.371*a.floor-.087*a.low
    speed=p.pace*(1.+.257*p.urgency)
    d=(base+descent)/speed
    rec=(.604+.224*long+.251*a.down+.258*a.floor+.131*a.placing+.169*a.pitchUp)/speed
    on=round(hz*p.before)/hz
    c=round(hz*(on+d))/hz
    extra=(.932+.225*long)/speed if a.stow else .217/speed
    total=c+rec+extra+p.after
    init=Idle(seconds=total,hz=hz,seed=p.seed,life=p.life*.787,stance=p.width,stagger=p.stagger,support=-.011)
    x,base=standing(init,True)
    t=base.t;dt=t-c
    d=c-on
    u=np.where(dt<0.,dt/d,dt/(.739*rec))
    us=np.where(dt<0.,dt/(d+.061),dt/rec)
    rng=np.random.default_rng(p.seed)
    vari=np.clip(rng.normal(size=5),-.879,.879)*p.life*.209
    field=pick_curves(u,*a.query,variation=vari)
    shelf=shelf_curve(us,a.y,1.,a.placing)
    # Weight shift precedes the wrist. The motion of the body continues
    # after first contact. Each layer decays to the natural quiet signal.
    v=lambda offset:lin(t,on+offset,c+offset)
    a.curves=field;a.support=shelf;a.t=t;a.zero=t*.0;a.dt=dt;a.u=u
    a.d=d;a.back=rec;a.c=c;a.on=on;a.rate=speed;a.rest=x;a.base=base
    a.pre=base.world;a.r={k:z.copy()for k,z in base.world.items()}
    a.active=smoother(us,-1.141,-.462)*(1.-smoother(us,.287,1.26))
    a.grasp=round(hz*c)
    a.sideStep=long
    a.events=[['看向目标',max(.0,on-.26-.12*a.pitchUp)],['伸手'if not a.placing else '送出',max(.016,on-.124*a.pitchUp)]]
    if step>.041:a.events.append(['补步',on+.071*d])
    a.events.append(['放下'if a.placing else'拾起',c])
    a.events+=[['离手'if a.placing else'回收',c+.233*rec]]
    if a.stow:a.events+=[['收到腰侧',c+1.065*rec]]
    a.events.append(['回稳',c+rec+extra])
    a.events.sort(key=lambda x:x[1])
def inset(a):
    return a.radius+.013+.05*ease(a.phi,.367,.562)
def stage_pick(a):
    p=a.p
    if p.height<=.014:
        return flat_room()
    axis=np.clip(a.az,-.944,1.506)
    height=p.height
    depth=.422
    # Only the given support surface and item determine the stage. No
    # scene coordinate is derived by searching the final pose.
    x=p.x;z=p.z
    center=np.array([x,.0,z])+(.5*depth-inset(a))*mv(ry(a.sign*axis),EZ)
    floor=flat_room()
    floor['blocks']+=stand_table(center,height,a.sign*axis,width=.683,depth=depth)
    return floor
def pose_envelopes(a):
    t=a.t;dt=a.dt;u=a.u;q=a.curves;v=a.support;i=a.grasp;p=a.p;z=a.zero
    d=a.d;b=a.back
    down=a.down;floor=a.floor;high=a.pitchUp;far=a.sideStep;side=a.lat
    low=a.low
    one=lambda val:smooth(val,.029*a.hz)
    # Start moving the support chain a little before the arm. Contact
    # is inside the belly of each pulse, never a pause between segments.
    def drive(lag,up,down):
        part=dt-lag
        h=smoother(part,-d*up,.092*d)*(1.-smoother(part,-.024*b,b*down))
        return h
    def adjust(name,x,amplitude=.846):
        qx=q[name]
        ends=qx[0]*(1.-ease(u,-.87,-.04))+qx[-1]*ease(u,.817,2.916)
        return (qx-ends-qx[i]*x)*amplitude
    a.drive=drive;a.adjust=adjust
    chest=drive(.004,1.039,1.012)
    head=drive(-.091,1.059,.94)
    legs=drive(.012,1.107,1.178)
    hips=drive(.104*b,1.098,1.103)
    # Blend the timing from both task sets. Saturate amplitudes at the
    # margins where measured heights need a different support strategy.
    decay=smoother(dt,-1.13*d,-.81*d)*(1.-smoother(dt,.859*b,1.348*b))
    a.motion=decay
    a.chest=chest;a.hips=hips;a.legs=legs
    highGrip=a.face=='side'
    bearing=np.clip(a.az,-.715,1.59)
    h=.726*bearing*chest+.123*side*hips
    if a.low:h+=.217*side*(1.-chest)
    # A measured reach direction selects both torso rotation and
    # attachment. A high shelf raises the near shoulder before extension.
    lr=np.clip(v['lean'][i],.02,1.123)
    dip=np.clip(.73*lr+.18*q['lean'][i]+.141*down+.044*(1.-a.near),.066,1.211)
    dip+=.202*floor-.147*high
    dip=max(.018,dip)
    if a.low:dip=.479+.264*down+.533*floor
    if a.low:dip+=.289*max(0.,.537-a.y)
    shift=np.clip(.5*q['rootX'][i]+.54*v['x'][i],-.078,.088)
    pay=np.clip(.797*a.given['support'],.0,.193)
    aim=np.clip(.413*a.step+.351*pay,.0,.336)
    # Anchor relative to centre of stance and allow the opposite heel
    # to release if the target is far enough to require a committed step.
    ax=np.clip(.062+max(0.,np.sin(a.az))*.057+.04*far,.0,.147)
    direction=a.dir
    horizontal=aim*direction+.024*EX
    horizontal+=shift*EX*.29
    horizontal-=direction*(.063*floor+.031*down)
    if a.step<.02:horizontal=np.clip(horizontal,-.12,.12)
    hover=a.base.root.copy()
    hover[:,[0,2]]-=hover[0,[0,2]]
    elevation=np.clip(.31*q['rootY'][i]+.533*(v['height'][i]-.906),-.128,.017)
    drop=.041*down+.284*floor+.017*far+.016*(1.-a.near)-.014*high
    root=hover.copy()
    lagged=drive(.061*b,1.113,1.143)
    residual=V(adjust('rootX',lagged),adjust('rootY',legs),adjust('rootZ',hips))
    root+=residual*decay[:,None]*.522
    root[:,0]+=horizontal[0]*lagged
    root[:,2]+=horizontal[2]*hips
    root[:,1]+=(elevation-drop)*legs
    if low:
        root[:,1]+=(.579-.901)*(1.-legs)+(.499-np.clip(root[i,1],.332,.795))*legs
    # The shoulder line and trunk have distinct turns. Spin forward on
    # a centre-line target, unwind farther round for a lateral one.
    pred=np.clip(q['twist'][i],-.941,.483)
    twist=(1.-side)*(.464*pred+.287*np.clip(v['turn'][i],-.7,-.109))+.262*side
    twist=np.clip(twist-.142*far+.151*high-.085*highGrip,-.746,.426)
    yaw_goal=twist+az_bias(a.az)
    spin=yaw_goal*chest-h+.531*adjust('twist',chest)*decay
    hip_turn=.62*bearing+.364*twist
    waist=hip_turn*lagged-h+.028*a.active
    roll=np.clip(.48*q['roll'][i]+.264*v['roll'][i]-.155*down+.134*high,-.371,.435)
    side_axis=(.031+.054*far+.13*side+.023*down)*drive(.041*b,1.097,1.07)
    side_axis+=.319*np.clip(adjust('incline',chest),-.177,.193)*decay
    pitch=dip*chest+.493*np.clip(v['lean']-lr*chest,-.21,.202)*decay
    pitch+=.244*adjust('lean',chest)*decay
    if a.low:pitch+=.617*(1.-chest)
    tilt=-.023*legs+.031*side*chest
    shoulders=roll*chest+.257*adjust('roll',chest)*decay
    # The shoulder and trunk start to prepare for a high lift. The
    # movement of the held arm then continues past return-to-neutral.
    if high>.02:
        lead=smoother(dt,-1.238*d,-.422*d)*(1.-smoother(dt,-.27*d,.152*b))
        root+=lead[:,None]*high*(.026*a.dir+.012*EX)
        spin-=.141*high*(1.-.57*side)*lead
        pitch+=.061*high*lead
        shoulders+=.109*high*lead
    if a.stow:
        follow=smoother(dt,.018*b,1.076*b)*(1.-smoother(dt,1.042*b,1.914*b))
        spin+=.218*follow
        waist+=.071*follow
        shoulders-=.043*follow
        root[:,0]+=.021*follow
        root[:,2]-=.013*follow
    if not low and .041<a.y<.777:
        # Between a floor pickup and a waist-height reach, favor a hip
        # hinge. Only the pelvis height that is left after solving
        # fingertip reach, leg length, and stance constraints is kept.
        w=ease(a.y,.041,.246)*(1.-ease(a.y,.394,.777))*(1.-.35*side)*p.hip_hinge
        raise_hip=np.clip(v['height'][i]-root[i,1],.0,.239)
        lean=np.clip(v['lean'][i]*1.245-pitch[i],.042,.413)
        root[:,1]+=legs*w*raise_hip
        root[:,2]-=hips*w*(.043+.041*a.near)
        pitch+=w*lean*chest
        shoulders+=w*chest*np.clip(v['roll'][i]-shoulders[i],-.2,.167)*.41
    a.nominal=SimpleNamespace(root=root,h=h,pitch=pitch,side=side_axis,waist=waist,spin=spin,
       roll=tilt,shoulders=shoulders,hips=hover,amount=horizontal)
def az_bias(az):
    return np.clip(az,-.637,1.84)*.57
def support_feet(a):
    p=a.p;z=a.zero;u=a.u;t=a.t;dt=a.dt;d=a.d;back=a.back;step=a.step
    a.feet=[]
    start=-1.166*d+.015
    stop=-.224*d
    v=lin(dt,start,stop)
    end=lin(dt,.456*back,1.157*back)
    plant=smoother(v)*(1.-smoother(end))
    air=np.sin(PI*v)**2+np.sin(PI*end)**2
    stride=np.clip(a.az,-.528,1.56)
    az=np.clip(.821*a.az,-.414,1.42)
    strength=ease(step,.011,.171)
    # Free the working foot early. The other foot remains planted until
    # the pelvis has crossed it. The delayed lift rotates about the toes.
    right=1.
    for s,b in zip((-1,1),a.base.feet):
        f=b.copy()
        j=leg(s)
        yaw0=b['yaw']
        pitch=b['p'].copy()
        toe=b['toe'].copy()
        pole=b['pole']
        init=b['ank']-a.base.root[0]*[1.,0.,1.]
        h0,offset=rocker(pitch,toe)
        base=init-V(offset*np.sin(yaw0),h0,offset*np.cos(yaw0))
        if s==1:
            delta=mv(ry(az),EZ)*step
            delta+=EX*(.032*strength+.061*a.floor)
            movement=V(.037*air*strength,z,-.015*air*strength)+plant[:,None]*delta
            base+=movement
            h=air*(.029+.026*a.sideStep)*strength
            base[:,1]+=h
            # A grounded heel can roll when reaching low. Do not translate
            # an unloaded leg merely because the hand has changed height.
            pitch+=.198*strength*(np.sin(PI*2.*v)+.82*np.sin(PI*2.*end))*np.clip(air,.0,1.)
            if a.low:pitch+=.014
            toe+=.437*pitch
            yaw0=yaw0+(.711*stride+.126*a.floor)*plant*strength
            pole=pole+(.811*stride+.233*a.floor+.131*a.down)*a.legs
            if a.low:pole+=.251*(1.-a.legs)
        else:
            low_level=.584*float(a.low)
            rise=.277*a.sideStep+.184*ease(step,.274,.463)+.233*a.floor
            pitch+=rise*a.hips+.23*low_level*(1.-a.hips)
            toe+=.27*pitch
            pole=pole-.214*a.floor*a.legs+.251*stride*a.legs
            if a.low:pole-=.282*(1.-a.legs)
        if s>0 and step<.041:
            base[:,0]-=plant*.061*a.floor
        h,offset=rocker(pitch,toe)
        ank=base+V(offset*np.sin(yaw0),h,offset*np.cos(yaw0))
        f.update(j=j,s=s,p=pitch,toe=toe,pole=pole,yaw=yaw0,ank=ank)
        a.feet.append(f)
    a.plant=plant
    if step>.04:
        a.nominal.root[:,0]-=strength*(.054*np.sin(PI*v)**2+.041*np.sin(PI*end)**2)
    # Restore balance gradually on the same foot during withdrawal.
    a.leg_return=.5*back
def hip_and_chest(a,change=None):
    p=a.p;bp=a.nominal;t=a.t
    body=bp.root.copy()
    pitch=bp.pitch.copy()
    tilt=bp.side.copy()
    roll=bp.shoulders.copy()
    twist=bp.spin.copy()
    if change is not None:
        body+=change['root'];pitch+=change['pitch'];tilt+=change['tilt']
        roll+=change['shoulders'];twist+=change['spin']
    level=limit(.737*pitch-.034,-.062,1.094,.025)
    pose=spine(bp.h,pitch,level,bp.waist,twist,bp.roll,roll,tilt)
    active=smoother(a.dt,-1.337*a.d,-.811*a.d)*(1.-smoother(a.u,1.026,1.977))
    if a.stow:
        active=np.maximum(active,smoother(a.dt,.0,.469*a.back)*(1.-smoother(a.dt,.982*a.back,1.964*a.back)))
    if a.low:active=active*0.+1.
    for j in (1,2,3,6,32):
        h=a.pre[j]
        a.r[j]=combine_rot(h,pose[j],active)
    # Clavicular elevation and protraction are shared by the back and arm.
    lift=(.124*a.pitchUp-.048*a.down+.082*(1.-a.near))*a.chest
    pro=(.125+.139*(1.-a.near))*(1.-.476*a.lat)*a.chest
    a.r[32]=a.r[32]@xyz(t*.0,-pro,lift)
    a.r[6]=a.r[6]@xyz(t*.0,-.038*a.chest,-.027*a.chest)
    debt=legs_from_anchors(body,a.r,a.feet,a.hz,min_angle=.184,soft=.085)
    a.root=body;a.pay=debt;a.heading=bp.h+twist;a.pitch=pitch;a.body=active
def attention(a,focus,on,off,weight=.853):
    # Eyes lead through head and neck. Bone 5 carries the head; no change
    # to expressions or to the independent face controls is required.
    t=a.t;r=a.r;p=a.p
    # Aim from the approximate eye line. Fade out azimuth as the
    # target passes directly under the chin to avoid a sudden yaw.
    neckpoint=estimate(a.root,r,4)
    d=focus-neckpoint
    d[:,1]-=.067
    az=np.arctan2(d[:,0],d[:,2])
    tilt=limit(np.arctan2(-d[:,1],np.maximum(.022,length(flat(d))-.048)),-.611,1.438,.046)
    angle=limit(az,-1.626,1.758,.049)
    angle*=.32+.68*ease(length(flat(d)),.064,.272)
    gaze=smoother(t,on-.234,on+.167)*(1.-smoother(t,off,off+.489))
    if a.low:gaze=.46+.54*gaze
    natural=mv(a.pre[5],EZ)
    face=mix(yaw(natural),angle,gaze*weight)
    neck=mix(np.arcsin(-natural[:,1]),tilt,gaze*.972)
    # Do not force the neck in isolation near the floor.
    trunk=mv(r[3],EZ)
    forward=limit(yaw(trunk),-1.87,1.86,.062)
    rib=np.arcsin(np.clip(-trunk[:,1],-1.,1.))
    face=forward+limit(wrap(face-forward),-1.064,1.064,.067)
    neck=rib+limit(wrap(neck-rib),-.678,.693,.052)
    shoulder=np.arcsin(np.clip(mv(r[3],EX)[:,1],-1.,1.))
    life=.0062*p.life*np.sin(4.37*t+.51*p.seed)
    gaze5=ry(face+life)@xyz(neck,-life,shoulder*.251+.012*a.chest)
    gaze4=ry(mix(forward,face,.534))@xyz(mix(rib,neck,.548),.0,shoulder*.41)
    m=np.maximum(a.body,gaze)
    for k,q in ((4,gaze4),(5,gaze5)):
        r[k]=soften(combine_rot(a.pre[k],q,m),a.hz*.052)
    a.eyeWeight=gaze
def stance_a(p):
    a=pick_layout(p);pick_clock(a);pose_envelopes(a);support_feet(a);hip_and_chest(a)
    return a
def neutral_contact(a):
    # The hand approaches from the working arm's side. Let the elbow
    # choose part of the tangent, especially for an object close to the hip.
    p=a.p
    cool=float(a.face=='over')
    orient=np.clip(.792*a.az-.532-.226*a.near,-1.248,1.127)
    tilt=np.clip((a.y-.878)*.941,-.562,.435)
    return orient,tilt
def prepare_hold(a,shoulder,object_position,guide,facing,slope):
    """Resolve compatible palm, arm and wrist directions. A round object
    is free to tip. A cylindrical object prefers a near vertical axis."""
    z=np.zeros(len(shoulder));h=facing+z;angle0=slope+z
    def build():
        if a.kind=='vessel':
            inward=mv(ry(h),-EX)
            grip,rotation=orient_grip(1,'vessel',a.radius,angle0,EY,inward)
        else:
            grip=shape_at(1,'fruit',a.radius,z)
            swing=ry(h)@xyz(-angle0,z,z)
            roll=-.062 if a.face=='over'else 1.186
            inward=mv(swing,V(z-np.sin(roll),z-np.cos(roll),z))
            rotation=hand_orientation(1,mv(swing,EZ),inward)
        tip=object_position-mv(rotation,grip.origin)
        up,fore,elbow,pos=aim_joint(shoulder,tip,guide,1,straight=.196,fold=2.352,fade=.014)
        return grip,rotation,tip,up,fore
    # Orient in the forearm's hemisphere, avoiding discontinuities when
    # a near-vertical arm has an ill-defined horizontal bearing.
    for i in range(4):
        grip,orientation,tip,high,low=build()
        delta=np.clip(wrap(yaw(low)-h),-.664,.664)
        mag=ease(length(flat(low)),.117,.634)
        h=h+.587*delta*mag+.083*(facing-h)
        slope=np.arcsin(np.clip(low[:,1],-.978,.977))
        if a.kind=='vessel':slope=np.clip(.924*slope,-.707,.431)
        elif a.face=='over':slope=np.clip(slope-.197,-1.317,.378)
        angle0=mix(angle0,slope,.607)
    grip,orientation,tip,high,low=build()
    return SimpleNamespace(shape=grip,hand=orientation,high=high,fore=low,dest=tip,heading=h,slope=angle0)
def elbow_guide(a,t):
    # The pole points away from the body even when the hand crosses the
    # chest. Let it sink during a fast reach and lead on the return.
    u=t-a.c;active=smoother(u,-.587*a.d,.0)*(1.-smoother(u,.073*a.back,.76*a.back))
    phi=a.az*.418*active
    outer=.382+.239*a.down+.087*a.lat
    down=.441-.338*a.down+.198*a.pitchUp
    back=.61+.034*a.near+.137*a.down
    trial=unit(V(outer+.086*active,-down*active-.268,-back+.312*active))
    empirical=np.column_stack([a.curves['upper'+k]for k in ['Side','Up','Reach']])
    obj=unit(mv(ry(phi),trial)+.226*empirical)
    # Anticipate the height of the lip with the whole elbow plane.
    # The limb can reach from above rather than clipping the shelf.
    scale=smoother(u,-.68*a.d,-.136*a.d)*(1.-smoother(u,.126*a.back,.64*a.back))
    clearance=ease(a.p.height,1.055,1.379)
    maxlift=.837+.188*a.near
    if a.face=='over':maxlift*=.682
    obj=unit(obj+mv(ry(a.az),np.array([.237,.98,.012]))*maxlift*clearance*scale[:,None])
    relaxed=1.-smoother(u,-.854*a.d,-.162*a.d) if a.placing else smoother(u,.187*a.back,.926*a.back)
    tucked=unit(V(.259+u*.0,-.815+u*.0,-.435+u*.0))
    if not a.stow:obj=unit(combine(obj,tucked,.871*relaxed))
    # In the open section, keep the elbow low and only swing out as
    # the fingers approach the outside of the item. Mirror on release.
    r=u/a.back if a.placing else -u/a.d
    gate=ease(r,.087,.561)*(1.-ease(r,.823,1.197))
    ref=unit(V(.173+u*.0,-.801+u*.0,-.521+u*.0))
    obj=unit(combine(obj,ref,.672*gate*ease(a.y,.52,1.139)))
    return obj
def reach_solve(a):
    # Change the approach, not the wrist, if a plausible bend cannot
    # cover the remaining distance. No root warp is used in walking mode.
    p=a.p;dt=a.dt;d=a.d;bk=a.back;i=a.grasp
    h,q=neutral_contact(a)
    z=a.zero
    correction=dict(root=V(z,z,z),pitch=z.copy(),tilt=z.copy(),spin=z.copy(),shoulders=z.copy())
    hold=smoother(dt,-.874*d,-.144*d)*(1.-smoother(dt,.024*bk,.837*bk))
    a.clear=[]
    for turn in range(6):
        shoulder=estimate(a.root,a.r,33)[i:i+1]
        guide=elbow_guide(a,a.t)[i:i+1]
        ref=prepare_hold(a,shoulder,a.goal,guide,h,q)
        arm=ref.dest[0]-shoulder[0]
        span=length(arm)
        relaxed=np.clip(a.given['arm'],.38,1.523)
        cap=np.sqrt(length(L[34])**2+length(L[35])**2+2.*length(L[34])*length(L[35])*np.cos(.293+.327*relaxed))
        # Matching a small object elsewhere must not bring the body so
        # close that a distant reach becomes a folded elbow. Use a soft
        # arm-length band. Deep squat constraints still take precedence.
        lower=.206+.167*ease(a.reach,.393,.61)+.016*ease(a.phi,.51,.643)
        lower-=.079*a.down
        target=np.clip(span,min(cap-.004,lower),cap)
        need=span-target
        a.clear.append(need)
        if abs(need)<.0016:break
        v=unit(arm)
        horiz=V(v[0],.0,v[2])
        fwd=mv(ry(a.nominal.h[i]),EZ)
        right=mv(ry(a.nominal.h[i]),EX)
        # A low object asks the pelvis to sink. High targets instead use
        # elevation of the clavicle and the chest above the support foot.
        rise=.816 if v[1]<0. else .311
        if need<0.:rise*=.219
        correction['root']+=hold[:,None]*(.79*horiz+rise*v[1]*EY)*need
        correction['root'][:,0]=limit(correction['root'][:,0],-.182,.156,.016)
        correction['root'][:,2]=limit(correction['root'][:,2],-.142,.217,.016)
        correction['root'][:,1]=limit(correction['root'][:,1],-.392,.063,.004)
        armPitch=dot(v,fwd)*np.cos(a.pitch[i])-v[1]*np.sin(a.pitch[i])
        correction['pitch']+=hold*need*armPitch*.927
        correction['tilt']+=hold*need*dot(v,right)*.871
        correction['shoulders']+=hold*need*v[1]*.662
        correction['spin']-=hold*need*dot(v,fwd)*.885
        for key,level in [('pitch',.331),('tilt',.19),('spin',.21),('shoulders',.167)]:
            correction[key]=np.clip(correction[key],-level,level)
        hip_and_chest(a,correction)
    a.adjustment=correction
    a.target=ref;a.guide=elbow_guide(a,a.t)
    return a
def pickup_prep(p):
    a=stance_a(p)
    return reach_solve(a)
def free_hand(a,side=-1):
    # The other arm moves relative to the chest. Preserve the nonperiodic
    # free swing at both ends instead of returning to a default pose.
    s=side;z=a.zero;r=a.r;hz=a.hz
    q=a.curves;v=a.support;d=a.dt
    j=wrist(s)-2
    uw=unit(mv(a.pre[j],L[j+1]));fw=unit(mv(a.pre[j+1],L[j+2]))
    def field(prefix):
        return np.column_stack([q[prefix+k] for k in 'XYZ'])
    energy=.691-.317*a.down
    weight=a.motion
    after=smoother(d,.037,.417*a.back)*(1.-smoother(d,.62*a.back,1.279*a.back))
    before=smoother(d,-.918*a.d,-.089)*(1.-smoother(d,.014,.464*a.back))
    counter=.216*after-.075*before
    height=a.down*before
    left=uw+energy*weight[:,None]*field('free')
    lower=fw+energy*weight[:,None]*field('fore')
    away=.117*before+.135*height+.123*a.floor*a.legs
    left=left+V(s*away,z,.522*counter+.278*(v['free']*weight))
    lower=lower+V(s*.682*away,.193*height,counter+.132*height)
    if a.low:
        left+=V(-.28+z,z,.18+z)
        lower+=V(-.056+z,.53+z,z+.432)
    upper=unit(left)
    elbow=unit(lower)
    nd=unit(upper+elbow)
    follow=a.body
    if a.stow:
        offset=V(-.02*after,-.143*after,.232*after)
        elbow=unit(elbow+offset);upper=unit(upper+.391*offset)
    for b,y,phase in [(j,upper,.035),(j+1,elbow,.071)]:
        delayed=unit(np.column_stack([np.interp(a.t-phase,a.t,v)for v in y.T]))
        r[b]=soften(align(mv(a.pre[b],L[b+1]),delayed)@a.pre[b],.046*hz)
    r[j+2]=r[j+1]@tr(a.pre[j+1])@a.pre[j+2]
    if a.down>.021 or a.lat>.192 or a.low:
        pass_thigh(a,s,np.maximum(a.body,.82*a.low))
    for b in range(j+3,j+18):r[b]=r[par[b]]@tr(a.pre[par[b]])@a.pre[b]
def actual_curve(a):
    p=a.p;dt=a.dt;t=a.t;z=a.zero;hz=a.hz
    goal=a.goal;d=a.d;bk=a.back;u=a.u;i=a.grasp
    q=a.curves
    body=a.root
    # Hand rests below the belt. The held hand stays slightly ahead of
    # the trunk. During a deep reach the idle arm needs a bent elbow.
    loose=estimate(body,a.r,35)+mv(a.r[35],a.target.shape.origin[0])
    sh=estimate(body,a.r,33)
    neutral=sh+V(z+.132,z-.417,z+.069)
    if a.low:loose=sh+V(z+.102,z-.211,z+.234)
    relaxed=combine(loose,neutral,z+.245)
    carry=body+V(z+.184-.026*a.near,.162+.067*a.pitchUp+.026*a.hips,z+.291+.025*a.lat)
    carry+=V(.011*np.sin(t*3.655+.49)*p.life,.008*np.sin(t*4.25+.75)*p.life,.009*np.cos(t*3.479+.859)*p.life)
    if p.height>.014:
        clearance=p.height+a.offset+.055-.907
        rise=inset(a)+a.radius+.041+dot(carry-goal,mv(ry(np.clip(a.az,-.944,1.506)),EZ))
        excess=ease(rise,-.021,.065)*(1.-ease(clearance,.179,.337))
        carry[:,1]+=excess*limit(clearance-(carry[:,1]-.907),0.,.133,.005)
    if a.low:carry=body+V(z+.237,z+.178,z+.357)
    normal=mv(ry(np.clip(a.az,-.944,1.506)),EZ)
    # A cup draws in toward the ribs as it clears the shelf. Without
    # this adjustment a high shelf can pin it at the original height.
    if p.height>.014:
        press=dot(carry-goal,normal)+inset(a)+a.radius+.039
        tight=ease(goal[1]-carry[:,1],-.084,.049)
        carry-=normal[None,:]*(tight*limit(press,.0,.204,.01))[:,None]
    # Gather, then release in one sweep. The faster near-hand motion
    # comes directly from the measured progression through an approach.
    u0=lin(dt,-.982*d,.0)
    curve=limit((q['progress']-q['progress'][0])/max(.308,q['progress'][i]-q['progress'][0]),.0,1.,.028)
    computed=ease(u0,.0,.996)
    guided=mix(computed,curve,smoother(u0,.085,.328)*(1.-smoother(u0,.711,.997))*.53)
    if a.placing:
        hint=limit(a.support['wrist'],.0,1.,.018)
        guided=mix(computed,hint,.45*smoother(u0,.177,.422)*(1.-smoother(u0,.73,.988)))
    u1=lin(dt,.0,bk)
    unload=1.-(1.-u1)**1.361
    withdraw=ease(unload,.0,.871)
    if a.stow:withdraw=ease(u1,.0,.989)
    if a.placing:withdraw=ease(u1,.038,.967)
    advance=1.-withdraw
    engage=np.where(dt<0.,guided,advance)
    archIn=np.sin(PI*guided)**2
    archOut=np.sin(PI*withdraw)**2
    # A table blocks the swept path below its top. Lift before the
    # leading edge, leaving clearance for the longest finger.
    held=carry if not a.stow else body+V(.25+z,.157+z,.243+z)
    rest=relaxed if not a.placing else carry
    end=relaxed if a.placing else held
    base=np.where((dt<.0)[:,None],rest,end)
    track=combine(base,np.broadcast_to(goal,body.shape),engage)
    if p.height>.014:
        # Rise on the near side of the table and leave that edge before
        # lowering the object to its carrying height. The entry and
        # recovery use different horizontal and vertical progress.
        y1=ease(dt,-1.134*d,-.28*d)
        y2=1.-ease(dt,.315*bk,1.114*bk)
        factor=np.where(dt<0.,y1,y2)
        need=ease(goal[1]-base[:,1],.058,.341)
        partial=mix(base[:,1],z+goal[1],factor)
        track[:,1]=mix(track[:,1],partial,.837*need)
        delay=mix(guided,ease(u0,.376,.994),need*.685)
        ahead=mix(advance,1.-ease(u1,.026,.58),need*.881)
        track+=normal[None,:]*(dot(goal-base,normal)*(np.where(dt<0.,delay,ahead)-engage))[:,None]
    close=a.near;side=a.lat;down=a.down;f=a.floor
    perpendicular=mv(ry(.628*a.az),EX)
    handArc=np.clip(q['deviation'],-.087,.113)
    armOff=(.063*close+.036-.066*side+.519*handArc)*archIn
    armOff+=(.073+.032*a.placing+.059*a.stow)*archOut
    track+=armOff[:,None]*perpendicular
    track[:,1]+=np.clip(q['arc'],.0,.091)*archIn*.57
    track[:,1]+=(.071+.133*max(0.,goal[1]-1.)-.059*f)*archIn
    track[:,1]+=(.086+.074*a.placing+.078*a.stow-.033*f)*archOut
    # The forearm recovers in front of the torso before sweeping
    # toward the belt. Keep that corner curved and leave the table early.
    if a.stow:
        # A reachable mid-level guide is sufficient for the end of contact.
        # Behind the ribs the item is carried by the learned arm motion.
        track[:,1]+=.046*archOut
        track[:,0]-=.113*archOut
        track[:,2]+=.12*side*archOut
        above=ease(p.height,.321,.741)
        up=ease(u1,.026,.327)*(1.-ease(u1,.352,.694))
        track+=above*up[:,None]*(.036*EY-.032*normal)
    if p.height>.014:
        direction=mv(ry(np.clip(a.az,-.944,1.506)),EZ)
        depth=dot(track-goal,direction)
        sideGap=np.abs(dot(track-goal,mv(ry(np.clip(a.az,-.944,1.506)),EX)))
        high=ease(depth,-inset(a)-.136,-inset(a)-.047)*(1.-ease(sideGap,.311,.441))
        high*=np.where(dt<.0,ease(u0,.088,.61),1.-ease(u1,.446,.978))
        extra=.044+.027*(a.face=='side')
        edge=p.height+a.offset
        bottom=edge+extra*ease(abs(dt),0.,.221)
        recess=bottom-track[:,1]
        # A centred hand directly above the object must still meet it.
        track[:,1]+=np.maximum(0.,recess)*high
    # The two paths meet with shared tangents. Do not ease to a pose,
    # wait, then restart. Apply position correction over a broad window.
    width=hz*(.047 if a.stow else .038)
    target=smooth(track,width)
    wt=np.exp(-(dt/(.131+.051*a.floor))**2)
    target+=wt[:,None]*(goal-target[i])
    if a.kind=='vessel':
        # Accommodate the open little finger before closing the grip.
        # Both lifting and withdrawing the empty hand after placement
        # should follow the cup's outside on their way to the handle.
        phase=np.clip(dt/bk if a.placing else -dt/d,.0,1.)
        corridor=ease(phase,.0,.242)*(1.-ease(phase,.287,.639))
        sweep=(.012+.017*ease(a.height,.11,.19))*a.radius/.034
        target+=corridor[:,None]*sweep*mv(ry(a.target.heading[0]),EX)
    a.path=target;a.engage=engage;a.hold=held;a.ret=withdraw;a.progress=guided
    a.restPoint=rest
def stow_chain(a):
    """The item follows the hand during stow. It has no fixed waist
    constraint. Use a time field for the upper arm and forearm instead
    of dragging a fixed wrist back through a near-singular IK pose."""
    p=a.p;t=a.t;bk=a.back;dt=a.dt;z=a.zero;hz=a.hz
    u=dt/(bk*(.771+.057*a.near))
    q=pick_curves(u,*a.query)
    ab=ease(u,.34,1.324)
    relax=smoother(u,1.278,2.665)
    lift=ease(u,.233,1.49)
    high=unit(V(q['upperSide']*.734,q['upperUp'],q['upperReach']))
    low=unit(V(q['foreSide'],q['foreUp'],q['foreReach']))
    # Keep a small corridor between the object, hip and outer thigh.
    # The elbow sweeps out before the forearm drops to the belt.
    path=unit(V(.371+.057*ab,-.792+.129*lift,.449-1.225*lift))
    elbow=unit(V(-.086-.046*ab,.363-1.156*ab,.856-.577*ab))
    up=unit(.363*high+.761*path)
    fore=unit(.413*low+.822*elbow)
    up=unit(up+V(z+.037,z-.048,z+.159*a.floor))
    fore=unit(fore+V(.133*a.floor+z,z,z+.201*a.floor))
    prior=a.r
    u0=unit(mv(prior[33],L[34]));v0=unit(mv(prior[34],L[35]))
    u1=unit(mv(a.pre[33],L[34]));v1=unit(mv(a.pre[34],L[35]))
    if a.low:
        # A crouching unladen hand rests ahead of the knee. Restore
        # that ready elbow instead of the straight standing arm.
        u1=unit(.83*u0[0]+.17*u1+V(z+.117,z,z+.056))
        v1=unit(.83*v0[0]+.17*v1+V(z+.064,z+.138,z+.113))
    # Resolve diminishing influence in direction space, before pronation.
    toward=ease(a.p.height,.47,1.02)
    b=smoother(u,.046+.031*toward,.853+.032*toward)
    edge=smoother(u,.122+.024*toward,.881+.044*toward)
    up=unit(combine(combine(u0,up,b),u1,relax))
    fore=unit(combine(combine(v0,fore,edge),v1,smoother(u,1.432,2.896)))
    def rot(fr,bone,dest):
        tar=align(mv(fr,L[bone+1]),dest)@fr
        return soften(tar,hz*.032)
    for k,y in ((33,up),(34,fore)):
        act=rot(a.pre[k],k,y)
        phase=smoother(u,.183,1.054)
        earlier=align(mv(prior[k],L[k+1]),y)@prior[k]
        r=combine_rot(earlier,act,phase)
        prior[k]=soften(r,hz*.019)
    old=tr(a.pre[34])@a.pre[35]
    rel=tr(a.savedFore)@a.savedHand
    joint=combine_rot(rel,old,smoother(u,.193,1.152))
    axis=unit(mv(prior[34],L[35]))
    prior[35]=wrist_cap(1,axis,prior[34]@soften(joint,hz*.043),.386,.417,.211)
    a.contact.point=holding_point(prior,a.root,1,a.profile)
    a.contact.delta=length(a.path-a.contact.point)
    a.contact.axis=mv(prior[35],a.profile.axis)
def retime_open_arm(a,release=False):
    """Spend more of an unladen sweep on difficult shoulder/elbow
    arcs. Contact, first/last posture, trunk timing and held motion stay
    on the authored clock. Re-time the full arm together to avoid flipping
    the wrist or changing the elbow angle via independent filtering."""
    dt=a.dt;r=a.r;hz=a.hz
    front=not release
    dt0,dt1=(-1.281*a.d,-.062) if front else (.085,1.296*a.back)
    k=33
    offset=np.clip(np.flatnonzero((dt>=dt0)&(dt<=dt1)),0,len(dt)-1)
    if len(offset)<9:return
    i=offset[0];j=offset[-1]+1
    pose=np.stack([r[b][i:j] for b in (k,k+1,k+2)],axis=1)
    rel=tr(pose[:,0])@pose[:,1]
    event=length(rotvec(tr(rel[:-1])@rel[1:]))
    swing=length(rotvec(tr(pose[:-1,1])@pose[1:,1]))
    over=length(rotvec(tr(pose[:-1,0])@pose[1:,0]))
    arc=np.sqrt((.61*event)**2+(.79*swing)**2+(.54*over)**2)
    vel=smooth(arc*hz,.04*hz)
    # Preserve stillness on both sides. Integrate local excess speed
    # into the inverse time map, with no reversal and finite derivative.
    fraction=ease(np.quantile(vel,.94),4.443,9.67)
    if fraction<.006:return
    excess=np.logaddexp(.0,(vel-3.7)/1.2)*1.2
    cost=1.+(.167+.084*fraction)*excess
    cumulative=np.r_[.0,np.cumsum(cost)]
    grid=np.arange(j-i,dtype=float)
    source=np.interp(grid/grid[-1]*cumulative[-1],cumulative,grid)
    phase=grid/grid[-1]
    envelope=ease(phase,.0,.137)*(1.-ease(phase,.839,1.))
    change=smooth((source-grid)*envelope,.029*hz)*(.327+.514*fraction)
    new=grid+change*envelope
    assert np.all(np.diff(new)>.02)
    a.timeAdjustment=change/hz
    lo=np.minimum(np.floor(new).astype(int),len(grid)-2)
    interp=new-lo
    rot=blend(pose[lo],pose[lo+1],interp[:,None])
    for n,b in enumerate([k,k+1,k+2]):r[b][i:j]=rot[:,n]
def action_hand(a):
    p=a.p;t=a.t;dt=a.dt;q=a.curves;i=a.grasp
    hz=p.hz;d=a.d;b=a.back;z=a.zero
    ready=smoother(dt,-.874*d,-.176*d)
    leave=smoother(dt,.078*b,.951*b)
    arrive=smoother(dt,-.911*d,-.01*d)
    # Gripping direction holds while the object moves. The palm rotates
    # more freely after it has opened to release a placed object.
    close=a.target.heading[0]
    angle0=a.target.slope[0]
    path=a.path
    deflect=-.243-.227*a.near
    z1=-.391 if a.placing else deflect
    tx=mix(z+z1,z+close,arrive)
    tx=mix(tx,(-.363 if a.stow else -.453)+z,leave)
    start=mix(z+(.214 if a.placing else -.163),z+angle0,ready)
    tilt=mix(start,z+(-.244 if a.placing else .222),leave)
    if a.kind=='vessel':
        profile,hand=orient_grip(1,'vessel',a.radius,tilt,EY,mv(ry(tx),-EX))
    else:
        profile=shape_at(1,'fruit',a.radius,z)
        roll=(.063 if a.face=='over' else 1.137)+z
        roll+=(1.18 if a.placing else .774)*(1.-ready)
        roll+=leave*(1.082 if a.stow else .662)
        turn=ry(tx)@xyz(-tilt,z,z)
        hand=hand_orientation(1,mv(turn,EZ),mv(turn,V(-np.sin(roll),-np.cos(roll),z)))
    heightEase=ease(p.height,.947,1.248)
    irise=smoother(dt,-(1.189+.196*heightEase)*d,-(.406+.144*heightEase)*d)
    if a.placing:irise=z+1.
    if a.stow:ifall=1.-smoother(dt,1.157*b,2.126*b)
    elif a.placing:ifall=1.-smoother(dt,(.359+.169*heightEase)*b,(1.222+.132*heightEase)*b)
    else:ifall=z+1.
    use=irise*ifall
    if a.low:use=np.maximum(use,.762)
    result=bend_pose(a.r,a.root,1,path,hand,a.guide,profile,use,hz,bend=.211,soft=.026+.01*heightEase)
    opening=smoother(dt,-.772*d,-.206*d)
    early=np.clip(a.given['opened'],-.187,-.105)
    switch=np.clip(a.given['fold'],-.016,.053)
    if a.placing:
        grip=1.-ease(dt,-.041/a.rate,.136/a.rate)
        flex=1.-smoother(dt,.253*b,.88*b)
    else:
        grip=ease(dt,early*.677/a.rate,(switch+.066)/a.rate)
        if a.stow:grip*=1.-smoother(dt,1.108*b,1.627*b)
        flex=opening*ifall
    a.contact=result;a.profile=profile;a.grip=grip;a.influence=use
    if a.stow:
        a.savedFore=a.r[34];a.savedHand=a.r[35]
        stow_chain(a)
    retime_open_arm(a,release=a.placing)
    a.contact.point=holding_point(a.r,a.root,1,a.profile)
    a.contact.delta=length(a.path-a.contact.point)
    a.contact.axis=mv(a.r[35],a.profile.axis)
    shape_transition(a.r,1,profile,a.pre,flex,grip)
def attention_pick(a):
    t=a.t;dt=a.dt;c=a.c
    focus=np.broadcast_to(a.goal,a.root.shape).copy()
    dwell=.379
    if not a.placing:
        # Follow the initial lift. Look forward when stowing, not at an
        # increasingly occluded point behind the body.
        angle=smoother(dt,.016,.456)
        focus=combine(focus,a.path,angle*(1.-.54*a.stow))
        dwell=.272-.145*a.lat if a.stow else .897
    attention(a,focus,a.on-.024-.119*a.pitchUp,c+dwell,.927)
def object_track(a):
    t=a.t;dt=a.dt;i=a.grasp
    # A small remaining discrepancy at handover is shared over a short
    # instant. During transport the item follows the hand's rigid frame.
    carry=smoother(dt,-.029,.089)if not a.placing else 1.-smoother(dt,-.085,.015)
    ref=a.contact.point
    center=combine(np.broadcast_to(a.goal,ref.shape),ref,carry)
    center[:,1]=np.maximum(a.offset*.971,center[:,1])
    if a.kind=='vessel':
        tilt=align(EY,a.contact.axis)
        rotation=expv(limit(carry,.0,1.,.003)[:,None]*rotvec(tilt)*.417)
    else:
        turn=a.r[35]@a.r[35][i].T
        rotation=combine_rot(np.broadcast_to(ID,turn.shape),turn,carry)
    if a.sign<0:
        x=np.diag([-1.,1.,1.]);center=mv(x,center);rotation=x@rotation@x
    a.itemCenter=center;a.itemRotation=rotation
    gone=a.c+1.047*a.back if a.stow else None
    a.gone=gone
    scene=stage_pick(a)
    scene['objects']=[object_motion('拾取物',t,center,rotation,stand_object(a.p.item,a.radius,a.height),gone=gone)]
    a.scene=scene
def acquire(cfg,debug=False):
    p=Acquire(**cfg)if isinstance(cfg,dict)else cfg
    a=pickup_prep(p)
    free_hand(a)
    actual_curve(a)
    action_hand(a)
    guard_leg(a)
    if a.low and a.stow:
        saved=a.r[35]
        alpha=smoother(a.dt,.548*a.back,1.145*a.back)
        pass_thigh(a,1,alpha)
        for j in range(36,51):a.r[j]=a.r[35]@tr(saved)@a.r[j]
        a.contact.point=holding_point(a.r,a.root,1,a.profile)
        a.contact.delta=length(a.path-a.contact.point)
        a.contact.axis=mv(a.r[35],a.profile.axis)
    attention_pick(a)
    object_track(a)
    x=fixq(from_world(a.root,a.r))
    if a.sign<0:x=mirror(x)
    assert np.isfinite(x).all()
    return (x,a)if debug else x
