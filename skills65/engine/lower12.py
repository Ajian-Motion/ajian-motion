"""Changing support. Hip height, torso and hands are solved on the same
clock. A held knee or two feet remain stable while the upper body can move."""
from lower_field12 import *
from rest12 import Idle,standing
from low_hold12 import sway_low
from reach12 import *
from kin12 import ground,sole_area,lin
@dataclass
class Lower:
    mode:str='knee'
    sequence:str='both'
    level:float=.395
    width:float=.239
    stagger:float=.042
    step:float=.534
    shoulder:float=1.
    tempo:float=1.
    pause:float=1.18
    before:float=.82
    after:float=1.029
    hands:str='brace'
    lead_right:bool=False
    gaze:float=.0
    look_down:float=.69
    gaze_at:str='early'
    low_life:float=.0
    life:float=.9
    seed:int=667
    hz:int=60
    def closed(self):
        assert self.mode in ('knee','squat') and self.sequence in ('both','down','up')
        if self.mode=='knee':
            assert .324<=self.level<=.446 and .416<=self.step<=.66
        else:assert .288<=self.level<=.696
        assert .155<=self.width<=.417 and abs(self.stagger)<=.139
        assert .422<=self.before<=12. and .443<=self.after<=12. and .16<=self.pause<=16.
        assert .685<=self.tempo<=1.494 and .0<=self.life<=1.34 and .718<=self.shoulder<=1.185
        assert self.hands in ('brace','free','ahead') and abs(self.gaze)<=66. and 0<=self.look_down<=1.3
        assert self.gaze_at in ('early','hold') and 0.<=self.low_life<=1.46
        assert 30<=self.hz<=120
        return self
def blend(x,y,a):
    q=np.asarray(a)
    while q.ndim<np.ndim(y):q=q[...,None]
    return (1.-q)*x+q*y
def soft_shape(raw,grid,up,hz):
    # Absolute height comes from the command and contact geometry. Preserve
    # the monotonic component of measured acceleration, not end-point drift.
    u=(1.-raw if up else raw).copy()
    left=grid<=.025;right=grid>=.982
    v=(u-np.mean(u[left]))/np.clip(np.mean(u[right])-np.mean(u[left]),.54,1.23)
    m=np.maximum.accumulate(np.clip(v,.0,1.))
    b=np.minimum.accumulate(np.clip(v,.0,1.)[::-1])[::-1]
    a=smooth(.612*m+.388*b,hz*.042)
    a=blend(smoother(grid,.018,.984),a,.837)
    a=a*smoother(grid,.002,.213)
    return blend(a,np.ones_like(a),smoother(grid,.79,1.))
def lower_time(p):
    p=p.closed();hz=p.hz;kind=p.mode
    knee=kind=='knee'
    effort=ease(.908-p.level,.195,.613)
    rng=np.random.default_rng(p.seed+299)
    style=np.tanh(rng.normal(size=5))*.247*p.life
    down_span=(.604 if knee else .399+.209*effort)/p.tempo
    up_span=(.537 if knee else .366+.168*effort)/p.tempo
    spans=np.array([down_span,up_span])*2.064
    act=p.sequence
    start=p.before
    # Separate clocks meet in a low hold. Entry and ascent are not time reversals.
    stop=start+spans[0]
    rise=stop+p.pause
    top=rise+spans[1]
    if act=='up':
        rise=start;top=rise+spans[1];start,stop=-2.*spans[0],-spans[0]
    if act=='down':
        rise=stop+p.after+spans[1];top=rise+spans[1]
    length=(top if act!='down'else stop)+p.after
    t=np.arange(round(length*hz)+1)/hz
    u=lin(t,start,stop);v=lin(t,rise,top)
    # During a one-way motion, include a plateau in the unused direction
    # when fitting endpoints to keep the support anchored.
    target=1. if p.hands=='ahead'else .0
    fall=lower_query(kind,False,p.level,down_span,u,target,latent=style)
    lift=lower_query(kind,True,p.level,up_span,v,target,latent=style)
    lower=soft_shape(fall['progress'],u,False,hz)if act!='up'else np.ones_like(t)
    higher=soft_shape(lift['progress'],v,True,hz)if act!='down'else np.zeros_like(t)
    y=lower*(1.-higher)
    conn=smoother(t,stop-.22*spans[0],rise+.152*spans[1])
    context={k:blend(fall[k],lift[k],conn)for k in LOW_FIELDS}
    a=SimpleNamespace(p=p,hz=hz,t=t,u=u,v=v,lower=lower,higher=higher,load=y,spans=spans,mode=act,effort=effort,knee=knee,
          start=start,stop=stop,rise=rise,top=top,features=context,rng=rng,scene=None)
    a.events=[]
    if act!='up':a.events+=[['下沉',start],['低位',stop]]
    if act!='down':a.events+=[['起身',rise],['站稳',top]]
    return a
def base_lower(a):
    p=a.p;t=a.t;hz=a.hz
    # Natural idle is measured only up to a 32 cm base. Re-solve both
    # feet at the requested width after querying the nearest idle signal.
    x,rest=standing(Idle(seconds=t[-1],stance=min(p.width,.32),stagger=p.stagger,seed=p.seed,life=p.life,hz=hz,
                         support=.018 if a.knee else .0,arm=p.shoulder),True)
    a.rest=rest;a.quiet=x
    a.link=fk(x)[1]
    a.r={k:z.copy()for k,z in a.link.items()}
    a.zero=np.zeros_like(t)
    a.foot0=[f['ank'][0].copy()for f in rest.feet]
    for s,z in zip((-1,1),a.foot0):z[0]=.5*p.width*s
    a.weight=smoother(a.u,.018,.482)*(1.-smoother(a.v,.593,.98))
    wave=p.life*p.low_life*smoother(a.u,.326,.953)*(1.-smoother(a.v,.146,.659))
    a.breathe=sway_low(t,p.seed,p.life)*wave[:,None]if p.low_life>0 else np.zeros((len(t),21))
    a.time_shift=lambda x,d:np.interp(t-d,t,x)
def trunk_lower(a):
    t=a.t;p=a.p;f=a.features;hz=a.hz;u=a.u;v=a.v
    effort=a.effort;h=a.zero;y=a.load;pose=a.weight
    turning=p.gaze*(-1. if p.lead_right else 1.)*RAD
    eyes=smoother(t,a.start-.25,a.start+.319)*(1.-smoother(v,.334,.809))
    if p.gaze_at=='hold':
        headat=max(0.,a.stop-.03)
        endpoint=min(headat+.583,max(headat+.335,a.rise+.061))
        eyes=smoother(t,headat,endpoint)*(1.-smoother(a.v,.179,.784))
    scan=turning*eyes
    idle=a.rest.rest_signal
    early=np.exp(-((u-.377)/.181)**2)
    press=np.exp(-((v-.247)/.185)**2)
    weight=.38+.62*effort
    lift=a.time_shift(y,-.142)
    # Delayed head tilt, earlier gaze, asymmetric pelvis displacement.
    prior=limit(f['fore'],.121,.985)
    pitch=.524*prior+.476*(.144+.358*lift+.117*early+.354*press)
    if not a.knee:
        lean=.768 if p.hands=='brace'else (.535 if p.hands=='ahead'else .632)
        pitch=.445*prior+.555*(lean*(.694+.286*lift)+.233*early+.209*press)
        pitch*=.806+.194*weight
    else:pitch+=.044*press
    pitch=limit(pitch,.074,.958)+.009*p.life*np.sin(3.25*t+p.seed*.714)
    cap=.348 if a.knee else .283
    side=limit(f['side']*.668,-cap,cap)
    roll=limit(f['roll']*.764,-.226,.226)
    yaw1=limit(f['pelvis']*.68,-.264,.264)
    yaw2=limit(f['turn']*.64,-.294,.294)+scan*.264
    shoulder=limit(f['chest']*.46,-.227,.227)
    if a.knee:
        w=smoother(u,.0,.27)*(1.-smoother(u,.224,.708))
        starter=smoother(v,.13,.602)*(1.-smoother(v,.601,.991))
        side+=.124*w-.103*starter-.036*y
        yaw1+=.119*y+.085*w
        yaw2-=.114*w+.067*starter
        roll+=.049*starter-.041*w-.035*y
        shoulder+=.039*y
    else:
        side+=.029*np.sin(4.*t)*y*p.life
    h_pelvis=limit(pitch*.779+.012-.075*press,-.07,.885)
    look=p.look_down*(limit(.323*f['look']+.482*pitch+.091,.086,.957))
    seek=scan+.393*f['gaze']-.039*y
    dx=a.breathe
    pitch+=dx[:,3]
    side+=dx[:,4]
    shoulder+=dx[:,5]
    yaw2+=dx[:,6]
    seek+=.523*dx[:,7]
    look+=.627*dx[:,8]
    q=spine(h,pitch,h_pelvis,yaw1,yaw2,roll,shoulder,side,view=look,gaze=seek,head_roll=-.212*side)
    eye=smoother(t,a.start-.291,a.start+.299)*(1.-smoother(v,.389,.815))
    for j in q:
        alpha=pose
        if j==1:alpha=smoother(u,.052,.434)*(1.-smoother(v,.596,.936))
        if j in (4,5):alpha=blend(alpha,eye,.65 if j==5 else .434)
        a.r[j]=soften(combine_rot(a.link[j],q[j],alpha),hz*.025)
    a.pitch=pitch;a.pivot=roll;a.eye=eye
def downfoot(a,s,xz,pitch,toe,yaw,pole,rise_h=0.):
    h,d=rocker(pitch,toe)
    ank=xz+V(np.sin(yaw)*d,h+rise_h,np.cos(yaw)*d)
    return dict(s=s,j=leg(s),ank=ank,p=pitch,toe=toe,yaw=yaw,pole=pole,h=h,lift=rise_h)
def squat_support(a):
    p=a.p;t=a.t;u=a.u;v=a.v;f=a.features;h=a.hz
    u0=a.load;strength=a.effort
    # Centre the hips around the mid-foot. Narrow stances require a larger
    # heel lift at very low levels and allow the knees to leave the midline.
    opening=ease(p.width,.19,.373)
    heel=ease(.641-p.level,.048,.317)
    settle=smoother(u0,.438,1.)
    tilt=(.139+.21*heel-.138*opening)*heel
    mid=.112+.19*strength+.102*opening
    a.feet=[]
    for i,s in enumerate((-1,1)):
        outside=s*a.rest.feet[i]['yaw'][0]
        pitch=settle*tilt*(1.+s*.056)
        toe=.329*pitch
        # A planted foot starts with its given turnout and rolls about the toe.
        yaw=s*outside+a.zero
        pole=blend(a.rest.feet[i]['pole'],.0+s*mid,u0)
        base=a.foot0[i]*[1.,0.,1.]
        a.feet.append(downfoot(a,s,base,pitch,toe,yaw,pole))
    stand=a.quiet[:,:3].copy()
    breath=np.sin(2.37*t+p.seed)
    # An anterior shift precedes hip lift. Avoid leaving the centre behind
    # on the way up. Retain low-amplitude postural sway while paused.
    lead=np.exp(-((v-.261)/.147)**2)
    recoil=np.exp(-((u-.729)/.141)**2)
    pitchRel=.126+.066*strength-.051*heel-.053*opening
    if p.hands=='ahead':pitchRel+=.031
    dx=.366*limit(f['lower'],-.071,.071)+.006*breath*p.life
    dz=-pitchRel+.024+.179*limit(f['upper'],-.204,.062)
    dy=p.level+.003*breath*p.life-.012*recoil-.008*lead
    low=V(dx,dy,dz)+a.breathe[:,:3]*.751
    root=blend(stand,low,u0)
    root[:,2]+=.065*lead-.024*recoil
    # At a fixed height a pressure shift produces a change of shoulder pitch,
    # leaving hip height and floor contact independent.
    a.root=root;a.low=(u0>.988)
    a.pay=legs_from_anchors(a.root,a.r,a.feet,h,min_angle=.107,soft=.068)
def knee_support(a):
    t=a.t;p=a.p;hz=p.hz;u=a.u;v=a.v;f=a.features
    low=a.load;z=a.zero
    # Work in the frame of a left leading foot, mirror as the final step.
    rear=a.foot0[1]*[1.,0.,1.]
    front=a.foot0[0]*[1.,0.,1.]
    # Estimate an anatomic minimum step for the desired depth. At the
    # hold the rear knee is a fore-shin length in front of the lifted heel.
    # The front shank inclination should match the range of weight-bearing
    # gestures, even when both feet started level.
    ankleH,track=rocker(np.asarray(1.413),np.asarray(.568*1.413))
    shin=float(length(L[85]));thigh=float(length(L[84]))
    rear_span=np.sqrt(shin**2-(ankleH-.064)**2)
    legX=.032-.153*(p.width-.228)
    fore_to_knee=np.sqrt(max(.013,thigh**2-(p.level-.064)**2-legX**2))
    angle_goal=np.interp(p.step,[.416,.534,.66],[24.,18.,10.])*RAD
    kneeH=.077+shin*np.cos(angle_goal)
    length0=np.sqrt(max(.027,thigh**2-(p.level-kneeH)**2-(.56*p.width-.068)**2))
    goal=(rear[2]-front[2])+track+rear_span-fore_to_knee+length0-shin*np.sin(angle_goal)
    D=float(np.clip(.153*p.step+.847*goal,.437,.776))
    a.reachStep=D
    # A wide resting stance needs a little extra room for the advancing foot.
    displacement=np.array([-.024,.0,D])
    landing=front+displacement
    endStep=D-.095
    together=rear+np.array([-.013,.0,endStep])
    aim=.017+.021*ease(p.width,.179,.297)
    # The front sole moves before the knee starts to accept weight.
    step=smoother(u,.018,.426)
    air=np.sin(np.pi*lin(u,.041,.428))**2
    kick=.064*air
    fp=knot(u,(.0,.0),(.061,.044),(.186,.103),(.319,-.177),(.389,-.101),(.478,.0),soft=.021,hz=hz)
    foot=blend(front,landing,step[:,None])+V(-.047*air,z,z)
    h0=a.rest.feet[0]['yaw'][0]
    fy=blend(h0,-.217,step)
    pole=blend(a.rest.feet[0]['pole'],-.182-aim,step)
    leading=downfoot(a,-1,foot,fp,.632*fp,fy,pole,kick)
    # Rise onto the front leg. Until the rear knee lifts, its shin is
    # supported by the ball of the foot. Leave the toes at the pivot.
    back=smoother(v,.318,.87)
    swing=np.sin(np.pi*lin(v,.358,.916))**2
    release=smoother(u,.182,.746)
    pressure=release*(1.-smoother(v,.312,.849))
    heel=1.413*pressure-.127*np.exp(-((v-.865)/.062)**2)
    toe=.568*heel+.066*swing
    bp=blend(rear,together,back[:,None])+V(.05*swing,z,-.027*swing)
    yaw=blend(a.rest.feet[1]['yaw'][0],.124,release)
    yaw=blend(yaw,a.rest.feet[1]['yaw'][0],back)
    casting=blend(a.rest.feet[1]['pole'],.115,pressure)
    trailing=downfoot(a,1,bp,heel,toe,yaw,casting,.099*swing)
    # Constant physical knee + toe pair during the hold. For an AC02 leg,
    # the joint centre stays above the floor by the effective kneecap radius.
    h,track=rocker(np.asarray(1.413),np.asarray(.568*1.413))
    anchor=rear+np.array([np.sin(.124)*track,h,np.cos(.124)*track])
    kneeY=.064
    radius=np.sqrt(length(L[85])**2-(h-kneeY)**2)
    rot=.028-.215*(p.width-.238)
    pole=anchor+np.array([np.sin(rot)*radius,kneeY-h,np.cos(rot)*radius])
    a.heel=anchor;a.kneeTarget=pole
    # During the stationary low pose the hip may move on a sphere about
    # the knee. This preserves tiny corrections and the beginning of the rise.
    breath=p.life*np.sin(t*2.19+.743*p.seed)
    fresh=p.life*np.sin(t*3.04+1.493*p.seed)
    hip=mv(a.r[1],L[83])
    hh=p.level+.0028*breath+.757*a.breathe[:,1]
    sx=blend(.009,.033,ease(p.width,.167,.338))+.004*fresh+.891*a.breathe[:,0]
    dx=sx+hip[:,0]-pole[0]
    dy=hh+hip[:,1]-kneeY
    maxheight=np.sqrt(np.maximum(.058,length(L[84])**2-dx**2-.008))
    tall=limit(dy,.177,maxheight,.004)
    full=np.sqrt(np.maximum(.001,length(L[84])**2-dx**2-tall**2))
    planted=V(sx,kneeY+tall-hip[:,1],pole[2]-full-hip[:,2])
    stand=a.quiet[:,:3].copy()
    base=stand.copy()
    base[:,2]+=endStep*a.higher
    root=blend(base,planted,low)
    # Weight must leave the advancing foot and arrive over the support
    # before the rear knee drops. The return instead rises over the front foot.
    assume=smoother(u,.0,.166)*(1.-smoother(u,.166,.432))
    incoming=smoother(u,.077,.542)*(1.-smoother(u,.541,.968))
    send=smoother(v,.092,.52)*(1.-smoother(v,.543,.958))
    root[:,0]+=(.079+.052*aim)*assume-.072*incoming-.094*send
    root[:,2]+=D*.216*incoming+D*.224*send
    root[:,1]-=.028*assume+.023*incoming+.027*send
    hold=smoother(u,.68,.889)*(1.-smoother(v,.065,.342))
    near=unit(pole-(root+hip))
    casting=mv(ry(trailing['pole']),EZ)
    trailing['custom_pole']=unit(blend(casting,near,hold))
    a.root=root;a.feet=[leading,trailing];a.low=low>.999
    a.pay=legs_from_anchors(a.root,a.r,a.feet,hz,min_angle=.124,soft=.076)
def pass_thigh(a,s,alpha):
    """Sweep a loose arm around the lateral surface of the thigh.
    Rotate at the shoulder, leaving the elbow bend and wrist pose intact."""
    r=a.r;hz=a.hz;root=a.root
    j=wrist(s)-2;ll=leg(s)
    shoulder=root+joint_offset(r,j)
    hip=root+joint_offset(r,ll);knee=root+joint_offset(r,ll+1)
    thigh=knee-hip
    for it in range(2):
        elbow=root+joint_offset(r,j+1)
        hand=root+joint_offset(r,j+2)
        long,_=palm_directions(s,r[j+2]);mid=hand+long*.083
        # Compare projected forearm and fingers with the cross-section
        # along the leg, so the free arm can also pass in front of it.
        points=(.327*elbow+.673*hand,hand,mid,hand+.141*long)
        need=a.zero.copy()
        for n,h in enumerate(points):
            prox=h-hip
            u=np.clip(dot(prox[:,1:],thigh[:,1:])/np.maximum(.003,dot(thigh[:,1:],thigh[:,1:])),.0,1.)
            line=hip+u[:,None]*thigh
            dx=s*(h[:,0]-line[:,0])
            dy=length(h[:,1:]-line[:,1:])
            size=.112-.029*u-.009*abs(n-1)
            shift=np.sqrt(np.clip(size**2-dy**2,0.,1.))
            weight=1.-ease(dy,size-.022,size+.031)
            need=np.maximum(need,weight*np.maximum(.0,shift-dx+.008))
        swing=envelope(need,hz*.082,.003)*alpha
        direction=mid-shoulder
        amount=np.minimum(swing,.212)
        aim=direction+amount[:,None]*s*EX
        rot=soften(align(direction,aim),.048*hz)
        for k in (j,j+1,j+2):r[k]=rot@r[k]
def arms_lower(a):
    p=a.p;hz=a.hz;t=a.t;f=a.features;r=a.r
    u=a.u;v=a.v;g=a.load;z=a.zero
    a.brace={}
    span=(.732+.268*a.effort)*p.shoulder
    for s,name in ((-1,'left'),(1,'right')):
        j=wrist(s)-2;w=j+2
        # Both the arm field and the free hands continue through foot events.
        high=unit(np.column_stack([f[name+'U'+k]for k in 'xyz']))
        fore=unit(np.column_stack([f[name+'F'+k]for k in 'xyz']))
        time=.041*s+.034
        drop=a.time_shift(g,time)
        advance=np.exp(-((u-.266-.063*s)/.156)**2)
        swing=np.exp(-((v-.684+.061*s)/.156)**2)
        bounce=.097*np.sin(3.77*t+s)*p.life
        if a.knee:
            upper=unit(V(s*(.235+.098*advance+.093*swing),-.761-.083*drop,
                         -.058+(.164*advance-.196*swing)*s-.208*drop))
            lower=unit(V(.19*s-.104*s*drop,-.681+.325*drop,.22+.309*drop+.166*s*advance))
            active=.377
        elif p.hands=='ahead':
            upper=unit(V(s*(.12+.047*advance),-.316+.192*drop-.166*swing,.743*span+drop*.224))
            lower=unit(V(-.144*s,-.063+.129*advance+.066*drop+bounce,.87*span+.11*drop))
            active=.122
        else:
            upper=unit(V(s*(.27+.114*drop),-.837+.082*drop,.221*advance+.171*drop-.342*swing))
            lower=unit(V(s*(.135-.214*drop),-.489+.187*drop,.335+.423*drop-.228*swing))
            active=.296
        ch=9 if s<0 else 15
        up=unit(blend(upper,high,active)+1.48*a.breathe[:,ch:ch+3])
        down=unit(blend(lower,fore,active)+1.63*a.breathe[:,ch+3:ch+6])
        out={j-1:r[j-1]}
        arm_vectors(out,s,z,up,down,curl=z+.191)
        alpha=a.time_shift(a.weight,time)
        for b,wob in [(j,.0),(j+1,.044)]:
            r[b]=soften(combine_rot(a.link[b],out[b],a.time_shift(alpha,wob)),hz*.031)
        old=tr(a.link[j+1])@a.link[w]
        fore_axis=unit(mv(r[j+1],L[w]))
        long=unit(fore_axis-.139*EY+.019*s*EX)
        prefer=.814 if p.hands=='ahead'else .536
        palm=unit(V(-s*(1.-prefer)+z,-prefer+z,-.173-bounce))
        aim=hand_orientation(s,long,palm)
        rotation=tr(r[j+1])@aim
        hand=r[j+1]@combine_rot(old,rotation,a.time_shift(alpha,.077)*.869)
        r[w]=wrist_cap(s,fore_axis,hand,.481,.512,.258)
        if p.hands=='brace'and (not a.knee or s<0):
            # The contact region follows the thigh as it rotates. Bracing on
            # the floor-side leg is optional and omitted for a one-knee stance.
            thigh=a.root+joint_offset(r,leg(s));knee=a.root+joint_offset(r,leg(s)+1)
            axis=knee-thigh
            on=smoother(u,.191+.037*s,.619+.034*s)*(1.-smoother(v,.314+.034*s,.787+.031*s))
            if a.knee:on=smoother(u,.276,.693)*(1.-smoother(v,.276,.671))
            # In a partial squat, the fingers slide up the thigh as the
            # shoulder rises; holding a knee landmark forces a wrist kink.
            # In a kneel, the front thigh remains a useful fixed support.
            shallow=ease(a.root[:,1],.454,.808)
            high=ease(p.level,.46,.661)
            if a.knee:
                frac=.742+.091*drop-.171*shallow
            else:
                frac=.767+.066*drop-(.248+.081*high)*shallow
                on*=1.-.71*smoother(a.root[:,1],.689,.836)
            point=blend(thigh,knee,frac)
            above=unit(V(s*(.385+.203*drop),.915-.118*shallow,.077+.526*shallow))
            point+=above*.082
            normal=unit(-above-.07*EZ)
            reach=unit(V(s*.072-.042*drop,-.663-.42*shallow,.628+.109*drop-.303*shallow))
            grip=hand_orientation(s,reach,normal)
            guide=V(s*(.414+.332*drop),-.363+z,-.443+z)
            a.brace[s]=contact_arm(a.root,r,s,point,grip,guide,on,hz,flexion=.401,extension=.43,deviate=.24,relative_hand=True)
        fore_local=tr(r[j+1])@r[w]
        r[j]=soften(r[j],.027*hz)
        r[j+1]=soften(r[j+1],.036*hz)
        axis=unit(mv(r[j+1],L[w]))
        r[w]=wrist_cap(s,axis,r[j+1]@soften(fore_local,.041*hz),.418,.421,.238)
        if p.hands=='free' or (p.hands=='brace'and a.knee and s>0):
            pass_thigh(a,s,smoother(u,.046,.379)*(1.-smoother(v,.572,.954)))
        grip=.322-.192*alpha+.05*swing
        fingers(r,w,s,grip)
def lower(cfg,debug=False):
    p=Lower(**cfg)if isinstance(cfg,dict)else cfg
    a=lower_time(p);base_lower(a);trunk_lower(a)
    if a.knee:knee_support(a)
    else:squat_support(a)
    arms_lower(a)
    x=fixq(from_world(a.root,a.r))
    if p.lead_right:x=mirror(x)
    assert np.isfinite(x).all()
    return (x,a)if debug else x

