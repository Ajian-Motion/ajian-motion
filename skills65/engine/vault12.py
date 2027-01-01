"""S3 | Support, side and hip clearance. Contact-relative body mechanics.
A high-level instruction chooses the traversal and obstacles. The controller
plans a suitable entry impulse, body lean and weight exchange from the speed,
retains or swaps the supporting hand, then recovers the ordinary running gait.
All distances and speeds in metres, angles in degrees in the public API."""
from vault_field12 import *
from running_jump12 import runner
from jump12 import timebase
from reach12 import *
from kin12 import sole_area,align,blend
from blocks12 import ledges,box

@dataclass
class Vault:
    height:float=.866
    depth:float=.162
    style:str='auto'
    speed:float=3.725
    exit_speed:float=.0
    approach:float=0.
    departure:float=0.
    before:float=1.38
    after:float=1.646
    left:bool=False
    arm:float=1.
    energy:float=1.
    life:float=.851
    seed:int=441
    hz:int=60
    exchange:bool=False
    def closed(self):
        assert self.style in ['auto','single','double','seat']
        assert .657<=self.height<=1.078 and .068<=self.depth<=.394
        if self.exchange and (self.style not in ('auto','seat') or self.depth<.238):
            raise ValueError('a hand change requires a seat pass with room for a second contact')
        assert 2.0<=self.speed<=5.447
        assert self.exit_speed==0. or 1.946<=self.exit_speed<=5.337
        assert abs(self.approach)<=65. and abs(self.departure)<=68.
        assert 1.17<=self.before<=16. and 1.18<=self.after<=16.57
        assert .76<=self.energy<=1.24 and 0.<=self.life<=1.227 and .762<=self.arm<=1.26
        assert 30<=self.hz<=120
        return self

def court(h,z,depth,lo,hi,width=3.06):
    stage=ledges([], [0.],lo,hi,width=width,name='撑越训练')
    for loc in np.arange(np.ceil(lo/.88)*.88,hi,.88):
        stage['blocks'].append(box([.0,.00051,loc],[width-.012,.00093,.0068],[.726,.791,.735]))
    stage['blocks']+=[box([0.,.5*h,z],[1.987,h-.018,depth],[.541,.651,.61]),
        box([0.,h-.009,z],[2.,.022,depth+.013],[.848,.699,.488])]
    for s in [-1,1]:
        stage['blocks'].append(box([s*.973,.5*h,z],[.046,h-.021,depth+.004],[.416,.543,.506]))
    stage['obstacle']=[z-depth/2,z+depth/2,h]
    return stage
def schedule(q):
    mode=q.style
    if q.exchange:mode='seat'
    if mode=='auto':
        if q.height>.903 and q.speed<3.18:mode='seat'
        elif q.speed>3.67 and q.depth<.27:mode='single'
        else:mode='double'
    model=vault_data()
    idx=['single','double','seat'].index(mode)
    raw=dict(zip(model['labels'].tolist(),model['reference'][idx]))
    h=q.height;b=q.depth;v=q.speed
    end=q.exit_speed or v
    # Angular redirection is carried by the approach, with a clear straight
    # interval during which the hand can take weight on a fixed edge.
    drop=(h-1.)
    drive=np.clip((v-2.15)/2.85,0.,1.)
    lo,hi=([.585,.722],[.605,.831],[.592,.815])[idx]
    time=.40*raw['clip']+.60*(.74-.125*drive)+.242*drop+.126*(b-.156)-.073*(q.energy-1.)
    time+=(-.031 if idx==0 else .055 if idx==2 else .02)
    if q.exchange:
        time+=.063
        hi=.881
    t,d,i,j=timebase(q,np.clip(time,lo,hi))
    # Preserve horizontal momentum through a low-bar clearance.
    normal,fast=([.741,.844],[.578,.663],[.568,.694])[idx]
    travel=d*np.clip(v*mix(normal,fast,drive),1.566,3.954)
    travel=np.clip(travel+.63*(b-.156),[1.365,1.123,1.072][idx],[2.534,1.778,1.858][idx])
    divider=[.554,.428,.414][idx]
    if q.exchange:
        # Lift the leading knee *before* the foot meets the near edge.
        # A short run-up cannot just shorten the forward distance while
        # keeping the same folded-leg passage. Move the release with it.
        divider=.523
        take_span=1.746+1.152*(q.depth-.237)+.128*ease(h,.821,1.048)
        travel=np.clip(travel*1.021,take_span,2.09)
    z=divider*travel
    a0=np.clip(v*(.741+.16*drive),2.018,4.852)
    a1=np.clip(end*(.708+.14*drive),1.94,4.64)
    launch=np.clip(.67*a0+.33*travel/d,1.946,4.65)
    catch=np.clip(.69*a1+.31*travel/d,1.943,4.65)
    flip=-1 if q.left else 1
    take=-1 if mode=='seat'else 1
    p=replace(q,style=mode)
    p.approach_keys=(((-1.15,flip*p.approach),(-.284,.0)),((-1.056,v),(-.635,.79*v+.192*a0),(-.145,launch)))
    p.depart_keys=(((.306,.0),(1.16,flip*p.departure)),((.165,catch),(.643,.323*catch+.633*end),(1.037,end)))
    early=runner(p,t,i,.287+.5*(take<0),launch)
    late=runner(p,t,j,.073,catch,travel,True)
    u=np.interp(t,[-.347,0.,d,d+.347],[-.48,.0,1.,1.48])
    # The low-rank terms modulate one whole clearance, not individual
    # joints on independent clocks.
    rng=np.random.default_rng(q.seed+3241)
    paths,target=query_vault(u,mode,v,.138*np.tanh(rng.normal(size=3))*q.life)
    return SimpleNamespace(p=p,n=len(t),i=i,j=j,d=d,t=t,dt=1./q.hz,mode=mode,idx=idx,speed=v,end=end,drive=drive,
        e=early,l=late,landing_leg=1,take=take,u=u,travel=travel,z=z,raw=raw,poses=target,path=paths,rng=rng,
        launchV=launch,catchV=catch,hz=q.hz,flip=flip)

def curve_root(a):
    p=a.p;t=a.t;hz=a.hz;d=a.d;idx=a.idx
    early=a.e;late=a.l
    before=t<.5*d
    z=.0*t
    base=np.where(before[:,None],early.root,late.root)
    # Exactly one load and one unloading cycle, with the height of the
    # leading and trailing hip tied to the requested edge. Two-hand vault
    # plants earlier, while a safety pass lifts onto the hips.
    yn=a.path[:,1]
    threshold=np.clip((p.height-.666)/.378,0.,1.)
    top=np.maximum(p.height+[.332,.333,.133][idx]+.025*(p.energy-1.),[1.122,1.137,.983][idx])
    if p.exchange:top=max(p.height+.109,.884)
    y0=[.879,.862,.889][idx]+.017*threshold
    y1=[.839,.818,.816][idx]
    peak=d*[.543,.494,.503][idx]
    late_y=.707-.031*threshold
    pre=-.097-.019*threshold
    catch=d+.114+.034*threshold
    v0=(top-y0)/peak*1.67
    v1=-max((top-y1)/(d-peak)*1.74,1.274)
    ref=hermite(t,[-.346,-.213,pre,.0,peak,d,catch,catch+.207,catch+.34],
         [.87,.843,.764-.027*threshold,y0,top,y1,late_y,.833,.856],
         [.0,-.456,.0,v0,0.,v1,.0,.416,.0])
    bias=yn-np.interp(t,[0.,d],[yn[a.i],yn[a.j]])
    height=bias/np.maximum(.16,bias[a.i:a.j].max())
    rel=np.interp(t,[.0,d],[y0,y1])
    w=smoother(t,-.004,peak)*(1.-smoother(t,peak,d))
    y0=ref+.35*w*(rel+height*(top-rel)-ref)
    y=mix(base[:,1],y0,smoother(t,-.306,pre-.017)*(1.-smoother(t,catch+.012,catch+.241)))
    if idx==1:
        # A low rail requires reaching with shoulder and chest before
        # the pelvis rises. Keep the assisting hand close to its near side.
        y-=.103*(1.-ease(p.height,.68,.912))*np.exp(-((t-.067)/.156)**2)
    elif idx==0:
        y-=.037*(1.-ease(p.height,.68,.898))*np.exp(-((t-.302)/.139)**2)
    # Match root velocities to the strides on both sides. A single speed
    # transports the body over the obstacle within each support interval.
    step=a.travel/d
    zv0=.42*a.launchV+.58*step
    zv1=.53*a.catchV+.47*step
    fwd=hermite(t,[-.371,.0,d,d+.369],
        [np.interp(-.371,t,early.root[:,2]),.0,a.travel,np.interp(d+.369,t,late.root[:,2])],
        [a.launchV,zv0,zv1,a.catchV])
    cv=a.path[:,2]
    res=cv-np.interp(t,[0.,d],[cv[a.i],cv[a.j]])
    stance=(1.-smoother(t,d-.001,d+.146))*smoother(t,-.128,.001)
    fwd+=.34*limit(a.travel*res,-.167,.153,.012)*smoother(t,.0,d*.24)*(1.-smoother(t,d*.72,d))
    z=mix(base[:,2],fwd,smoother(t,-.356,-.21)*(1.-smoother(t,d+.207,d+.353)))
    lateral=limit(a.path[:,0],-.148,.148,.015)
    xpos=hermite(t,[-.349,pre,.0,peak,d,catch,catch+.273],[.0,.024*a.take,.022*a.take,-.029,.019,.032,.0],[0.]*7)
    xpos+=.673*lateral
    x=mix(base[:,0],xpos,smoother(t,-.291,pre)*(1.-smoother(t,catch+.021,catch+.236)))
    if p.exchange:
        change=np.exp(-((t/d-.64)/.19)**2)
        y-=.041*change
        x+=.017*change
    a.root=V(x,y,z)
    a.raw_root=a.root.copy();a.comp=catch;a.apex=peak
def prepare_pose(a):
    t=a.t;d=a.d;hz=a.hz
    r={0:a.e.r[0]}
    for k in CORE:
        early=a.e.r[k];late=a.l.r[k]
        base=np.where((t<.5*d)[:,None,None],early,late)
        if k in (69,70,71,72,83,84,85,86):
            pre,post,stop,start=-.236,.19,.017,-.017
        elif k in (1,2,3,4,5):
            pre,post,stop,start=-.349,.356,-.064,.056
        else:
            pre,post,stop,start=-.418,.412,-.089,.054
        w=smoother(t,pre,stop)*(1.-smoother(t,d+start,d+post))
        v=combine_rot(base,a.poses[k],w)
        r[k]=soften(v,.025*hz)
    if a.idx==1:
        regular=(1.-ease(a.p.height,.663,.922))*np.exp(-((t-.055)/.189)**2)
        for k in (2,3,4,5,6,32):
            r[k]=xyz((.133 if k in (2,3,6,32)else .052)*regular,0.,0.)@r[k]
    if a.p.exchange:
        u=a.u
        ease_off=smoother(u,.198,.653)*(1.-smoother(u,.755,1.146))
        look=smoother(u,.234,.577)*(1.-smoother(u,.774,1.18))
        # Transfer load from high to low shoulder. Give the palm at the
        # opposite edge room to press while the pelvis is still over it.
        for k,z0 in ((2,.495),(3,.534),(4,.342),(5,.156),(6,.612),(32,.576)):
            r[k]=xyz(-.162*look,.0,z0*ease_off)@r[k]
        for k in (1,2,3):r[k]=ry(.117*ease_off)@r[k]
    a.r=r
def midpoints_from_foot(ank,f,t0=0.):
    # The complete rolling patches, in the ground-contact basis.
    k=f['j']+2
    point={k:ank,k+1:ank+mv(f['foot'],L[k+1])}
    return sole_area(point,{k:f['foot'],k+1:f['toe']},k)
def foot_arch(a,f,pts):
    # Constrain a sole only at an edge it actually crosses. A long
    # sloping clearance plane can push the planted leg off the floor
    # well before the jump. Plan one smooth lift around each crossing.
    t=a.t;d=a.d;dt=a.dt;hz=a.hz;p=a.p
    speed=np.abs(np.gradient(pts[:,:,2],dt,axis=0))
    edge=np.abs(pts[:,:,2]-a.z)-.5*p.depth
    near=edge<(.009+.52*dt*speed)
    need=np.where(near,p.height+.057-pts[:,:,1],.0).max(axis=1)
    need=np.maximum(.0,need)
    ids=np.flatnonzero(need>.00015)
    if not len(ids):return np.zeros(len(t))
    span=.079+.014*p.depth/.22
    gauss=np.exp(-.5*((t[:,None]-t[ids][None,:])/span)**2)
    raw=(gauss*need[ids]).max(1)
    shape=smooth(raw,.032*hz)*1.073
    if f['s']==a.take:shape*=smoother(t,-.023,.143)
    if f['s']==a.landing_leg:shape*=1.-smoother(t,d-.164,d+.024)
    # Let the controller respond to near misses by borrowing from
    # neighbours in time instead of peaking on a single frame.
    extra=(gauss*np.maximum(.0,need[ids]-shape[ids])).max(1)
    return shape+smooth(extra,.023*hz)*1.042
def turn_leg(a,f,s,body_ank):
    # As the legs travel across the edge the knee pole must carry on
    # past horizontal. Express the complete hip-to-foot arc in an inclined
    # sagittal plane, and use that plane for thigh, calf and foot alike.
    u=a.u;t=a.t;hz=a.hz;hip=f['hip'];j=f['j'];r=a.r
    fn=lambda pts:knot(u,*pts,soft=.039 if s>0 else .048,hz=hz)
    if s>0:
        control=smoother(u,-.192,.131)*(1.-smoother(u,.74,1.023))
        ang=fn([(-.198,-.727),(.0,.236),(.115,1.412),(.202,1.768),(.339,1.815),(.507,1.567),(.759,.925),(.893,.527),(1.03,.253)])
        bend=fn([(-.22,1.367),(-.03,1.947),(.145,1.978),(.276,1.362),(.419,.769),(.57,.567),(.784,.519),(1.02,.681)])
        side=fn([(-.234,-.013),(-.043,-.282),(.112,-1.067),(.19,-1.033),(.292,-.689),(.464,-.228),(.66,-.092),(.91,.051),(1.1,.039)])
    else:
        control=smoother(u,-.039,.298)*(1.-smoother(u,.764,1.193))
        ang=fn([(.0,-.29),(.089,-.098),(.162,.591),(.249,1.461),(.36,1.764),(.493,1.714),(.663,1.589),(.913,.853),(1.078,.28),(1.19,-.365)])
        bend=fn([(.0,.508),(.16,1.537),(.236,1.826),(.347,1.72),(.531,.873),(.687,.605),(.932,1.135),(1.17,1.751)])
        side=fn([(-.088,-.05),(.02,-.26),(.154,-1.22),(.255,-1.355),(.369,-1.102),(.54,-.636),(.864,-.494),(1.06,-.21),(1.2,-.042)])
    forward=mv(ry(side),V(t*0.,-np.cos(ang),np.sin(ang)))
    reach=np.sqrt(length(L[j+1])**2+length(L[j+2])**2+2.*length(L[j+1])*length(L[j+2])*np.cos(bend))
    goal=hip+forward*reach[:,None]
    inv=combine(body_ank,goal,control)
    flex=ang-.5*bend
    R=ry(side)@xyz(-.733*flex+.24,.0,.0)
    f['foot']=r[j+2]=combine_rot(f['foot'],R,control)
    f['toe']=r[j+3]=combine_rot(f['toe'],R,control)
    f['hinge']=mv(ry(side),EX)
    f['effort']=control
    return inv
def landing_roll(a,f,foot):
    # Landing is attached to the next real running stance, not to the
    # moving ankle pose on the last few frames over the wall. Keep the
    # point under the ball stationary while the heel drops and rolls up.
    t=a.t-a.d;hz=a.hz;j=f['j']
    slope=smoother(t,-.14 if a.idx==0 else -.182,-.018)*(1.-smoother(t,.15,.29))
    points=midpoints_from_foot(foot,f)
    core=points[:,2]
    center=np.array([np.interp(.102,t,v)for v in core.T])
    adjust=(center-core)*slope[:,None]
    adjust[:,1]=0.
    target=foot+adjust
    # The old double-palm clearance could put the foot down and pick it
    # straight back up. Track the ground only after the leg can take weight.
    g=points[:,:,1].min(1)
    at=smoother(t,-.17,-.082)*(1.-smoother(t,.056,.137))
    h=.0026+1.185*np.maximum(-t-.005,0.)**1.21
    # With a high swing, never force the sole down to an arbitrary height.
    y=g+at*np.maximum(.0,h-g)
    v=f['hip']-target
    reach=length(L[j+1])+length(L[j+2])-.009
    excess=v[:,1]-np.sqrt(np.maximum(.01,reach**2-length(flat(v))**2))
    y+=np.maximum(.0,excess-(y-g))*(1.-smoother(t,-.076,.014))*at
    target[:,1]+=y-g
    step=target-foot
    step[:,1]=smooth(step[:,1],.026*hz)
    step[:,1]=mix(step[:,1],y-g,smoother(t,-.059,-.006)*(1.-smoother(t,.06,.127)))
    target=foot+step
    target[:,1]+=envelope(.0025-(g+step[:,1]),.022*hz,.0014)
    return target
def leg_target(a,s):
    t=a.t;p=a.p;d=a.d;hz=a.hz
    j=leg(s)
    near=a.e.feet[s];far=a.l.feet[s]
    take=s==a.take;hit=s==a.landing_leg
    hip=estimate(a.root,a.r,j)
    # The unaffected runner supplies the actual incoming and outgoing
    # steps, including the incoming forefoot roll and first heel contact.
    f=dict(s=s,j=j,hip=hip,foot=a.r[j+2],toe=a.r[j+3])
    f['thigh']=mv(a.r[j],L[j+1])
    f['calf']=mv(a.r[j+1],L[j+2])
    body_ank=hip+f['thigh']+f['calf']
    # Extend the free leg as the pelvis clears the obstacle. The foot
    # landing first unfolds earlier. Do not pull both ankles under the
    # body on the same frame.
    u=a.u
    if s<0:
        side=a.idx==0
        work=smoother(u,.101,.46)*(1.-smoother(u,.646,1.023))
        body_ank+=V(-[.047,.024,.071][a.idx]*work,.018*work,[.096,.039,.169][a.idx]*work)
    else:
        work=smoother(u,.391,.639)*(1.-smoother(u,.817,1.032))
        body_ank+=V(.027*work,-[.067,.048,.039][a.idx]*work,[.081,.071,.122][a.idx]*work)
    near_ank=near['ank'].copy();far_ank=far['ank'].copy()
    if p.exchange:
        body_ank=turn_leg(a,f,s,body_ank)
    if take:
        # Wait for the actual apex of the toe roll before switching the foot.
        f0=smoother(t,-.061 if p.exchange else -.047,.183 if a.idx==0 else .159 if p.exchange else .166)
    else:
        f0=smoother(t,-.255,.032)
    if hit:f1=smoother(t,d-.175,d+.059)
    else:f1=smoother(t,d-.084,d+.241)
    foot=combine(combine(near_ank,body_ank,f0),far_ank,f1)
    # Flat support and barrier clearance are resolved together even when
    # the foot has turned sideways. Keep a short smooth approach on either side.
    points=midpoints_from_foot(foot,f)
    fence=foot_arch(a,f,points)
    if p.exchange:
        # A narrow support plane can interrupt the rising foot at a
        # single sample. Bound the vertical response; prefer the smooth
        # leg arc over forcing a folded knee past the pelvis.
        fence=limit(fence,-.09,.124,.011)
    foot[:,1]+=fence
    g=points[:,:,1].min(axis=1)
    contact=(1.-smoother(t,-.042,.076))*float(take)+smoother(t,d-.072,d+.032)*float(hit)
    contact*=smoother(t,-.138,-.069)*(1.-smoother(t,d+.085,d+.15))
    foot[:,1]-=(g-.004)*contact
    # Recompute the actual ground requirement with the rolled ankle.
    calc=midpoints_from_foot(foot,f)[:,:,1].min(1)
    foot[:,1]+=envelope(.002-calc,.033*hz,.00187)
    if hit:foot=landing_roll(a,f,foot)
    contact_y=midpoints_from_foot(foot,f)[:,:,1].min(1)
    f.update(ank=foot,contact=contact,sole=contact_y,hurdle=fence,ideal=body_ank,weight=f0*(1.-f1))
    return f
def solve_clearance(a):
    t=a.t;r=a.r;d=a.d;hz=a.hz
    feet=[leg_target(a,s) for s in (-1,1)]
    # Pay for an overlong support leg with hip height only on the ground.
    cost=[]
    for f in feet:
        v=f['hip']-f['ank']
        l2=length(L[f['j']+1])**2+length(L[f['j']+2])**2+2*length(L[f['j']+1])*length(L[f['j']+2])*np.cos(.186)
        above=v[:,1]-np.sqrt(np.maximum(.013,l2-length(flat(v))**2))
        near=1.-ease(f['sole'],.015,.082)
        cost.append(np.maximum(.0,above)*near)
    pay=envelope(np.maximum(*cost),.044*hz,.0013)
    a.root[:,1]-=pay
    a.settle=pay
    for f in feet:
        j=f['j'];s=f['s']
        hip=estimate(a.root,r,j)
        target=f['ank'];v=target-hip
        x=length(L[j+1]);y=length(L[j+2])
        # Preserve a little unspent extension during free flight. Near
        # the lip the model already supplies knee orientation and twist.
        radius=limit(length(v),.243,x+y-.0039,.008)
        if s==a.landing_leg:
            # Smooth the true knee opening, not the world-space shin.
            # Near extension a few millimetres of reach can be many degrees.
            opening=np.arccos(np.clip((radius*radius-x*x-y*y)/(2.*x*y),-1.,1.))
            min_bend=smooth(opening,hz*.043)
            allowance=np.maximum(0.,min_bend-opening)
            w=smoother(t,d-.163,d-.099)*(1.-smoother(t,d-.022,d+.028))
            bend=opening+.966*w*allowance
            radius=np.sqrt(x*x+y*y+2.*x*y*np.cos(bend))
        goal=hip+unit(v)*radius[:,None]
        pole=unit(f['thigh'])-unit(f['calf'])
        guide=safeaxis(pole,unit(v),EZ+.119*EX*s)
        if a.p.exchange:
            phase=smoother(a.u,-.264,-.079)*(1.-smoother(a.u,1.076,1.35))
            hinge=unit(combine(EX,f['hinge'],phase))
            # Construct the pole after adjustment, perpendicular to the
            # actual ankle displacement. Never project a stored pole onto
            # a different plane at the point where it changes sign.
            guide=unit(cross(unit(v),hinge))
        # Regularise underdetermined knees near extension with the measured
        # target plane and the previous/next bend plane.
        guide=smooth(guide,.021*hz)
        knee,out=bend_chain(hip,goal,guide,x,y)
        r[j]=align(f['thigh'],knee-hip)@r[j]
        r[j+1]=align(f['calf'],out-knee)@r[j+1]
        if a.p.exchange:
            axis=unit(cross(guide,unit(v)))
            from kin12 import basis
            w=smoother(a.u,-.256,-.056)*(1.-smoother(a.u,1.164,1.376))
            r[j]=combine_rot(r[j],basis(L[j+1],EX,knee-hip,axis),w)
            r[j+1]=combine_rot(r[j+1],basis(L[j+2],EX,out-knee,axis),w)
        if a.p.exchange:
            # Let the upper leg pick up the knee's rotation a little
            # earlier, without smoothing either of the loaded footprints.
            w0=smoother(t,.0,.104)*(1.-smoother(t,d-.166,d-.012))
            for k,sigma in [(j,.033),(j+1,.029),(j+2,.026),(j+3,.026)]:
                r[k]=combine_rot(r[k],near_rotation(smooth(r[k],hz*sigma)),w0)
        f.update(actual=out,knee=knee)
    a.feet=feet

def hands(a):
    d=a.d
    p=a.p;t=a.t;u=a.u;idx=a.idx;hz=a.hz
    r=a.r
    a.hand_info={}
    for s in(-1,1):
        w=wrist(s);m=w-2
        key=(s>0)
        opening=0.;closing=.0
        if key:opening,closing=[(.237,.649),(.086,.675),(.164,.642)][idx]
        elif idx==1:opening,closing=.039,.243
        if p.exchange:opening,closing=(.211,.548)if key else (.552,.726)
        contacting=key or idx==1 or p.exchange
        if contacting:
            alpha=smoother(u,opening-.233,opening+.019)*(1.-smoother(u,closing-.029,closing+.236))
        else:alpha=np.zeros(a.n)
        # Form the hand from the palm and phalangeal bases, not the
        # quaternion of an arbitrary game wrist. Wrap over the front lip.
        j=w-2
        prior=estimate(a.root,r,w)
        center=prior+center_shift(s,r[w])
        fore=unit(mv(r[j+1],L[w]));desired=unit(mv(r[j],L[j+1]))
        # A bounded arc out of the palm-down pose avoids an unnecessary
        # full forearm roll during diagonal sweeps.
        neutral=wrist_cap(s,fore,r[w],.494,.578,.325)
        r[w]=neutral
        if contacting:
            width=[.272,.238,.185][idx] if key else -.087
            z=a.z+([-.004,.022,.025][idx]if key else -.032-.019*(1.-ease(p.height,.747,.944)))
            if p.exchange:
                z=a.z+p.depth*(-.352 if key else .413)
                width=.192 if key else -.182
            delta=z-center[:,2]
            goal=V(width+.006*np.sin(u*3.7)*p.life,p.height+.009+t*0.,z+.009*np.tanh(-delta*14.))
            # The anchor is continuous through loading and unloading. Allow
            # a few centimetres of hand freedom rather than overextending.
            shoulder=estimate(a.root,r,j)
            gap=length(goal-shoulder)
            alpha*=1.-.855*ease(gap,.463 if p.exchange else .441,.697)
            alpha=smooth(alpha,.022*hz)
            direction=unit(V(s*.226+u*0.,-.426+.083*np.sin(u*3.7),1.+u*0.))
            palm=V(.0*t,-1.+t*0.,-.068)
            hand=hand_orientation(s,direction,palm)
            guide=desired+.234*s*EX-.171*EZ
            if p.exchange and not key:
                guide=.339*desired+.69*(-EX)-.46*EZ+.029*EY
            info=contact_arm(a.root,r,s,goal,hand,guide,alpha,hz,flexion=.588,extension=.964,
                             deviate=.329,bend=.287,fade=.009)
            f0=info['elbow']
            a.hand_info[s]=dict(alpha=alpha,goal=goal,gap=gap,raw=center,elbow=f0,hand=hand)
        # A matched palm pose can otherwise roll the entire forearm in
        # two frames. Regularise in world space, then constrain the residual
        # palm swing relative to the new forearm. No per-frame Euler clamps.
        for bone,amount in [(j,.035),(j+1,.042),(w,.041)]:
            old=r[bone]
            value=near_rotation(smooth(old,hz*amount))
            mid=smoother(t,-.417,-.228)*(1.-smoother(t,d+.18,d+.399))
            r[bone]=combine_rot(old,value,mid)
        low=unit(mv(r[j+1],L[w]))
        r[w]=wrist_cap(s,low,r[w],.51,.579+.344*alpha,.317)
        # Small lead, reach and release with distinct finger timing.
        swing=smoother(t,-.396,-.071)*(1.-smoother(t,a.d+.051,a.d+.389))
        curl=mix(.53+t*0.,.236+t*0.,swing)-alpha*.143
        target={w:r[w]}
        fingers(target,w,s,curl)
        for k in range(w+1,w+16):
            old=np.where((t<.5*a.d)[:,None,None],tr(a.e.r[par[k]])@a.e.r[k],tr(a.l.r[par[k]])@a.l.r[k])
            now=tr(target[par[k]])@target[k]
            r[k]=r[par[k]]@combine_rot(old,now,swing)

def vault(config,debug=False):
    q=Vault(**config)if isinstance(config,dict)else config
    a=schedule(q.closed())
    curve_root(a)
    prepare_pose(a)
    solve_clearance(a)
    hands(a)
    # No reset at the boundary to the ordinary gait.
    w=smoother(a.t,-.601,-.363)*(1.-smoother(a.t,a.d+.35,a.d+.591))
    source=a.t<a.d*.5
    a.root=combine(np.where(source[:,None],a.e.root,a.l.root),a.root,w)
    for k in a.r:
        if k==0:continue
        pose=np.where(source[:,None,None],a.e.r[k],a.l.r[k])
        a.r[k]=combine_rot(pose,a.r[k],w)
    x=fixq(from_world(a.root,a.r))
    if q.left:x=mirror(x)
    a.root=x[:,:3];a.world=a.r
    a.scene=court(q.height,a.z,q.depth,float(x[:,2].min()-1.32),float(x[:,2].max()+1.38),float(max(2.84,2.*abs(x[:,0]).max()+1.68)))
    a.absolute=a.t.copy()
    a.t=a.t-a.t[0]
    a.onset=a.t[a.i];a.landing=a.t[a.j]
    a.p.action='support'
    assert np.isfinite(x).all() and x.shape==(a.n,207)
    return (x,a)if debug else x

