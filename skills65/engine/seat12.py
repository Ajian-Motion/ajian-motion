"""I5. Walk to a seat, accept support and stand into another step.
One character-specific support solve, with fitted timing and posture.
Seat height is the surface, not the height of the pelvis bone."""
from stations12 import *
from chair_field12 import chair_response,support_height,seat_front
from objects12 import (flat_room,box,cylinder,round_shape,place_parts,stand_table,
                     GOLD,GLAZE,WOOD,LEG,GREEN,DEEP,BROWN)
from course12 import schedule
from seat_depart12 import setup_turn,start_open,prepared_root
from kin12 import fk
@dataclass
class Seat:
    height:float=.461
    style:str='chair'
    start:str='stand'
    end:str='stand'
    hands:str='thighs'
    departure:str='auto'
    entry:float=93.
    exit:float=-64.
    wait:float=.94
    before:float=1.24
    after:float=1.55
    speed:float=1.128
    pace:float=1.19
    scale:float=1.
    lean:float=5.
    width:float=.218
    depth:float=.0
    stagger:float=.066
    look:float=0.
    life:float=.836
    seed:int=725
    hz:int=60
    def closed(self):
        assert self.start in ('stand','walk','sit')and self.end in ('stand','walk','sit')
        assert self.start!='sit' or self.end!='sit'
        assert self.style in ('chair','sofa','bench','box')
        assert self.hands in ('thighs','loose','edge','one')
        assert .324<=self.height<=.565
        assert self.departure in ('auto','forward','side')
        assert .165<=self.width<=.32 and .004<=self.stagger<=.163
        assert self.depth==0. or .254<=self.depth<=.417
        assert self.start!='walk'or 61<=abs(self.entry)<=129
        assert abs(self.exit)<=126
        assert min(self.before,self.after)>=.73 and .159<=self.wait<=6.83
        assert min(self.speed,self.pace)>=.8 and max(self.speed,self.pace)<=1.448
        assert .783<=self.scale<=1.29 and -9.<=self.lean<=16. and abs(self.look)<=49.
        assert .0<=self.life<=1.18 and 30<=self.hz<=120
        return self
class ChairTime(ErrandTime):
    def __init__(self,p,cfg):
        self.cfg=cfg
        self.open=setup_turn(cfg)
        super().__init__(p,cfg.exit*RAD-self.open if cfg.end=='walk'else .0)
    def angular(self,t):
        super().angular(t)
        st=self.stops[0]
        if self.cfg.start=='walk':
            # Step around the front of the chair. The shoulders can align
            # before the ankle velocity points straight at the landing mark.
            e=st.before
            amount=self.cfg.entry*RAD
            # Follow the open side in front of the seat for the final step.
            # The pelvis may rotate independently before travel peters out.
            tangent=np.sign(amount)*96.*RAD
            around=mix(amount,tangent,smoother(t,e.tm-.971,e.tm-.221))
            path_in=around*(1.-smoother(t,e.tm+.019,e.tm+.692))
            yaw_in=around*(1.-smoother(t,e.tm-.689,e.tm+.417))
            f=integrate((mv(ry(path_in),EZ)-EZ)*self.v[:,None],t)
            self.path+=f-f[self.pad]
            self.heading+=yaw_in
            self.heading_speed=np.gradient(self.heading,t)
            self.heading_slow=smooth(self.heading,.095*self.p.hz)
            st.pos=sample(t,self.path,[st.at])[0]
            st.h=0.
        st.bias=self.cfg.stagger
    def phase_profile(self):
        from course12 import step_clock
        from course_pose12 import coordinate
        step_clock(self)
        st=self.stops[0]
        st.bias=self.cfg.stagger
        # The first outbound swing need not be opposite the braking foot.
        # A seated interval carries full weight on the chair. Shift the
        # walking phase only inside that interval, while both feet rest.
        if self.cfg.end=='walk' and abs(self.cfg.exit)>16. and st.after.s*self.cfg.exit*(-1 if self.open else 1)<0.:
            span=st.after.k-st.before.k
            assert span>=5
            delta=smoother(self.tau,st.before.k+1.82,st.after.k-1.75)
            self.tau+=delta
            self.phi+=delta*.5
            self.cad=self.c0=np.gradient(self.tau,self.t)*60.
            st.after.k+=1
            st.after.s*=-1
        self.decode()
        coordinate(self)
def seat_clock(p):
    hz=p.hz
    front=p.start=='walk'
    away=p.end=='walk'
    s=(-1 if p.entry>0 else 1)if front else (1 if p.exit>0 else -1)
    q=Course(speed=p.speed,hz=hz,seed=p.seed,life=p.life,left_lead=s>0,stance=p.width,
        arm=.94,sharp=.863,readiness=.27,pickup=.921,brake=1.017)
    arrival=p.before if front else .509
    travel=p.after if away else .758
    approach=ramp(q,p.speed,.0,.0)
    depth0=.453-p.height
    down=(.626+.352*depth0)/p.scale
    up=(.488+.378*depth0)/p.scale
    early=arrival+approach.t1
    lower=early+(.21+.126*abs(p.entry)/90. if front else p.before+1.41*down+.183)
    longer=(p.before if p.start=='sit'else 0.)+(p.after if p.end=='sit'else .0)
    stand=lower+down*1.283+up*1.275+p.wait+longer
    departure=stand+((-.227 if setup_turn(p) else .679)*up if away else up*1.313+p.after+.427)
    q=replace(q,levels=((p.speed,arrival),(.0,departure-early),(p.pace,travel)))
    # An invisible walk-in/out provides consistent support conditions
    # for seated starts and standing-only shots. Crop at exact samples.
    b=ChairTime(q,p)
    x=finish(b);t=b.t[b.window];st=b.stops[0]
    sel0=.0 if front else (stand-up*1.32-p.before if p.start=='sit' else lower-down*1.31-p.before)
    sel1=t[-1]if away else (lower+1.319*down+p.after if p.end=='sit'else stand+1.239*up+p.after)
    keep=slice(round(hz*sel0),round(hz*sel1)+1)
    r0={j:v[b.window].copy()for j,v in b.world.items()}
    feet=frame_feet(b)
    root=x[:,:3].copy()
    h=b.h[b.window].copy()
    sign=st.sign
    seed=np.random.default_rng(p.seed+3362)
    delta=p.lean*RAD
    dist=p.depth if p.depth else .361-.13*(p.height-.459)+.039*float(p.style=='sofa')
    a=SimpleNamespace(p=p,base=x,t=t,hz=hz,zero=t*.0,dt=down,ut=up,st=st.pos.copy(),lag=p.wait,depth=dist,
        sit=lower,rise=stand,turn_in=st.before.tm,depart=departure,step=st.after.tm,com=b.path[b.window],
        u=(t-lower)/down,v=(t-stand)/up,target_angle=b.exit_angle,swing=st.after.s,
        s=sign,pre=r0,r={j:v.copy() for j,v in r0.items()},keep=keep,
        h=h,axes=ry(h),root=root,feet=feet,early=early,shift=st.before.t1,phase=b.phi[b.window])
    a.chair=a.st-EZ*(.038+dist)
    # Phase variation is shared by both directions. Camera and task
    # parameters never enter the trained profile queries.
    latent=seed.normal(size=7).clip(-1.7,1.7)*p.life*.135
    a.d=chair_response(a.u,False,down,dist,p.width,(p.entry if front else .0)*RAD,delta,latent)
    a.e=chair_response(a.v,True,up,dist,p.width,(p.exit if away else .0)*RAD,delta,latent)
    start_open(a,b.open)
    return a
def support_blend(a):
    p=a.p;u=a.u;v=a.v;t=a.t;z=a.zero
    d=a.d;e=a.e
    def normalize(field,stamp):
        y=field['level']
        # Fit high and low endpoints on the task clock, retaining the
        # measured asymmetry of hip travel, then suppress ringing at rest.
        rest=np.interp(-1.34,stamp,y)
        seat=np.interp(1.34,stamp,y)
        low=(y-rest)/(seat-rest)
        low=limit(low,.0,1.,.009)
        low*=ease(stamp,-1.24,-.57)
        low=mix(low,1.,smoother(stamp,.586,1.19))
        return low
    down=normalize(d,u);up=normalize(e,v)
    m=down*(1.-up)
    w=smoother(u,-1.674,-.682)*(1.-smoother(v,.592,1.723))
    pause=smoother(u,.544,1.602)*(1.-smoother(v,-1.58,-.456))
    release=smoother(v,-1.548,-.491)
    def both(k,settled):
        center=mix(d[k],e[k],smoother(t,a.sit+a.dt*.65,a.rise-a.ut*.65))
        return mix(center,settled,pause)
    a.phase_signal=both
    a.level=m;a.act=w;a.rest=pause
    # Foot spacing, the seated pelvis and the arm support heights are
    # geometric constraints. The neural gait and learned seat field supply
    # coordinated non-uniform phases on both sides of contact.
    height=p.height
    pre=a.pre
    delta=(.456-height)
    glance=np.sin(t*1.75+p.seed*.16)
    rot=.0093*glance*p.life
    anchor=p.lean*RAD
    exertion=4*m*(1.-m)
    effort=mix(1.,1.+delta*1.243,ease(exertion,.0,.411))
    aimY=limit(both('hips',-.313+anchor*.546),-.44,.442,.038)
    # Use the measured tilt of the pelvis and the rib cage as separate
    # cues. Extra transfer reaches its peak before standing upright.
    takeoff=smoother(t,a.sit+.31*a.dt,a.rise-.61*a.ut)
    weight=exertion*(.037+.052*takeoff)
    aimY+=weight*1.108
    aimY+=.027*exertion+.059*delta*exertion+.009*glance*pause*p.life
    # Approximate the moving seat contact plane from AC02 support skin.
    hp=-.313+anchor*.546
    pad=support_height(height,a.depth,p.width,p.stagger,hp)
    # A small variation as the pelvis rolls on the support.
    pad=pad+.0047*(aimY-hp)
    offset=.004 if p.style=='sofa'else .0009
    seat_y=height+pad-offset
    impact=np.exp(-((u-.85)/.164)**2)*(.0079+.024*delta+.007*float(p.style=='sofa'))
    bounce=.00272*np.sin((u-.893)*6.48)*np.exp(-((u-1.252)/.46)**2)
    relax=.0017*np.sin(3.573*t+.717*p.seed)*pause*p.life
    a.root[:,1]=mix(a.root[:,1],seat_y,m)-impact+bounce+relax
    advance=both('advance',.0)
    # Position relative to the final foot pair. Start and end travel
    # with the gait even when either of the feet is already taking off.
    natural=mix(1.-m,limit(advance/a.depth,.0,1.,.023),.424)
    sag=limit(1-natural,.0,1.,.024)*w
    sag=mix(sag,1.,pause)
    sway=a.s*(.024*np.exp(-((u+.18)/.608)**2)-.024*np.exp(-((v+.17)/.589)**2))
    sway+=.048*both('lateral',0.)+.0058*np.sin(t*1.49+p.seed*.38)*pause*p.life
    a.root[:,0]=mix(a.root[:,0],a.chair[0]+sway,.92*w)
    a.root[:,2]=mix(a.root[:,2],a.chair[2],sag)
    # Keep the seated pelvis resting on the seat in world space.
    a.root[:,2]+=.0042*p.life*pause*np.sin(1.73*t+p.seed*.06)
    prepared_root(a,sag)
    a.sag=sag;a.impact=impact
    a.advance=advance;a.effort=effort;a.yseat=seat_y
    a.tilt=aimY;a.energy=exertion
    a.breath=rot
    a.pitch=limit(both('lean',anchor)*effort+.072*exertion+weight+pause*rot,-.246,.946,.032)
    a.back=limit(both('back',.142+anchor*.86)*effort+.029*exertion+.78*weight+pause*rot,-.209,1.123,.041)
    a.back=limit(a.back,a.pitch-.081,a.pitch+.322,.046)
def axial(a):
    p=a.p;t=a.t;u=a.u;v=a.v
    h=a.h;z=a.zero;s=a.s
    y=a.phase_signal
    pre=a.pre
    stance=a.act
    pause=a.rest
    effort=a.energy
    # Lateral weight transfer is separate from which hand will be used.
    h1=wrap(atan_h(mv(pre[1],EX))-h)
    h2=wrap(atan_h(mv(pre[3],EX))-h)
    room=a.breath+.015*np.cos(t*3.83+p.seed*.76)*p.life
    wind=-.21*p.entry*RAD if p.start=='walk'else 0.
    out=p.exit*RAD-a.outdelta if p.end=='walk' else 0.
    leave=smoother(v,-.66,.483)*(1.-smoother(v,.651,1.67))
    greet=np.exp(-((u+1.141)/.486)**2)
    seatlook=p.look*RAD*smoother(u,.61,1.472)*(1.-smoother(v,-1.315,-.33))
    direction=s*limit(y('yaw',.063)*.55,-.102,.152,.022)
    forward=mix(.41*h1,.023*s+.76*room,pause)
    turn=mix(.24*h2+.56*direction,.04*s+room+.134*seatlook,pause)
    turn+=.102*out*leave+wind*greet*.37+.772*a.backlag
    offset=a.s*(.062*effort+.037*pause)+a.breath
    incoming=np.sign(p.entry) if p.start=='walk' else -s
    outgoing=np.sign(p.exit) if p.end=='walk' and abs(p.exit)>.1 else s
    lead=mix(incoming,outgoing,smoother(t,a.sit+.28*a.dt,a.rise-.45*a.ut))
    angle0=limit(lead*y('balance',.042),-.154,.154,.017)
    # As pressure moves onto the outside foot, the opposite shoulder
    # catches up later and the spine untwists on the next step.
    leanout=.051*outgoing*np.exp(-((v+.251)/.62)**2)+.032*s*np.exp(-((u+.167)/.692)**2)
    leanout+=.012*p.life*np.sin(2.79*t+.04*p.seed)
    bendline=limit(angle0+leanout,-.192,.192,.018)
    hipline=limit(lead*y('tilt',.014),-.117,.117,.013)
    shoulderline=limit(lead*y('shoulder',-.051),-.196,.196,.018)
    hold=ry(h+forward)@xyz(a.tilt,.0,-offset*.32+.56*hipline)
    # Distribute flexion, leaving a small posterior pelvic tilt in the seat.
    bend=limit((.411*a.pitch-.154*a.tilt-.135*a.back-.013)/.122,-.43,.973,.035)
    bend=limit(bend,a.tilt-.357,a.tilt+.594,.028)
    rib=limit(a.back,bend-.496,bend+.573,.034)
    mid=ry(h+mix(forward,turn,.53))@xyz(bend,.0,offset*.18-1.15*bendline)
    top=ry(h+turn)@xyz(rib,.0,offset*.133-.424*bendline+.829*shoulderline)
    for j,goal in [(1,hold),(2,mid),(3,top)]:
        a.r[j]=combine_rot(pre[j],goal,stance)
    for side,k in ((-1,6),(1,32)):
        moved=top@xyz(z,-side*(.075+.133*a.level),side*-.074*a.level)
        a.r[k]=combine_rot(pre[k],moved,stance)
    # Begin to look into the outgoing path before the step. Looking
    # down at one's knees is a brief cue. After sitting, look ahead.
    glance=(.685+.315*energy(a))*limit(y('pitch',.093),-.161,.868,.04)
    orient=mix(yaw(mv(pre[5],EZ)),h,.785)
    face=orient+.69*turn+.672*seatlook+.042*s+.637*room
    if p.start=='walk':
        face+=.285*wind*greet
    if p.end=='walk':
        target=(1.-smoother(v,.365,1.628))*smoother(v,-1.031,.342)
        face+=.302*out*target
    face+=a.lead-.68*turn*a.outcue
    look=ry(face)@xyz(glance+.33*room,.0,offset*.232-.363*bendline)
    neck=ry(mix(face,h+turn,.484))@xyz(mix(glance,rib,.49),.0,offset*.387-.608*bendline)
    for j,f in [(4,neck),(5,look)]:
        a.r[j]=soften(combine_rot(pre[j],f,stance),.043*p.hz)
    a.torso=turn
    # Grounded feet keep the previous step's anchors. Only the travelling
    # course contributes roll at push-off. Seat height does not adjust legs
    # by offsetting the ankles through the ground.
    for f in a.feet:
        f['pole']=mix(f['pole'],f['s']*(.042+p.width*.9),a.level)
    plant(a,stance,forward)
def energy(a):return np.clip(a.energy,.0,1.)
def seat_arms(a):
    p=a.p;t=a.t;r=a.r;z=a.zero
    u=a.u;v=a.v;root=a.root
    body=a.act
    up=energy(a)
    mid=round((a.sit+a.rise)*.5*a.hz)
    a.hands={};a.clearance={}
    for s in (-1,1):
        j=wrist(s)-2
        # Reach the seated target from a moving upper arm. The two hands
        # settle a little apart in time, following the current support.
        lag=(.084*s*a.s+.019*np.sin(p.seed))*p.life
        low=smoother(u,-1.19+lag,.654+lag)
        leave=1.-smoother(v,-.641-lag,1.017-lag)
        lap=low*leave
        drive=(1.+s*.22)*np.exp(-((u+.169-lag)/.632)**2)
        recover=np.exp(-((v+.093+lag)/.57)**2)
        # Free elbow swing responds to the task profile. A hand bracing
        # against the edge is solved later by the support target.
        elbow=limit(a.phase_signal('elbow',1.024),.29,1.742,.118)
        upper=limit(a.phase_signal('upper',.211),-.517,.939,.07)
        shoulder=.143*drive-.129*recover-.051+.149*upper+.048*s+a.breath
        bend=.193+.369*elbow+.077*up+.394*lap
        if a.diverted and (p.hands in ('edge','loose') or (p.hands=='one'and s<0)):
            # Unload the palm and take it above the rising thigh. This
            # avoids swinging the elbow around a leg that is already open.
            start=-1.29 if s*a.outdelta>0. else -1.016
            ready=smoother(a.outsec,start,start+.619)*(1.-smoother(a.outsec,-.262,.298))
            shoulder+=ready*(.379+.091*up)
            bend+=ready*.494
        high=ray(shoulder,s*(.224+.157*up+.069*lap+.025*np.sin(t*3.13+p.seed)))
        fore=ray(shoulder+bend,s*(.062-(.204 if p.hands!="loose" else .023)*lap-.097*up))
        temp=r.copy()
        arm_vectors(temp,s,a.h,high,fore,.065*lap,.213*lap,curl=.207-.047*up)
        for b in range(j,j+18):
            ratio=.91*body
            r[b]=combine_rot(r[b],temp[b],ratio)
        is_edge=p.hands=='edge' or (p.hands=='one'and s==-1)
        free=p.hands=='loose'
        if free:
            from thigh_space12 import allow_knee
            a.clearance[s]=allow_knee(r,root,s,a.h,body,p.hz)
            continue
        i=leg(s)
        hip=estimate(root,r,i);knee=estimate(root,r,i+1)
        along=unit(knee-hip)
        if is_edge:
            pos=a.chair+V(s*.221,p.height-.005,min(.099,seat_front(p.height)-.044))
            # Pressure is applied first. Fingers follow the edge until
            # weight is back over the feet.
            steady=smoother(u,-.897+lag,.246+lag)*(1.-smoother(v,-.524-lag,.429-lag))
            follow=smoother(u,-.462,.42)*(1.-smoother(v,-.573,.056))
            if a.diverted:
                open_hand=s*a.outdelta>0.
                end=-.526 if open_hand else -.297
                release=1.-smoother(a.outsec,end-.742,end)
                steady*=release
                follow*=1.-smoother(a.outsec,end-.658,end-.046)
            normal=-EY+z[:,None]
            forward=unit(V(s*.37+z,.0,1.))
            blend=V(s*(.162+.062*up),-.107+.054*lap,.082+.046*drive)
            loose=root+mv(a.axes,blend)
            pos0=combine(loose,pos,follow)
            pos0[:,1]+=.027*(1.-follow)
            guide=mv(a.axes,V(s*(.419+.151*up),-.44+z,-1.))
        else:
            steady=smoother(u,-.815+lag,.332+lag)*(1.-smoother(v,-.472-lag,.622-lag))
            follow=smoother(u,-.754+lag,.244+lag)*(1.-smoother(v,-.479,.327))
            if a.diverted:
                end=.24 if s*a.outdelta>0 else .14
                steady*=1.-smoother(a.outsec,end-.662,end)
                follow*=1.-smoother(a.outsec,end-.603,end-.056)
            depth=limit(.566+.17*up-.18*a.pitch,.352,.751,.059)
            normal=unit(cross(EX,along))
            pos=combine(hip,knee,depth)-normal*(.079-.011*depth)[:,None]
            pos+=V(s*.021+z,.006+z,.0)
            forward=unit(mv(a.axes,V(-.335*s+z,.0,1.))*.791+.209*along)
            guide=mv(a.axes,V(s*(.497+.139*up),-.429+z,-1.))
            nominal=root+mv(a.axes,V(s*(.157+.067*up),-.042+.077*up,.144+.091*up))
            pos0=combine(nominal,pos,follow)
            normal=unit(combine(-EY,normal,.711*follow))
        pose=push_pose(s,root,r,pos0,normal,forward,guide,steady,steady*.137,mid,p.hz,
                   straight=.293,soft=.041,caps=(.367,.408,.231),slide=True)
        a.hands[s]=pose
        if is_edge:
            from thigh_space12 import allow_knee
            attention=body.copy()
            if a.diverted:
                attention*=.25+.75*smoother(a.outsec,-1.38,-.953)
            else:attention*=.44
            a.clearance[s]=allow_knee(r,root,s,a.h,attention,p.hz)
def seat_scene(a):
    p=a.p;h=p.height
    # Seat surface is at y=h. Use a shallow contour on the cushion.
    d=.42 if p.style!='sofa'else .534
    width={'chair':.529,'bench':1.258,'sofa':1.336,'box':.621}[p.style]
    blocks=[]
    def piece(x,y,z,w,height,depth,tone):
        blocks.append(box([x,y,z],[w,height,depth],tone))
    seat=seat_front(h)-.5*d
    if p.style=='box':
        piece(0,h*.5,seat,width,h,d,WOOD)
        for z in [-.191,.191]:
            for y in [.039,h-.032]:piece(0,y,z+seat,width+.006,.044,.051,LEG)
        for s in (-1,1):piece(s*.163,h*.5,.212+seat,.039,h,.011,BROWN)
    else:
        pad=p.style=='sofa'
        depth=.109 if pad else .034
        if pad:
            piece(0.,(h-.12)*.5+.021,seat,width-.019,h-.126,d-.009,DEEP)
            piece(0.,h-.055,seat,width,.107,d,GREEN)
        else:
            piece(0.,h-.017,seat,width,.034,d,WOOD)
            piece(0.,h-.049,seat,width-.023,.033,d-.048,LEG)
        piece(0.,h-depth-.005,seat,width-.012,.012,d-.018,GOLD)
        for s in (-1,1):
            x=s*(width*.5-.043)
            for j in (-1,1):
                piece(x,(h-.042)*.5,j*(d*.5-.054)+seat,.047,h-.042,.049,LEG)
                piece(x,.021,j*(d*.5-.054)+seat,.049,.042,.05,BROWN)
            if p.style=='chair':
                piece(x,h+.206,seat-.191,.033,.496,.051,LEG)
                piece(.0,h+.382,seat-.185,width-.054,.145,.062,GREEN)if s<0 else None
                piece(.0,h+.259,seat-.185,width-.065,.037,.041,WOOD)if s<0 else None
        if p.style=='sofa':
            piece(0.,h+.177,seat-.26,width,.505,.115,GREEN)
            piece(0.,h+.22,seat-.189,width-.036,.392,.074,[.22,.59,.52])
            for s in (-1,1):piece(s*(width*.5-.014),h+.021,seat,.131,.326,d,DEEP)
    room=flat_room('椅面支撑',min(-1.714,a.chair[2]-1.77),max(3.64,np.max(a.root[:,2])+1.25),2.*(np.max(np.abs(a.root[:,0]))+1.66))
    room['blocks'].extend(place_parts(a.chair,ID,blocks))
    return room
def seat(cfg,debug=False):
    if isinstance(cfg,dict):cfg=Seat(**cfg)
    a=seat_clock(cfg.closed());support_blend(a);axial(a);seat_arms(a)
    a.scene=seat_scene(a);i=a.keep
    x=fixq(from_world(a.root,a.r)[i])
    shift=a.t[i.start];length0=a.t[i.stop-1]-shift
    markers=[('脚步朝前',a.turn_in),('重心后送',a.sit-a.dt*.51),('落座',a.sit+.732*a.dt),('移向双脚',a.rise-.59*a.ut),
             ('离开椅面',a.rise-.411*a.ut),('接步',a.step)]
    if a.diverted:markers.append(('开步转向',a.opening))
    markers.sort(key=lambda z:z[1])
    a.events=[[name,round(float(v-shift),4)]for name,v in markers if shift<=v<=shift+length0]
    assert np.isfinite(x).all()
    return (x,a)if debug else x

