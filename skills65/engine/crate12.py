"""I3. Two-hand lifting, carrying, delivery and set-down. Continuous whole-
body synthesis from the box dimensions, support, load and journey. Positions
use metres. load is an effort control in [0,1], not a mass in kilograms."""
from lift_field12 import lift_motion
from brace12 import *
from rest12 import Idle,standing
from pivot12 import Pivot,pivot
from course12 import Course,course
from burden12 import gait_support
from objects12 import flat_room,stand_table,object_motion,box
from kin12 import lin,atan_h,fk
@dataclass
class Crate:
    height:float=0.        # support height, negative starts already holding
    finish:str='hold'
    destination:float=.738
    load:float=.87
    width:float=.365
    depth:float=.271
    size:float=.303
    grip:float=.635
    turn:float=0.
    travel:float=0.        # cruise time in s
    speed:float=1.05
    pace:float=1.
    lead:str='auto'
    before:float=.468
    after:float=.867
    life:float=.88
    hz:int=60
    seed:int=249
    def closed(self):
        assert self.finish in ('hold','give','put')
        assert self.lead in ('auto','left','right')
        assert .0<=self.load<=1. and .235<=self.width<=.515 and .16<=self.depth<=.379
        assert .149<=self.size<=.415 and .41<=self.grip<=.72
        assert self.size*self.grip>.111
        assert 0<=self.destination<=1.16
        assert self.height<=1.16 and max(self.height,self.destination if self.finish=='put'else 0)+self.size*self.grip<=1.317
        assert .0<=self.travel<=28. and .61<=self.speed<=1.62
        assert self.turn==.0 or 28<=abs(self.turn)<=(126 if self.travel else 176)
        assert .0<=self.life<=1.25 and .716<=self.pace<=1.316 and 30<=self.hz<=120
        assert .25<=self.before<=9. and .434<=self.after<=9.
        if self.travel and self.height>0:raise ValueError('start with package in hand or on ground for a travelling carry')
        if self.finish=='put'and not self.travel and self.height>=0 and abs(self.turn)<59.:
            assert abs(self.height-self.destination)<.001
        return self
def lift_clock(p):
    pick=p.height>=0
    put=p.finish=='put';give=p.finish=='give'
    off=p.size*p.grip
    start=pick*max(0.,p.height)+off
    goal=p.destination+off
    load=p.load;hz=p.hz
    fast=p.pace*(1.02-.066*load)
    t0=(.796+.151*ease(start,.796,1.26)+.051*load)/fast
    d=1./fast
    c=round((p.before+t0)*hz)/hz if pick else -20.
    # Initiate the next action while the box is still settling against
    # the trunk. Arrival and offer are not programmed as separate clips.
    wait=c+.817*d if pick else p.before
    tail=(1.14*d if put else .917*d if give else .0)
    end_pad=p.after+tail
    common=dict(hz=hz,life=p.life*.859,seed=p.seed,stance=.216+.016*load)
    footstep=(-1 if p.turn<0. else 1)if p.lead=='auto'else (-1 if p.lead=='left'else 1)
    if p.travel>0.:
        travel=p.travel
        out=c+1.044*d if pick else p.before
        angles=() if not p.turn else ((.0,.0),(.22,.072*p.turn),(.86,.977*p.turn),(1.,p.turn))
        x,b=course(Course(**common,levels=((.0,out),(p.speed,travel),(.0,end_pad)),
                            turns=angles,readiness=.77,pickup=.984,brake=.98,stride_width=1.+.227*load),True)
        ti=b.window;t=b.t[ti]
        go=b.ramps[0].t0;arrive=b.ramps[-1].t1
        k=t[abs(b.heading[ti]-p.turn*RAD*.5).argmin()]
        decision=arrive-.51*d
    elif p.turn:
        x,b=pivot(Pivot(**common,angle=p.turn,tempo=float(np.clip(fast*(.994-.086*p.load),.705,1.42)),
                          wait=wait,settle=end_pad,stagger=footstep*.052,response=.81),True)
        ti=slice(None);t=b.t
        go=wait;k=b.midpoint;arrive=t[-1]-end_pad
        decision=arrive-.453*d
    else:
        go=k=wait;arrive=wait+.259*d;decision=arrive
        stop=arrive+end_pad
        x,b=standing(Idle(**common,seconds=stop,stagger=footstep*.052,support=-footstep*.012),True)
        ti=slice(None);t=b.t
    depart=decision+.866*d if put else decision+.691*d
    leave=round(hz*depart)/hz if give or put else t[-1]+27.
    h=b.h[ti];pre={j:r[ti]for j,r in b.world.items()}
    feet=[{**{key:(np.broadcast_to(ff[key],len(b.t))if np.ndim(ff[key])==0 else ff[key])[ti].copy()for key in ('ank','yaw','pole','p','toe')},'s':s}for s,ff in zip((-1,1),b.feet)]
    for f in feet:f['pole']+=h
    if p.turn and not p.travel:
        # A box limits how much the body can counter-rotate. On an
        # open turn pivot the support foot smoothly about the ball. Do
        # not widen the feet further when the trailing foot catches up.
        swing=ease(abs(p.turn),53.,129.)
        progress=h/(p.turn*RAD)
        for f,source in zip(feet,b.feet):
            amount=(.283+.233*swing)*smoother(progress,.004,.21)*(1.-smoother(progress,.806,.998))
            y=f['yaw'];pitch=f['p'];toe=f['toe'];s=f['s']
            turn=amount*wrap(h+.115*s-y)
            heel=limit(np.sqrt(turn**2+.018**2)-.018,.0,.389,.002)*.288
            npitch=pitch+heel;ntoe=toe+.239*heel
            q,z0=rocker(pitch,toe);v,z1=rocker(npitch,ntoe)
            base=f['ank']+mv(ry(y),V(.0,-q,.121-z0))
            f['ank']=base+mv(ry(y+turn),V(.0,v,z1-.121))
            f['p']=npitch;f['toe']=ntoe;f['yaw']=y+turn;f['pole']+=.357*turn
            # Keep the ball anchored during weight transfer. Add clearance
            # only during the actual swing. Let a longer crossing step travel
            # around the other leg without widening both planted ankles.
            if abs(p.turn)>76:
                q=smoother(abs(p.turn),76.,144.)
                free=np.clip(source['free'][ti],0.,1.)
                arc=smooth(free,hz*.028)
                arc*=smoother(free,.002,.164)
                travel=mv(ry(h),V((.012+.019*q)*s,.018+.011*q,.018*q))
                extra=arc[:,None]*travel*q
                f['ank']+=extra
    return SimpleNamespace(p=p,t=t,h=h,zero=t*0.,hz=hz,left=footstep,load=load,
        before=x,pre=pre,r=pre.copy(),root=x[:,:3].copy(),feet=feet,c=c,u=leave,pick=pick,
        put=put,give=give,offset=off,lift=start,goal=goal,fast=fast,go=go,mid=k,arrive=arrive)
def passage(a,put):
    p=a.p;hz=a.hz;z=a.zero;sg=-1. if put else 1.
    idx=-1 if put else 0
    c=a.u if put else a.c
    y=a.goal if put else a.lift
    effort=a.load*(.686 if put else 1.)
    low=1.-ease(y,.251,.751);high=ease(y,.893,1.29)
    # Lowering is guided by the same law in the opposite direction. A
    # slower near-surface deceleration precedes release and a faster rise.
    t=a.t
    u=(t-c)*sg*a.fast
    if put:u*=.918+.197*smoother(u,-.42,.319)
    f=lift_motion(u,y,effort)
    h=a.h[idx]
    ori=ry(h)
    hand_base=.44+.067*ease(y,.55,.93)+.047*high-.03*low*(1.-effort)
    hand_base+=.24*(p.depth-.272)+.007*low
    foot0=.5*(a.feet[0]['ank'][idx]+a.feet[1]['ank'][idx])
    fz=mv(ori.T,foot0-a.root[idx])[2]
    forward=max(-.068,min(.044,fz+.034))
    anchor=(foot0*EX+foot0*EZ)+mv(ori,V(.0,y,hand_base+.052-forward))
    stand=1.-smoother(u,.095,.752+.127*high)
    # A change of support begins before the hands leave the carrying pose.
    lead=a.left*(-1 if put and p.turn else 1)
    incycle=lin(u,-.887,-.315+.038*low)
    outcycle=lin(u,.541+.11*low,.989+.109*low)
    if p.travel or p.turn:outcycle=lin(u,.452+.146*low,.846+.137*low)
    active=smoother(u,-.811,-.397)*(1.-smoother(u,.823,1.358))
    plant=smoother(incycle)*(1.-smoother(outcycle))
    under=np.sin(incycle*PI)**2;back=np.sin(outcycle*PI)**2
    kick=under+back
    body_shift=.318*(1.-low)+.131*low
    for s,b in zip((-1,1),a.feet):
        foot_yaw=b['yaw'].copy()
        q,o=rocker(b['p'],b['toe'])
        toe=b['ank']-V(o*np.sin(foot_yaw),q,o*np.cos(foot_yaw))
        exposed=.042+low*.13
        turn=s*exposed*plant
        pitch=.0*plant
        if lead==s:
            step=body_shift-(.032 if not put else .008)
            toe+=mv(ori,V(s*(.016*plant+.032*kick+.079*low*plant),kick*(.039+.021*(1.-low)),step*plant))
            pitch+=.223*kick*(np.sin(incycle*2.*PI)+np.sin(outcycle*2.*PI))
            pitch+=.164*low*ease(f.lower,.236,.438)*plant
        else:
            turn*=.18
            pitch+=(.462*low+.136*(1.-low))*ease(f.lower,.075,.441)*active
        yaw0=foot_yaw+turn
        b['p']+=pitch;b['toe']+=pitch*.31
        y0,rr=rocker(b['p'],b['toe'])
        b['ank']=toe+V(rr*np.sin(yaw0),y0,rr*np.cos(yaw0))
        b['yaw']=yaw0
        b['pole']+=s*active*(.163+.212*low+.224*low*ease(f.lower,.16,.334))
    depth=limit(f.trail-f.touch.trail,-.19,.19,.0042)
    desired=anchor-mv(ori,V(z,z,np.clip(f.touch.distance,.352,.512)-depth))
    offset=mv(ori.T,desired-a.root)
    pin=-lead*(under*.056+back*.058)+lead*(plant*.021+.008*effort*active)
    az=lead*(-.061+.008*low)*plant
    toward=active*(.64+.36*plant)
    base_shift=V(pin,z,offset[:,2]*toward)
    base_shift[:,2]+=.019*(1.-low)*plant
    root=mv(ori,base_shift)
    # Bend the legs as the hand descends, and allow the pelvis to keep
    # settling after first contact. Avoid using wrist error to break the pose.
    drop=limit(f.lower,.0,.458,.008)
    maxlean=1.532-.258*effort
    bend=limit(f.lean,-.268,maxlean,.071)
    yawWeight=-az*.325
    delta=limit(f.lean-bend,.0,.233,.062)
    flex=drop+.162*delta+.009*low*ease(f.lower,.06,.23)
    root[:,1]-=flex*active
    return SimpleNamespace(a=a,anchor=anchor,face=h,height=y,u=u,c=c,ori=ori,put=put,
        f=f,root=root,bend=bend,az=az,yaw=yawWeight,active=active,plant=plant,
        low=low,high=high,support=stand,side=.035*pin/.058)
def supports(a):
    t=a.t;p=a.p;e=a.load;z=a.zero;h=a.h;ref=a.pre;hz=a.hz
    a.stations=[]
    if a.pick:a.stations.append(passage(a,False))
    if a.put:a.stations.append(passage(a,True))
    take=smoother((t-a.c)*a.fast,-.085,.416)
    # The weight leaves the arms first and then the hips.
    u=(t-a.u)*a.fast
    load=take*(1.-smoother(u,-.042,.285))
    brace=smoother((t-a.c)*a.fast,-.193,-.001)*(1.-smoother(u,-.004,.195))
    offer=smoother(u,-.789,-.032)*(1.-smoother(u,.0,.572))*float(a.give)
    a.offer=offer;a.press=brace;a.weight=load
    bob=np.sin(3.258*t+.314*p.seed)*p.life
    q=a.root.copy()
    cost=(.006+.005*e)*load
    payoff=offer*(.37+.63*e)
    q+=mv(ry(h),V(.0033*bob*load,-cost+.003*bob*load-.05*payoff,-.013*e*load+.082*payoff))
    st=lift_motion(t*0.+1.32,a.lift,e).end
    stp=float(st.carryTilt)
    # Keep the trained dynamics of walking or turning while limiting torso
    # counter-swing. A carried load cannot remain fixed to the ribcage.
    front=mv(ref[1],EX);across=mv(ref[3],EX)
    spin=wrap(atan_h(across)-h)
    trunk=mv(ref[3],EZ)
    pre=np.arcsin((-trunk[:,1]).clip(-1.,1.))
    lean=load*(.824*stp+.019+.48*pre+.006*bob)+offer*(.206+.068*e)
    hip_roll=np.arcsin(np.clip(front[:,1],-1.,1.))
    chest_roll=np.arcsin(np.clip(across[:,1],-1.,1.))
    yaw0=wrap(atan_h(front)-h)
    trunkYaw=spin*(1.-.32*load)
    side=-.43*chest_roll-.19*hip_roll
    step=gait_support(a)
    a.step=step
    # Tuck the knees as the load passes over support. Preserve the
    # underlying turn, bank and phase noise rather than playing a cycle.
    q[:,1]+=step.w*limit(step.height-q[:,1],-.055,.011,.006)*.762
    lean+=step.w*(step.tip-.032-lean)*.843
    chest_roll+=step.w*(step.roll-.44*chest_roll)*.738
    side+=step.w*(step.sway-.51*side)*.597
    yaw0+=step.w*(trunkYaw-yaw0)*.278
    adjacent=np.minimum(1.,load+offer)
    high=0.*z;low=0.*z
    for b in a.stations:
        w=b.active
        q+=b.root
        lean=mix(lean,b.bend,w)
        trunkYaw=mix(trunkYaw,b.yaw,w)
        yaw0=mix(yaw0,b.az,w)
        side=mix(side,.031*b.side,w)
        hip_roll=mix(hip_roll,-.038*b.side,w)
        chest_roll=mix(chest_roll,-.069*b.side,w)
        high+=b.high*w;low+=b.low*w
        adjacent=adjacent+(1.-adjacent)*w
    def solve(lean,q):
        # Recover the gross spine direction from pitch even at deep squats.
        # AC02 has two bendable trunk segments and a slanted clavicle origin.
        hip=limit(.86*lean-.085,-.285,1.273)
        r=spine(h,lean,hip,yaw0,trunkYaw,hip_roll,chest_roll,side,arch=.149*lean)
        r[2]=ry(h+.52*yaw0+.48*trunkYaw)@xyz(lean+(lean-hip)*.57-.081,0.,-side-.5*hip_roll)
        r[3]=ry(h+trunkYaw)@xyz(lean+.045+.093*ease(lean,.11,1.06),0.,chest_roll)
        for j,s in ((6,-1),(32,1)):
            r[j]=r[3]@xyz(z,-s*(.214+.119*offer+.083*high),s*(.183*high-.041*low+.052*e*brace))
        for j in (1,2,3,6,32):a.r[j]=combine_rot(ref[j],r[j],adjacent)
        body=q.copy()
        a.cost=legs_from_anchors(body,a.r,a.feet,hz,.163,.079)
        a.root=body
    solve(lean,q)
    a.adj=adjacent;a.lean=lean;a.spin=trunkYaw;a.baseq=q
    a.bob=bob;a.high=high;a.low=low;a.settle=st
def box_path(a):
    t=a.t;p=a.p;z=a.zero;hz=a.hz;h=a.h;load=a.load
    front=mv(a.r[3],EZ)
    # Keep inertia in thread with the gait. The load moves in the same phase
    # as the torso, but peaks of yaw and vertical response trail each step.
    heldD=.265+.51*(p.depth-.265)+.038*ease(p.width,.372,.487)-.014*load
    heldH=float(np.clip(a.settle.carryH,.943,1.086))+.27*(p.size-.274)
    yaw1=smooth(h+.48*a.spin,.072*hz)
    speed=np.gradient(yaw1,t)
    yaw1-=.074*speed
    der=mv(ry(-h),np.gradient(a.root,t,axis=0))
    slip=-.032*smooth(der[:,0],.076*hz)
    heel=limit(.016*smooth(der[:,1],.069*hz),-.022,.022,.002)
    fz=heldD+.006*np.sin(3.0*t)+a.offer*.226
    iy=heldH+a.offer*(1.057-heldH)
    fore=V(slip+.005*a.bob,iy-.906-heel+.003*a.bob,fz)
    center=a.root+mv(ry(yaw1),fore)
    tip=.001+.048*load+.011*a.bob-.019*np.sin(t*3.22)
    roll=-.034*speed+.0081*a.bob
    # A stationary grip on either side of the box until the actual load
    # transfer; allow the distance to the abdomen to shorten during recovery.
    for b in a.stations:
        v=b.u;f=b.f;phi=1.-smoother(v,.531,1.168)
        reach=1.-smoother(v,.016,.295+.151*b.high)
        up=smoother(v,-.014,.175)
        pull=smoother(v,.071,.519+.125*b.high)
        carry=smoother(v,.411,1.154)
        anchor=b.anchor
        y=b.height+(f.hand-f.touch.hand)
        y=limit(y,b.height-.001,1.462,.004) if b.height<.925 else y
        if b.height>.538:
            # lift-clearance for a shelf taller than the final carry height
            cap=smoother(v,.01,.384)*(1.-smoother(v,.393,.846))
            y+=cap*(.018+.037*ease(b.height,.834,1.151))
        recovery=f.distance+.43*(p.depth-.266)*pull
        gap=mix(recovery,f.distance*.33+.67*f.end.distance,pull*.54)
        rel=mv(b.ori.T,a.root-anchor)
        route=V(.0*rel[:,0],y,rel[:,2]+gap)
        local=V(rel[:,0]*smoother(v,.057,.58)*.77,route[:,1]-b.height,route[:,2])
        # The lower edge goes around the knees on the way up. Lift
        # before tucking in a deep box, with no stop at the detour.
        clear=smoother(v,.037,.228)*(1.-smoother(v,.274,.638))
        local[:,2]+=(.043+.225*(p.depth-.25))*b.low*clear
        route=anchor+mv(b.ori,local)
        route=combine(np.broadcast_to(anchor,center.shape),route,up)
        route[:,[0,2]]=combine(np.broadcast_to(anchor[[0,2]],(len(t),2)),route[:,[0,2]],1.-reach)
        center=combine(center,route,phi)
        yaw1=mix(yaw1,b.face,phi*(.758+.242*reach))
        roll=mix(roll,.006*a.bob*up,phi)
        tip=mix(tip,up*(.048+.051*a.load)*np.sin(v*3.81),phi)
    if a.give:
        u=(t-a.u)*a.fast
        i=int(np.argmin(abs(u)))
        # The receiver takes over and continues the object's movement.
        direction=mv(ry(a.h[-1]),EZ)
        moved=center[i]+V(.0,.0,.0)+np.maximum(u,.0)[:,None]*(direction*.639+EY*.117)
        center=combine(center,moved,smoother(u,-.02,.178))
        yaw1=mix(yaw1,yaw1[i],smoother(u,-.041,.159))
    a.itemCenter=center
    a.itemRotation=ry(yaw1)@xyz(tip,0.,roll)
    a.yawBox=yaw1
    a.tilt=tip
def reach_limits(a):
    p=a.p;hz=a.hz
    center=a.itemCenter
    # Resolve reach cost in the trunk and object path. During the first
    # contact the box stays fixed. In flight the forearms may pull it close.
    for _ in range(4):
        debt=[];direction=[]
        for s in (-1,1):
            ang=mv(a.itemRotation,EX)*s
            sh=estimate(a.root,a.r,wrist(s)-2)
            hand=center+ang*(.5*p.width+.033)
            u=hand-sh
            depth=length(u)
            debt.append(depth-.454+.005*p.load)
            direction.append(u/np.maximum(depth[:,None],.02))
        # Never pull the pelvis down while the palms are in free approach.
        valid=(a.t>=a.c)&(a.t<=a.u)
        cost=envelope(np.interp(a.t,a.t[valid],np.maximum(*debt)[valid]),hz*.062,.002)
        w=1.-smoother((a.t-a.u)*a.fast,.028,.268)
        reach=smoother((a.t-a.c)*a.fast,-.298,-.045)*w
        pulling=smoother((a.t-a.c)*a.fast,.053,.315)*(1.-smoother((a.t-a.u)*a.fast,-.339,-.069))
        if a.give:pulling=np.maximum(pulling,a.offer*.367)
        between=unit(sum(direction))
        change=between*(reach*cost*.872)[:,None]
        # Moving horizontally cannot pull both feet out of support.
        rule=(1.-pulling)
        body=change*rule[:,None]
        a.root+=body
        a.cost+=legs_from_anchors(a.root,a.r,a.feet,hz,.161,.075)
        center-=change*pulling[:,None]
    a.debt=cost
def posture(a):
    t=a.t;p=a.p;z=a.zero;h=a.h;hz=a.hz
    # Eye-line cue attached to the neck. See the object before the waist
    # descends and look into the turn before the arms return.
    lead=t+.168
    look=np.interp(lead,t,h)
    ahead=wrap(look-h)
    prev=mv(a.pre[5],EZ)
    av=wrap(yaw(prev)-h)
    ordinary=np.arcsin((-prev[:,1]).clip(-1.,1.))
    trunk=mv(a.r[3],EZ)
    pitch=np.arctan2(-trunk[:,1],mv(ry(-h),trunk)[:,2])
    watch=.0*z;turn=.0*z
    neck=estimate(a.root,a.r,4)
    for b in a.stations:
        d=b.anchor-neck-.082*EY
        diff=mv(b.ori.T,d)
        az=limit(np.arctan2(diff[:,0],np.maximum(.245,diff[:,2])),-.449,.449,.045)
        focus=limit(np.arctan2(-diff[:,1],np.maximum(.113,diff[:,2]-.033)),-.58,1.416,.05)
        start=-.966 if not b.put else -1.088
        end=.317 if not b.put else .541
        w=smoother(b.u,start-.217,start+.207)*(1.-smoother(b.u,end-.124,end+.428))
        watch+=w
        turn+=w*az
        ordinary=mix(ordinary,.96*focus,w)
    l=limit(ordinary-pitch,-.647,.736,.052)+pitch
    rot=mix(av,ahead*.55,a.weight*.42)*(1.-watch)+turn
    yaw1=h+limit(rot,-.886,.886,.057)
    curve=.016*a.bob+.031*np.sin(3.43*t)*a.weight
    for j,w in ((4,.52),(5,1.)):
        q=ry(mix(h+a.spin,yaw1,w))@xyz(mix(pitch,l,w),0.,curve)
        blend0=np.maximum(a.adj,watch)
        a.r[j]=soften(combine_rot(a.pre[j],q,blend0),.053*hz)
    a.look=watch
def brace_arms(a):
    t=a.t;p=a.p;hz=a.hz;z=a.zero
    left=(t-a.c)*a.fast;right=(t-a.u)*a.fast
    hands={}
    for s in (-1,1):
        lead=a.left*s
        a0=left+.018*lead
        a1=right-.021*lead
        start=smoother(a0,-.728,-.116)
        stop=smoother(a1,.118,.767)
        on=start*(1.-stop)
        free=(1.-smoother(a0,-.216,-.012))*(.071+.031*ease(p.width,.344,.481))
        free+=smoother(a1,.012,.22)*.087
        # Hands approach the side plates with room to close. Their heights
        # and forward excursion follow the measured shape up to the grip.
        center=a.itemCenter.copy()
        for b in a.stations:
            v=b.u+.014*lead;f=b.f
            follow=1.-smoother(v,-.27,-.022)
            hand=V(z,f.hand-f.touch.hand,f.distance-f.touch.distance)
            profile=b.anchor+mv(b.ori,hand)
            center=combine(center,profile,follow)
        if a.give:
            i=np.argmin(abs(a1))
            center=combine(center,np.broadcast_to(center[i],center.shape),smoother(a1,-.023,.135))
            # Let the forearms draw in as the shoulders come back. A straight
            # downward path would make the elbow snap fully open on release.
            retreat=mv(ry(a.h),V(z,.128*smoother(a1,.095,.631),.264*smoother(a1,.003,.521)))
            center-=retreat
            center+=combine(np.zeros_like(center),a.root-a.root[i],smoother(a1,.0,.151))
        # In the phase before reaching, take over from a hanging free arm.
        near=smoother(a0,-.253,-.049)*(1.-smoother(a1,.043,.218))
        q=hold_side(a,s,center,a.itemRotation,p.width,free,on,near,a.weight,.026)
        q.w=on;q.g=near;q.free=free
        hands[s]=q
    a.hands=hands
def package(p):
    w=p.width;d=p.depth;u=p.size;off=p.grip*u
    color=[.855,.649,.429]
    edge=[.587,.335,.221]
    ribbon=[.164,.448,.422]
    arr=[box([0.,u*.5-off,.0],[w,u,d],color)]
    for v in (.013,u-.017):
        arr.append(box([.0,v-off,.0],[w+.0034,.019,d+.0034],edge))
    for s in (-1.,1.):
        arr.append(box([s*w*.334,u*.5-off,.0],[.023,u+.005,d+.005],ribbon))
        arr.append(box([s*(w*.5+.0014),.0,.0],[.0044,.093,d*.731],[.773,.518,.32]))
        arr.append(box([0.,.61*u-off,s*(d*.5+.0024)],[.106,.047,.005],[.994,.924,.787]))
        arr.append(box([-.018,.61*u-off,s*(d*.5+.0056)],[.042,.006,.002],ribbon))
    return arr
def stage(a):
    p=a.p;t=a.t;low=np.min(a.root,axis=0);high=np.max(a.root,axis=0)
    scene=flat_room('双手搬运',lo=low[2]-2.,hi=high[2]+2.,width=max(5.,np.max(abs(a.root[:,0]))*2.+3.))
    for b in a.stations:
        level=b.height-a.offset
        if level>.008:
            if b.put and a.pick and not (a.p.turn or p.travel):continue
            pos=b.anchor*V(1.,0.,1.)+mv(b.ori,EZ)*(.091+.066*ease(level,.716,1.036))
            scene['blocks']+=stand_table(pos,level,b.face,width=max(.631,p.width+.172),depth=max(p.depth+.183,.439))
    scene['objects']=[object_motion('双手承托',t,a.itemCenter,a.itemRotation,package(p),gone=a.u+.24 if a.give else None)]
    a.scene=scene
    v=[]
    if a.pick:v+=[['看向物品',max(.0,a.c-.972/a.fast)],['承重',a.c],['收近身体',a.c+.519/a.fast]]
    if p.travel:v+=[['起步',a.go+.103],['走近',a.arrive-.436]]
    if p.turn:v+=[['转向',a.mid]]
    if a.give or a.put:
        v+=[['送出'if a.give else '放低',a.u-.567/a.fast],['交接'if a.give else '放下',a.u],['松手',a.u+.19/a.fast]]
    a.events=sorted(v,key=lambda e:e[1])
def crate(cfg,debug=False):
    p=Crate(**cfg)if isinstance(cfg,dict)else cfg
    a=lift_clock(p.closed())
    supports(a)
    box_path(a)
    reach_limits(a)
    posture(a)
    brace_arms(a)
    stage(a)
    x=fixq(from_world(a.root,a.r))
    if not np.isfinite(x).all():raise ValueError('non-finite box pose')
    return (x,a)if debug else x
if __name__=='__main__':
    for p in [Crate(),Crate(height=.672,turn=96.,finish='put',load=.67),Crate(height=-1,turn=-91.,finish='give'),Crate(travel=1.88,turn=74,finish='put')]:
        x,a=crate(p,True);active=a.press>.97
        print(p.height,p.turn,len(x),np.min(x[:,1]),a.events)
        print('hand',[(s,round(a.hands[s].delta[active].max(),3),round(a.hands[s].delta[active].mean(),3))for s in [-1,1]])

