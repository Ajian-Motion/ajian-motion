"""One pass from the last approaching footstep through a drawer pull,
a second-hand interception and a walking turn to a separate bowl."""
from stations12 import *
from drawer_field12 import estimate_pull
from pickup_field12 import pick_curves
from objects12 import (flat_room,turn_part,stand_object,object_motion,stand_table,
                       box,cylinder,place_parts,GOLD,GLAZE,GREEN,DEEP,LEG,WOOD,BROWN)
from kin12 import fk
@dataclass
class Drawer:
    height:float=.788
    offset:float=.071
    slide:float=.257
    inset:float=.117
    reach:float=.481
    hand:str='right'
    turn:float=-93.
    shelf:float=.745
    bowl_side:float=.139
    bowl_front:float=.458
    radius:float=.037
    delay:float=.036
    speed:float=1.19
    pace:float=1.187
    urgency:float=1.
    crossing:float=.87
    approach:float=1.084
    life:float=.877
    hz:int=60
    seed:int=1707
    def closed(self):
        assert self.hand in ('left','right')
        assert .612<=self.height<=1.106 and .595<=self.shelf<=.978
        assert .016<=self.offset<=.171 and .196<=self.slide<=.318
        assert .065<=self.inset<=min(.207,self.slide-.044)
        assert self.slide+.148<=self.reach<=.543
        assert .027<=self.radius<=.043
        assert .038<=self.bowl_side<=.243 and .343<=self.bowl_front<=.522
        assert 48.<=abs(self.turn)<=134.
        assert .786<=min(self.pace,self.speed)and max(self.pace,self.speed)<=1.484
        assert .757<=self.urgency<=1.24 and 0<=self.delay<=.856
        assert .45<=self.approach<=6. and .478<=self.crossing<=6.
        assert 30<=self.hz<=120 and .0<=self.life<=1.25
        return self
def stage_pull(p):
    rate=p.urgency
    s=1 if p.hand=='right'else -1
    dur=estimate_pull(np.array([.0]),p.height,p.slide).span*.869/rate
    pre=(.233+.44*(p.inset-.122))/rate+p.delay
    a=errand(p,dur+pre+.206/rate,p.turn*RAD,.922/rate,np.sign(p.turn),.234)
    t=a.t;z=a.zero
    a.s=s;a.k=-s;a.span=dur;a.u=(t-a.c)/dur
    a.learned=estimate_pull(a.u,p.height,p.slide)
    a.finish=a.c+dur;a.grab=a.finish+pre
    a.put=a.dest+.05/rate
    a.opens=a.first+EZ*p.reach+EY*p.height
    a.handle=a.opens+s*EX*p.offset-EZ*(p.slide*a.learned.progress)[:,None]
    a.tray=a.handle-s*EX*p.offset+.055*EZ
    a.fruit=a.opens+(-p.slide+.055+p.inset)*EZ-s*.084*EX+EY*.027
    a.target=a.last+ry(a.target_angle)@V(-s*p.bowl_side,p.shelf+.022+p.radius,p.bowl_front)
    a.events=[['看向抽屉',a.c-.78/rate],['握把',a.c],['拉开',a.finish],['取物',a.grab],
              ['随步转向',a.depart+.23],['接步',a.step],['放入碗中',a.put]]
    a.events=[[label,round(float(stamp),4)]for label,stamp in a.events]
    return a
def envelope_at(x,b,e,c,d):
    return smoother(x,b,e)*(1.-smoother(x,c,d))
def drawer_body(a):
    p=a.p;t=a.t;hz=a.hz;h=a.h;z=a.zero;s=a.s;v=p.urgency
    u=(t-a.c)*v
    q=(t-a.grab)*v
    w=(t-a.put)*v
    f=a.learned
    initial=envelope_at(u,-.724,-.055,.072,.626)
    reach=envelope_at(q,-.597,-.021,.03,.578)
    work=smoother(u,-.694,-.082)*(1.-smoother(q,.034,.614))
    opened=smoother(u,-.562,-.072)*(1.-smoother(q,-.196,.222))
    leave=smoother(q,-.12,.278)*(1.-smoother(t-a.step,.031,.501))
    # Approaching and lifting occur on the same walking phase as settling.
    # Blend the projected response with a room-space reach goal. Conditioning
    # limits avoid carrying the crouch of the source population into a high grip.
    low=limit(.96-p.height,-.174,.349,.017)
    hdrop=np.clip(.045+.40*low,.008,.215)
    z1=limit(.39*f.lean+.201+.722*low,.066,.87,.019)
    pitch0=limit(z1-.048*ease(a.u,.32,1.1)-.044+.038*initial,.052,.829,.033)
    replace0=pick_curves(np.clip(-w/.726,-1,1.64),a.target[1],.33,.49,.56)
    ty=a.target[1]
    handoff=envelope_at(w,-.752,-.047,.007,.686)
    low2=limit(.986-ty,-.141,.344,.02)
    placement=limit(.281+.909*low2+.31*replace0['lean'],.084,.777,.01)
    # A second, shorter reach by the free hand draws the opposite
    # shoulder forward just as the first arm finishes pulling back.
    pulse=.097*np.exp(-((q+.021)/.21)**2)
    lean=(pitch0+pulse-.037*ease(u,.184,.497))*work+placement*handoff
    root=a.root
    level=limit(.91-.78*hdrop-.22*(.91-f.down),.691,.904,.013)
    lower=(level-.902+.027*ease(u,.07,.481)-.033*reach)
    dy=lower*work+handoff*(-np.clip(.022+.407*low2,.009,.172)+.09*replace0['rootY'])
    # The hips need space for the open front. Withdraw more as the
    # drawer moves out. Keep some lateral loading over the stance heel.
    back=limit(.56*f.back-.032-.107*low,-.117,.025,.015)
    # Borrow the extra reach gradually from the whole body. The measured
    # stand-off alone would leave the arm outstretched for a low handle.
    depth_load=ease(p.reach,.464,.544)*ease(.926-p.height,.034,.289)
    toward=(back+.026*reach+.037*depth_load*initial)*work
    # The loaded leg is selected by the departure direction. Hand use
    # must never choose a support leg when carrying across the body.
    move=s*(.023*initial-.024*reach-.013*work)-a.swing*(.029+.023*ease(abs(p.turn),75.,118.))*leave
    offer=mv(ry(a.target_angle),V(-s*(.035+.21*(p.bowl_side-.139)),.0,.008-.082*low2))
    root+=V(move,dy,toward)+offer*handoff[:,None]
    y_old=wrap(atan_h(mv(a.pre[1],EX))-h)
    top_old=wrap(atan_h(mv(a.pre[3],EX))-h)
    # Releasing into the outside step begins at the sternum, then the
    # pelvis follows the moving foot. No stationary rotation at the drawer.
    swing=limit(s*.055*work-.095*s*initial+s*.054*reach+a.target_angle*.132*leave,-.341,.341)
    upper=s*(.48*limit(f.waist,-.47,.44)-.099)*opened+s*.256*reach+.133*a.target_angle*leave
    upper+=(-s*limit(replace0['twist'],-.28,.18)+s*.113)*handoff
    trunk=limit(upper,-.509,.509,.021)
    bend=limit(lean*.68-.021,-.064,.619,.017)
    bank=s*limit(f.bank*.446,-.147,.097)*initial+s*(.131+.224*low)*reach
    bank+=s*(.077+.267*low2)*handoff
    side=s*(.038*initial-.028*reach-.044*handoff)
    on=np.maximum(work,handoff)
    pelvis=mix(y_old,y_old*.423+swing+s*.063*handoff,on)
    pose=spine(h,lean,bend,pelvis,trunk+.19*top_old,side*.398,bank,side)
    for k in (1,2,3,6,32):
        a.r[k]=combine_rot(a.pre[k],pose[k],on)
    for k0 in (-1,1):
        j=wrist(k0)-3
        active=opened if k0==s else .923*reach+handoff
        lift=-(.048+.187*low)*active if k0==s else -(.043+.173*low)*reach-(.044+.146*low2)*handoff
        a.r[j]=a.r[j]@xyz(z,-.188*k0*active,lift*k0)
    # Preserve the natural phase of the non-carrying arm.
    i=wrist(s)-2
    dodge=1.-ease(abs(p.turn),77.,90.)
    tuck=dodge*envelope_at(t-a.depart,-.173,.337,.74,1.24)
    # Sweep the arm that just left the bar behind the hip, with an
    # inward roll. Extra clearance is needed only on oblique exits.
    delta=expv(mv(a.axes,V(.093*handoff+.13*tuck,.0,-s*(.069*handoff+.064*tuck))))
    for j in range(i,i+18):a.r[j]=delta@a.r[j]
    plant(a,on,pelvis)
    a.working=work;a.placing=handoff;a.lean=lean
    # Visual attention changes targets before the next major action.
    start=smoother(u,-1.047,-.449)
    turnWatch=smoother(q,-.067,.802)
    look=smoother(w,-1.566,-.612)
    now=combine(a.handle,a.tray+(a.fruit-(a.opens+EZ*(.055-p.slide))),smoother(u,-.177,.435))
    after=combine(a.root+mv(ry(a.target_angle),V(z,.336,1.89)),a.target,look)
    eye=estimate(a.root,a.r,4)+.084*EY
    # Aim along interpolated azimuth and pitch. A far target must not
    # pull the gaze instantly out of a much nearer drawer.
    near_ray=unit(now-eye)
    far_ray=unit(after-eye)
    initial_yaw=yaw(near_ray)
    az=initial_yaw+wrap(yaw(far_ray)-initial_yaw)*turnWatch
    tilt=mix(np.arcsin(-near_ray[:,1]),np.arcsin(-far_ray[:,1]),turnWatch)
    point=eye+mv(ry(az)@xyz(tilt),EZ)*.869
    thumb=start*(1.-.59*turnWatch*(1.-look))*(1.-smoother(w,.19,.852))
    angle_look(a,point,thumb,.891*on,span=1.026,limit_down=1.21)
def drawer_grip(a):
    p=a.p;t=a.t;hz=a.hz;z=a.zero;s=a.s;rate=p.urgency
    c=(t-a.c)*rate
    q=(t-a.grab)*rate
    start=smoother(c,-.627,-.078)
    exit=smoother(q,-.069,.528)
    active=smoother(c,-.694,-.051)*(1.-smoother(q,.086,.69))
    grip=smoother(c,-.108,.068)*(1.-smoother(q,-.13,.172))
    old=a.r;root=a.root
    # Pass over the handle from the arm side. Carry residual velocity at
    # release and let the fingers uncurl away from the top of the bar.
    before=a.root+mv(a.axes,V(s*(.183+.058*start),.835-root[:,1],.156+.099*start))
    extra=.071*np.exp(-((c+.212)/.15)**2)*(1.-smoother(c,-.216,-.007))
    desired=combine(before,a.handle,start)+EY*extra[:,None]
    post=root+mv(a.axes,V(s*(.217+.063*exit),.842+.103*(p.height-.817)-root[:,1],.163-.056*exit))
    desired=combine(desired,post,exit)
    part=np.exp(-((q-.228)/.18)**2)*smoother(q,-.042,.153)
    desired+=V(s*.028*part,.061*part,-.039*part)
    hold=1.-smoother(q,-.047,.299)
    r=ry(a.h*(1.-hold))
    inward=mv(r,unit(V(-s*.158,z-1.,.227+.061*grip)))
    start_release=smoother(q,-.131,.275)
    pole=mv(a.axes,V(s*(.273+.146*grip),-.81+.43*start_release,-.72-.41*start_release))
    a.right=bar_pose(s,root,a.r,desired,-s*mv(r,EX),inward,pole,active,grip,round(a.c*hz),hz,straight=.211,soft=.032)
    a.holdbar=(c>=.0)&(q<=-.034)
def drawer_other(a):
    p=a.p;t=a.t;hz=p.hz;z=a.zero;s=a.k;rate=p.urgency
    u=(t-a.c)*rate
    q=(t-a.grab)*rate
    v=(t-a.put)*rate
    root=a.root
    phase=a.learned.progress
    # A slightly leading reach lets the palm travel over the drawer edge
    # before the opener has finished withdrawing. The lower hand stays put.
    off=V(s*(.194+.042*smoother(u,-.55,.0)),.824-root[:,1],.075+z)
    base=root+mv(a.axes,off)
    ahead=smoother(u,-.479,.199)
    into=smoother(q,-.337,-.014)
    approach=a.tray+V(s*.139,.163-.041*phase,-.107+.147*phase)
    hand=combine(combine(base,approach,ahead),a.fruit,into)
    hand+=V(s*.016*np.exp(-((q+.224)/.127)**2),.066*np.exp(-((q+.216)/.132)**2),.0)*(1.-smoother(q,-.174,.0))[:,None]
    # Bring the object in toward the ribs, with the step rhythm left in.
    # At both ends move along a small arch crossing the rim comfortably.
    lead=np.gradient(a.root[:,1],t)
    rib=estimate(root,a.r,3)
    carry=root+mv(a.axes,V(s*(.204+.019*np.sin(t*4.3+p.seed)),
        .116+.013*limit(lead,-.948,.826)+.016*np.sin(4.17*t+.66),
        .281+.032*np.cos(4.65*t)))
    # The arm closer to the open face needs a little room when leaving.
    # Bring the carried fruit toward the ribs before the torso passes the
    # drawer. Keep this preparation continuous through the first step.
    toward=float(a.k*p.turn<0)*(1.-ease(abs(p.turn),77.,90.))
    around=toward*envelope_at(q,.023,.583,1.336,1.982)
    near=around*(.57+.43*ease(p.height,.691,.863))
    carry+=mv(a.axes,V(-s*.091*around,.069*near,-.047*around))
    take=smoother(q,.025,.494)
    goal=combine(hand,carry,take)
    goal+=V(s*.033,.116,-.037)*(np.exp(-((q-.233)/.12)**2)*smoother(q,.0,.157))[:,None]
    handoff=smoother(v,-.697,-.031)
    goal=combine(goal,a.target,handoff)
    goal+=mv(ry(a.target_angle),V(s*.021,.097,-.024))*(np.exp(-((v+.241)/.148)**2)*(1.-smoother(v,-.217,.046)))[:,None]
    ret=smoother(v,.055,.741)
    retgoal=root+mv(a.axes,V(s*(.208+.041*ret),-.046+z,.154-.08*ret))
    goal=combine(goal,retgoal,ret)
    goal+=mv(ry(a.target_angle),V(s*.028,.118,-.015))*(np.exp(-((v-.271)/.148)**2)*smoother(v,-.021,.218))[:,None]
    on=smoother(u,-.586,.003)*(1.-smoother(v,.257,.842))
    close=smoother(q,-.094,.096)*(1.-smoother(v,-.055,.137))
    roll=.18+1.007*take*(1.-handoff)+.19*(1.-ahead+ret)
    direct=mv(a.axes,unit(V(-s*(.131+.284*take*(1.-handoff)),-.0,z+1.)))
    pole=mv(a.axes,V(s*(.324+.113*(1.-take+handoff)),z-.819,-.689-.19*on))
    a.other=overhand(s,root,a.r,goal,pole,direct,roll,on,close,round(a.grab*hz),hz,p.radius,.027)
    a.carry=(q>=.047)&(v<=-.029)
    a.start_fruit=a.tray+(a.fruit-a.tray[-1])
    a.object=combine(a.start_fruit,a.other.point,smoother(q,-.036,.053))
    a.object=combine(a.object,a.target,smoother(v,-.041,.062))
    # Drive the fruit by palm orientation after capture, with no hard snap.
    bind=a.other.hand[round(a.grab*hz)].T
    lock=a.other.hand@bind
    fr=combine_rot(np.broadcast_to(ID,lock.shape),lock,smoother(q,-.039,.126))
    i=round(a.put*hz)
    a.orient=combine_rot(fr,np.broadcast_to(fr[i],lock.shape),smoother(v,-.052,.122))
def cabinet(a):
    p=a.p;w=.624;h=p.height;z=.056;d=.414
    def board(x,y,z,W,H,D,tone):return box([x,y,z],[W,H,D],tone)
    cabinet=[]
    for sign in (-1,1):
        cabinet.extend([board(sign*.5*w,.5*h+.054,.5*d,.022,h+.108,d,LEG)])
        for dz in (.06,d-.056):
            cabinet.append(board(sign*(.5*w-.033),.059,dz,.047,.118,.048,DEEP))
    cabinet.extend([board(.0,h+.122,d*.5,w+.062,.039,d+.055,WOOD),
            board(.0,h+.097,d*.5,w+.034,.015,d+.017,GOLD),
            board(.0,h*.5+.052,d-.019,w-.038,h+.104,.031,LEG),
            board(.0,(h+.026)*.5,.5*d-.003,w-.034,h-.218,d-.015,GREEN)])
    for sign in(-1.,1.):
        cabinet.extend([board(sign*w*.246,h*.5+.011,-.004,w*.474,h-.21,.021,LEG),
                        board(sign*w*.246,h*.5+.011,-.018,w*.414,h-.286,.008,GREEN),
                        board(sign*.044,h-.187,-.043,.022,.029,.043,GOLD)])
    front=[board(0,0,.0,w-.03,.156,.023,GREEN),
           board(0,.076,-.004,w-.037,.008,.024,WOOD),
           board(0,-.079,-.002,w-.041,.008,.018,GOLD),
           board(0,.0,-.013,w-.096,.091,.009,DEEP),
           board(0,-.019,.19,w-.064,.016,.383,WOOD),
           board(0,.027,.386,w-.064,.091,.013,BROWN)]
    for sign in (-1,1):
        front.append(board(sign*(w*.5-.034),.018,.192,.013,.108,.379,BROWN))
        front.append(board(sign*.222,.0,-.036,.024,.026,.049,GOLD))
    front.append(cylinder([0.,0.,-.055],.019,.449,GOLD,xyz(0.,0.,PI*.5),20))
    # a.opens is the handle point in world space. Cabinet heights are
    # already measured from the floor, including the feet and top rail.
    floor_origin=a.opens+EZ*z-EY*h
    return place_parts(floor_origin,ID,cabinet),front
def basket(a):
    p=a.p
    dest=a.target-p.radius*EY
    table=stand_table(dest+mv(ry(a.target_angle),EZ)*.142-EY*(p.shelf+.022),p.shelf,a.target_angle,.729,.546)
    bowl=turn_part(dest,[[.0,.0,GLAZE],[.0,.047,GLAZE],[.012,.077,GLAZE],[.034,.101,GLAZE],
                       [.054,.116,GOLD],[.059,.119,GOLD],[.062,.12,DEEP],[.060,.127,GREEN],
                       [.039,.117,GREEN],[.008,.092,GREEN],[-.011,.073,DEEP],[-.014,.053,GLAZE],
                       [-.022,.042,GLAZE],[-.022,.0]],GREEN)
    table.append(bowl)
    return table
def outfit(a):
    cabinet0,tray=cabinet(a)
    room=flat_room('抽屉和碗',-1.547,max(4.42,a.last[2]+1.37,a.first[2]+1.14),width=2.*max(abs(a.last[0])+2.45,4.71))
    room['blocks'].extend(cabinet0+basket(a))
    room['objects']=[object_motion('drawer',a.t,a.tray,ID,tray),
           object_motion('tangerine',a.t,a.object,a.orient,stand_object('orange',a.p.radius,a.p.radius*2.))]
    return room
def drawer(cfg,debug=False):
    if isinstance(cfg,dict):cfg=Drawer(**cfg)
    a=stage_pull(cfg.closed())
    drawer_body(a)
    drawer_grip(a);drawer_other(a)
    a.scene=outfit(a)
    x=fixq(from_world(a.root,a.r))
    assert np.isfinite(x).all()
    return (x,a)if debug else x

