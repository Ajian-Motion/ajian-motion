"""Initiate the free hand relative to the bending shoulder.
It can progressively move over the opening while the first hand pulls.
Both wrists reach their actual targets before the weight transfer."""
from drawer12 import *
from kin12 import *
def staged_reach(a,base,approach,u,q,into,phase,mode):
    s=a.k;r=a.r;root=a.root;z=a.zero
    level=1.-smoother(a.p.height,.486,.716)
    origin=estimate(root,a.r,wrist(s)-2)
    ease_start=smoother(u,-.475,.257)
    lead=mv(a.axes,V(s*(.079+.022*ease_start),z-.304,.072+.033*ease_start))
    rest=origin+lead
    wait=smoother(u,-.394,.22)
    control=combine(rest,approach,wait)
    # Track the open front rim. Maintain an elbow pole well outside the
    # near-vertical axis between the shoulder and the hand, even when
    # shoulder height passes through waist height during a floor reach.
    if mode>=2:
        relative=mv(tr(a.axes),control-origin)
        height=smooth(np.minimum(.0,-.157-relative[:,1]),.045*a.hz)
        toward=smooth(np.maximum(.0,.051-relative[:,2]),.045*a.hz)
        height*=1.-smoother(u,-.062,.19)
        control+=mv(a.axes,V(z,height,toward*(1.-smoother(u,.08,.32))))
    usual=combine(base,approach,smoother(u,-.479,.199))
    return combine(combine(usual,control,level+z),a.fruit,into)
def second_arm(a,mode=2,room=.0):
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
    hand=staged_reach(a,base,approach,u,q,into,phase,mode)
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
    low=1.-smoother(p.height,.463,.715)
    if mode>=2:
        # Leave room in front of the rib cage until the torso is upright.
        shoulder=estimate(root,a.r,wrist(s)-2)
        path=mv(tr(a.axes),carry-shoulder)
        nudge=smooth(np.maximum(.0,.136-path[:,2]),.078*hz)
        lower=smooth(np.minimum(.0,-.134-path[:,1]),.084*hz)
        active=envelope_at(q,-.4,.18,.535,.887)*low
        carry+=mv(a.axes,V(z,lower*active,nudge*active))
    take=smoother(q,.025,.494+(.142*low if mode>=2 else .0))
    goal=combine(hand,carry,take)
    goal+=V(s*.033,.116,-.037)*(np.exp(-((q-.233)/.12)**2)*smoother(q,.0,.157))[:,None]
    if mode>=2:
        goal+=V(s*.009,-.028,-.017)*(np.exp(-((q-.216)/.127)**2)*low*smoother(q,.0,.148))[:,None]
    if room:
        # Keep the lifted fruit outside the elbow's folded singularity.
        # Only the carrying arc is free. Preserve the two actual pickup
        # and set-down targets and blend over the drawer rim.
        origin=estimate(root,a.r,wrist(s)-2)
        w=mv(tr(a.axes),goal-origin)
        weight=room*envelope_at(q,.041,.245,.591,.895)*low
        shift=smooth(np.maximum(.0,.148-w[:,2]),.07*hz)
        sink=smooth(np.minimum(.0,-.17-w[:,1]),.067*hz)
        goal+=mv(a.axes,V(z,sink*weight,shift*weight))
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
