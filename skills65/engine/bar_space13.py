"""Space for an ankle leaving a narrow rail. The knee regression
can be restricted to the free leg."""
from bar_weight13 import *
from pole_reg13 import estimate_pole
def ease_shoe(a,late=.842):
    if not late:return
    s=a.exit;j=a.stanceSide;u=a.u0;f=a.feet[j];p=a.p
    rot=f['yaw'].copy()
    fade=smoother(u,-.961,-.768)*(1.-smoother(u,.77,1.32))
    q=smoother(u,-.662,-.039)
    tuck=smoother(u,-.657,-.324)*(1.-smoother(u,-.234,.008))
    extra=.004+.047*ease(abs(a.turn),.91,1.61)
    # At contact the toe points a little inside the line of departure.
    # Leave the full turn until the heel comes free.
    delta=np.clip(.191*abs(a.turn),.145,.255)
    next0=mix(.058*s,a.turn+s*(.076-delta),q)
    restore=smoother(u,.769,1.20)
    aim=mix(rot,next0,late*fade*(1.-restore))
    # Preserve the forefoot pivot on the heel-unweighting part of the roll.
    _,pr=rocker(f['p'],f['toe'])
    d=(mv(ry(aim),EZ)-mv(ry(rot),EZ))*pr[:,None]
    f['yaw']=aim
    f['ank']+=d+late*V(-s*(.046+.23*extra)*tuck,.013*tuck,(.041+extra*.146)*tuck)
def knee_choice(a,poles,gain=.927,choice='swing',bias=.0):
    # The near leg keeps the original loaded-knee relation once weight lands.
    # The knee above a resting foot can move without sliding the ankle.
    u=a.u0;t=a.t;r=a.r;p=a.p
    if choice=='original':return
    h=atan_h(r[1]@EX)
    for j,f in zip((69,83),a.feet):
        s=f['s'];near=s==a.exit
        ankle=f['ank'];rot0=ry(f['yaw'])@xyz(f['p'])
        face=wrap(atan_h(rot0@EX)-h)
        origin=a.root+mv(r[1],L[j])
        leg=mv(ry(-h),ankle-origin)*V(s,1.,1.)
        role=1. if near else -1.
        initial=smoother(u,-1.686,-1.019)if p.action=='both'else 1.
        phase=(1.-smoother(u,-.208,.057))if near else (1.-smoother(u,.427,.913))
        off=(1.-smoother(u,.168,.611))if near else (1.-smoother(u,.34,.872))
        if choice=='formula':
            goal=limit(face*.561+.042*s,-.96,1.,.041)
        else:
            pred=estimate_pole(leg,s*face,p.yaw,role,u,poles)
            angle0=limit(pred,-.614,.811,.065)
            goal=s*smooth(angle0,.046*p.hz)
        goal+=wrap(h-a.h)
        use=off if choice=='full'else phase
        f['pole']=mix(f['pole'],goal,initial*use*gain)
        f['pole']-=s*bias*initial*off
def top_free(a,weight=.75):
    if not weight:return
    s=a.exit;u=a.u0;h=a.h
    # On a deliberate exit the eye initiates the turn and the upper trunk
    # catches it as the foot starts down. Release the free arms gradually.
    f=smoother(u,-.893,-.272)*(1.-smoother(u,.297,.913))*weight
    lead=smoother(u,-.824,-.33)*(1.-smoother(u,.067,.381))*weight
    r=a.r
    for j,k in ((2,.477),(3,1.),(4,.622),(5,.0),(6,.938),(32,.938)):
        ang=s*(.174*k*f+.132*lead*float(j==5))
        r[j]=ry(ang)@r[j]
    for arm,i in [(-1,7),(1,33)]:
        near=arm==s
        release=1. if a.p.hands=='loose'else smoother(u,-.496,.271)
        active=smoother(u,-.878,-.326)*(1.-smoother(u,.614,1.339))*release*weight
        heel=4.*smoother(u,-.537,.267)*(1.-smoother(u,-.537,.267))
        step=4.*smoother(u,.014,1.377)*(1.-smoother(u,.014,1.377))
        send=(.21*heel-.195*step)if near else(-.152*heel-.159*step)
        shove=(.148 if near else .186)*active
        spread=active*arm*((-.084 if near else .026)+(.12 if not near else .0)*step)
        axis=ry(h)
        for k in range(i,i+18):
            target=axis@xyz(-send*active-(shove if k>i else .0),.0,spread)@tr(axis)
            r[k]=ry(s*.107*f*release)@target@r[k]
def ease_bar(p,speed=1.17,model=None,poles=None,learn=1.,advance=.916,pace=.736,carry=.0,width=-.023,
          offset=.402,takeoff=.974,late=.859,gain=.933,choice='swing',bias=.031,weight=.8):
    a=plan_steps(p,speed,offset,takeoff,lambda u:slow_first(u,pace))
    stool_body(a);stool_feet(a);stool_arms(a)
    handover(a,model,learn)
    take_foot(a,learn,width);exit_foot(a,carry)
    ease_shoe(a,late)
    learn_trunk(a,learn,advance)
    knee_choice(a,poles,gain,choice,bias)
    top_free(a,weight)
    return finish_steps(a)
