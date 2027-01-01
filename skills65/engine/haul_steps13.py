"""I9 | Contact-preserving departure and arrival.

The initial step toward the goods can become a planted support or the
start of the opening step. The last walking step also serves as the step
toward the destination. Time is never cut out of an animation.
"""
from haul_clock13 import *

def ball(foot):
    y,z=rocker(foot['p'],foot['toe'])
    return foot['ank']-mv(ry(foot['yaw']),V(.0,y,z-.103))
def place_ankle(foot,center):
    y,z=rocker(foot['p'],foot['toe'])
    foot['ank']=center+mv(ry(foot['yaw']),V(.0,y,z-.103))
def shoe(feet,s):return feet[0 if s<0 else 1]

def plant(a,stance,offset,marker):
    t=a.t;hz=a.hz;alpha=a.depart
    first,second=a.launch
    turn=abs(alpha)/RAD
    values=feet_copy(a.feet)
    by_s={v.s:v for v in a.launch}
    pivot=1. if a.depart else .0
    for j,(f,b) in enumerate(zip(values,stance.feet)):
        # Anchor in the ball of the foot frame, not at the free heel.
        sy=f['s'];swing=by_s[sy];lead=(first.s==sy)
        source=ball(f);start0=ball(b)
        landed=mv(ry(alpha),source)+offset
        start=swing.first;end=swing.last
        centre=swing.peak
        g=smoother(t,min(centre-.19,start-.052),max(end+.036,centre+.191))
        roll=smoother(t,first.first-.088,first.last+.109)
        yawing=smoother(t,start-.126,end+.056)
        if not lead:
            amount=.25+.149*ease(turn,65.,118.)
            yawing=mix(yawing,roll,amount)
        angular0=alpha*yawing
        pulse=np.maximum(.0,np.sin(PI*g))
        kick=pulse**1.321
        station=np.minimum(np.arange(len(t)),marker)
        nom=start0[station].copy()
        # A live foot adds clearance while the old step becomes its
        # launch. The support foot follows a pivot about its toe.
        for tag in ('p','toe','yaw'):
            old=f[tag];near=b[tag][station]
            delta=(near-old[0])
            adjust=1.-g
            if tag=='yaw':
                f[tag]=old+delta*adjust+angular0
            else:
                fade=smoother(t,first.first-.245,swing.peak+.048)
                if tag=='p':
                    heel=(.129*roll*(1.-yawing) if not lead else .047*kick)
                    amount=heel*pivot*ease(turn,28.,118.)
                else:amount=.0
                f[tag]=old+delta*(1.-fade)+amount
        startDiff=nom-landed[0]
        loc=landed+startDiff*(1.-g[:,None])
        across=alpha*(.139+.25*yawing)
        effort=ease(turn,26.,98.)
        lateral=(.018+.067*effort)*(.6 if not lead else 1.)
        outer=mv(ry(across),V(sy*lateral,.017+.016*effort,-.017*effort))
        loc+=outer*kick[:,None]
        place_ankle(f,loc)
        initial=a.feet[j]['pole'];res=stance.feet[j]['pole'][station]-initial[0]
        f['pole']=initial+res*(1.-g)+angular0
    return values

def finish_step(a):
    # The leading leg reaches its final placement on the last swing
    # instead of returning to rest and stepping out again.
    foot=a.stop[-1]
    planned=clone_state(a)
    planned.left=foot.s*(-1 if a.p.turn else 1)
    b=passage(planned,True)
    index0=int(np.argmin(abs(a.t-a.u)))
    future=np.maximum(np.arange(len(a.t)),index0)
    for j,f in enumerate(a.feet):
        where=planned.feet[j]
        before=ball(f);after=ball(where)
        shift=smoother(a.t,foot.first-.072,foot.last+.052)
        active=shift if foot.s==f['s']else smoother(a.t,foot.first-.159,foot.last+.257)
        w=active[:,None]
        adjust=(after-before)[future]
        top=before+w*adjust
        if foot.s==f['s']:
            top[:,1]+=.014*np.sin(PI*shift)**2
        for k in ('p','toe','yaw','pole'):
            delta=(where[k]-f[k])[future]
            if k in ('p','toe'):
                signal=smoother(a.t,a.u-.411/a.fast,a.u-.014)
                wake=mix(delta,where[k]-f[k],smoother(a.t,a.u-.216,a.u-.058))
                f[k]=f[k]+signal*wake
            else:f[k]=f[k]+active*delta
        place_ankle(f,top)
    b.lead=foot.s
    return b

def plan_steps(a,model,push=None,standing_start=None):
    p=a.p;t=a.t;n=a.hz
    if not a.walking:
        a.turnHip=a.turnRibs=a.turnHead=a.zero.copy()
        a.heading_base=a.h.copy()
        return
    # Get the two initial planted locations independently of departure.
    init=clone_state(a)
    if standing_start is not None:
        if a.pick:raise ValueError('cannot override the passing stance during a pickup')
        for b,f in zip(init.feet,standing_start):
            for k in ('ank','p','toe','yaw','pole'):b[k][:]=f[k]
    rest=passage(init,False)if a.pick else None
    mark=int(np.clip(round((a.c+.116/a.fast)*n),0,len(t)-1))if a.pick else 0
    first,second=a.launch
    anchor=-first.s
    delta=a.depart
    start=ball(shoe(init.feet,anchor))[mark]
    target=mv(ry(delta),ball(shoe(a.feet,anchor))[0])
    offset=(start-target)*V(1.,0.,1.)
    if push is not None:offset=push(a,offset)
    feet=plant(a,init,offset,mark)
    h=a.h
    if abs(delta)>.0001:
        # Work in the exit frame, removing the subsequent bend.
        firstYaw=shoe(feet,first.s)['yaw']-h
        secondYaw=shoe(feet,second.s)['yaw']-h
        cue=turn_markers(t,firstYaw,secondYaw,p.departure,.0,first.peak,second.peak)
        interval=second.peak-first.peak
        knots=turn_phases(cue,p.departure,p.speed,interval,p.load,model if model is not None else depart_field())
        hip,shoulder,head=drive(t,knots,first.peak,second.peak,delta)
        # Before the object leaves support, priority belongs to the
        # contact. The head can seek the next destination a little earlier.
        if a.pick:
            span=smoother(t,a.c+.039/a.fast,first.peak-.079)
            hip*=span;shoulder*=span
            head*=smoother(t,a.c-.173/a.fast,first.peak-.136)
        common=smoother(t,first.first-.086,second.last+.036)*delta
        hip=mix(common,hip,p.response)
        shoulder=mix(common,shoulder,p.response)
        head=mix(common,head,p.response)
        a.clockFeatures=cue;a.knots=knots
    else:
        hip=shoulder=head=a.zero.copy()
    a.heading_base=h
    a.h=h+hip
    a.turnHip=hip;a.turnRibs=shoulder;a.turnHead=head
    a.feet=feet
    target=mv(ry(delta),a.root)+offset
    when=first.first-.231-.097*a.load
    if a.pick:when=max(a.c+.054/a.fast,when)
    shift=smoother(t,when,first.peak+.155)
    a.root=combine(a.root,target,shift)
    for j,rot in list(a.pre.items()):
        if j==0:continue
        if j in (4,5):wave=head if j==5 else mix(head,shoulder,.4)
        elif j in (2,3,6,32)or(j>6 and j<69):wave=shoulder
        else:wave=hip
        a.pre[j]=ry(wave)@rot
    a.r=a.pre.copy()
    for f in a.feet:
        # Avoid asking the knee to chase a foot that is still spinning.
        v=wrap(f['pole']-a.h)
        f['pole']=a.h+np.clip(v,-.942,.942)
    a.before=a.before.copy()
    a.before[:,:3]=a.root
    a.stations=[]
    if rest:
        rest.lead=a.left
        a.stations.append(rest)
    if a.put:a.stations.append(finish_step(a))
    a.centreShift=offset
