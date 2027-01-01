"""Non-periodic conditioning of a single locomotion solve.
Use the same steady generators at either end of a speed ramp. Onset and
braking adjust foot support, torso and the arm envelope on separate clocks.
"""
from course12 import *
from body12 import torso,arms
from feet12 import foot_plan,vertical,straight_hip,solve_legs,rocker
from couple12 import joint_solve
from route12 import Event
from rest12 import stance_signal,apply_stand
from kin12 import blend

def coordinate(a):
    hz=a.p.hz;t=a.t;u=a.tau
    a.ratio=limit(a.ratio,.765,1.135,.02)
    amplitude=a.one.copy()
    armsgain=a.one.copy()
    rest=a.q0.copy();look=a.q0.copy();armrest=a.q0.copy()
    weights=a.q0.copy();stagger=a.q0.copy()
    # Stance and recovery clocks share a single world-space support point.
    for s in a.stops:
        incoming=s.before;outgoing=s.after
        s.breakin=d=u-incoming.k if incoming else a.q0+50.
        s.launch=g=u-outgoing.k if outgoing else a.q0-50.
        idle=ease(d,-.19,1.41)*(1-ease(g,-1.41,.38))
        landing=s.before.drive if s.before else 0.
        leaving=s.after.drive if s.after else 0.
        arm_idle=ease(d,-.29+.43*landing,1.71+.53*landing)*(1.-ease(g,-1.23-.388*leaving,.49-.563*leaving))
        still=smoother(d,.57,1.84)*(1-smoother(g,-1.72,-.51))
        gaze=smoother(d,.57,1.82)*(1-smoother(g,-2.11,-1.15))
        amplitude*=1.-idle
        armsgain*=1-arm_idle
        rest+=still
        armrest+=smoother(d,.64+.377*landing,1.87+.38*landing)*(1-smoother(g,-1.32-.26*leaving,-.47-.28*leaving))
        look+=gaze
        weights+=-s.sign*.022*ease(d,-1.,.11)*(1-ease(g,.21,1.06))
        stagger+=s.sign*s.bias*ease(d,-.95,.16)*(1-ease(g,.34,1.08))
        s.idle=idle
        # Reactions reach their extrema around maximum foot separation.
        for rib in (incoming,outgoing):
            if rib is None:continue
            d0=(t-rib.tm)
            rib.M=dict(zip(tables()['body'],sample(rib.times,rib.raw,d0).T))
            rib.D=u-rib.k
            rib.walk=Event(rib.way<0,min(1.68,rib.hi)).sample(rib.D)
    a.walkweight=amplitude;a.armlife=armsgain
    a.armrest=armrest
    y=a.y
    idle=1-amplitude
    a.y['hip_yaw']=amplitude*y['hip_yaw']+.36*stagger*idle
    a.y['chest_yaw']=amplitude*y['chest_yaw']+.13*stagger*idle
    a.y['hip_roll']=amplitude*y['hip_roll']+weights*1.1*idle
    a.y['chest_roll']=amplitude*y['chest_roll']-weights*.74*idle
    a.y['side_bend']=amplitude*y['side_bend']-weights*.84*idle
    a.y['neckx']=amplitude*y['neckx']
    a.y['pitch']=mix(-.018+.01*np.sin(1.545*t),y['pitch'],amplitude)
    if a.stops:
        signal=stance_signal(t,a.p.seed,a.p.stance,stagger,weights,a.p.life*.87)
        a.sway=mix(a.sway,signal['weight'],idle)
        a.depth=mix(a.depth,signal['depth']-.04,idle)
        apply_stand(a,signal,rest,look)
    a.vertical=a.vertical*amplitude
    a.bias=a.bias*amplitude
    a.rest=rest
    a.lean_w=a.q0.copy();a.lean_f=a.q0.copy();a.lean_rib=a.q0.copy()
    a.low_hip=a.q0.copy()
    a.forward_support=a.q0.copy()
    for r in a.ramps:
        sub=a.t-r.tm if hasattr(r,'tm') else a.t-r.tc
        # For walking, keep the established measured M2 limits. Reduce carry
        # into slowdowns that do not change the walk/run mode.
        f=r.drive
        dv=r.hi-r.lo
        gain=ease(dv,.32,1.89)*(.79+.29*a.p.sharp)
        if hasattr(r,'tm'):
            d=r.D
            gate=ease(d,-1.96,-.58)*(1-ease(d,.6,2.22))
            w=r.M
            active=gate*f*gain
            init=r.way>0
            if init:
                shift=-r.s*.044*np.exp(-((d+.995)/.44)**2)
                shift+=r.s*.018*np.exp(-((d-.22)/.54)**2)
                reaction=ease(d,-1.48,-.46)*(1-ease(d,.36,1.45))
                base=2.42*RAD+.56*r.walk['pitch']
                target=limit(.89*w['pitch']+.067,.028,.696,.013)
                rib=limit(.71*w['rib_pitch']+.047,.118,.889)
                hp=.83*w['hip_pitch']+.021
                early=ease(d,-1.20,-.45)*(1-ease(d,-.09,.49))
                a.bias=a.bias-.008*early*f
                a.eyes=a.eyes+.021*reaction
            else:
                shift=r.s*.031*np.exp(-((d-.39)/.54)**2)
                shift-=r.s*.018*np.exp(-((d-1.32)/.53)**2)
                reaction=ease(d,-.92,-.23)*(1-ease(d,.35,1.52))
                base=-1.43*RAD+.45*r.walk['pitch']
                target=limit(.92*w['pitch']+.011,-.226,.33)
                rib=limit(.64*w['rib_pitch']+.024,-.141,.495)
                hp=.84*w['hip_pitch']
                # Seat the hips as the front foot takes load. The following
                # step is a catch, not a restart of the walking cycle.
                pressure=ease(d,-1.52,-.34)*(1.-ease(d,.28,1.49))
                a.bias=a.bias-.014*pressure*f
                a.eyes=a.eyes+.048*pressure
            a.sway=a.sway+(shift*mix(.91,.76,f))
            a.extra_lean=a.extra_lean+base*reaction*(1-f)
            a.pose_lead=a.pose_lead+.31*r.s*r.walk['chest']*reaction*(1-f)
            a.forward_support=a.forward_support+f*gate*limit(w['az0']+.105*f,-.139,.23,.022)
            h=limit(.878-w['hipY'],.004,.168,.009)
            a.low_hip=a.low_hip+active*h
            a.upper_swing=a.upper_swing-.073*reaction*f*r.way
            # Let the arm opposing the leading leg prepare first. Retain
            # phase timing on through-strides.
            for s in (-1,1):
                i='r_' if s>0 else 'l_'
                j='r_' if s==r.s else 'l_'
                onset=ease(d,-1.54,-.83)*(1-ease(d,.115,1.038)) if init else ease(d,-.64,.04)*(1-ease(d,.838,1.82))
                mixin=onset*f*(.604 if init else .573)*gain
                for key in ['up_arm','fore','out_arm','out_fore']:
                    dest=w[j+key] if j+key in w else a.y[i+key]*.86
                    y[i+key]=mix(y[i+key],dest,mixin)
        else:
            # Continuous walk/run or burst crossover. Mean response lives on
            # the pace clock; no foot phase was supplied for this change.
            w=r.P;gate=r.gate
            lean=r.way>0
            gate*=1.-.36*ease(r.lo,1.93,3.62)
            target=limit(.854*w['pitch']+.038,-.168,.605)
            hp=.82*w['hip_pitch']
            rib=limit(.70*w['rib_pitch']+.037,-.17,.82)
            active=gate*gain*f
            a.forward_support=a.forward_support+active*limit(w['az0']+.091,-.115,.16,.018)*.64
            a.low_hip=a.low_hip+active*.61*limit(.864-w['hipY'],.0,.137)
        active=limit(active,0.,1.,.011)*ease(active,.0,.072)
        hip0=-.042+.146*a.runs+a.add_hip_pitch
        a.add_hip_pitch=a.add_hip_pitch+active*(hp-hip0)
        a.lean_f+=active*target
        a.lean_rib+=active*rib
        a.lean_w+=active
    a.lean_f/=np.maximum(.0001,a.lean_w)
    a.lean_rib/=np.maximum(.0001,a.lean_w)
    a.lean_w=np.minimum(1.,a.lean_w)
    for st in a.stops:
        if st.warm>.0001:carry(a,st)
    a.forward_support=smooth(a.forward_support,hz*.069)
    a.root=a.path+mv(a.R,V(a.sway,0,a.depth))

def carry(a,s):
    """Readiness over a short stop. Condition on the next action already
    present in the plan. This is an analytic controller over fitted events,
    not an additional exposure to the reference group."""
    i,j=s.before,s.after
    tm=a.t
    z=smoother(tm,i.tm-.025,j.tm+.012)
    gate=ease(tm,i.tm-.013,i.tm+.273)*(1.-ease(tm,j.tm-.25,j.tm+.032))*s.warm
    s.engage=gate
    # Estimate a neutral ready pose between the catch and the load.
    def gap(key):
        prev=np.interp(i.tm+.216,tm,i.M[key])
        nxt=np.interp(j.tm-.227,tm,j.M[key])
        return mix(prev,nxt,.26+.58*z)
    a.lean_f=mix(a.lean_f,limit(gap('pitch')+.033,.092,.404),gate)
    a.lean_rib=mix(a.lean_rib,limit(gap('rib_pitch')*.625+.022,.158,.588),gate)
    a.lean_w=mix(a.lean_w,1.,gate)
    a.add_hip_pitch=mix(a.add_hip_pitch,.042+gap('hip_pitch')*.84,gate)
    a.low_hip=mix(a.low_hip,limit(.920-gap('hipY'),.067,.144),gate)
    a.bias-=.025*gate
    swing=s.redirect
    look=ease(tm,i.tm-.133,s.at+.03)*(1-ease(tm,s.at,j.tm+.155))
    a.gaze_lead+=.335*s.warm*swing*look
    a.pose_lead+=.164*s.warm*swing*look
    a.extra_yaw+=.063*s.warm*swing*look
    a.armrest*=1.-gate*.943
    a.head_idle*=1.-gate*.872
    a.armlife=mix(a.armlife,.943,gate)
    a.eyes+=gate*.046
    a.sway+=gate*i.s*.032*(1.-z*1.82)
    a.depth+=gate*.033*(z-.63)
    a.pose_lead+=i.s*gate*.111*(1.-1.74*z)
    a.extra_roll+=i.s*gate*.048*(z-.52)
    for side in (-1,1):
        own='r_' if side>0 else 'l_'
        q0='r_' if side==i.s else 'l_'
        q1='r_' if side==j.s else 'l_'
        for stage in ('up_arm','fore','out_arm'):
            before=np.interp(i.tm+.243,tm,i.M[q0+stage])
            after=np.interp(j.tm-.34,tm,j.M[q1+stage])
            u=smoother(tm,i.tm+.073,j.tm-.208)
            src=mix(before,after,u)
            if stage=='up_arm':
                src-=.067+.103*ease(tm,i.tm+.03,s.at+.13)
                src-=i.s*side*.255*(1.-1.81*z)
                src+=side*.123*look*swing
            if stage=='fore':
                src=src*.872+.115+side*.105*look*swing+.076*np.sin(np.pi*z)
                src-=i.s*side*(.291-.619*z)
            if stage=='out_arm':
                src=limit(src+.114*abs(look*swing)+.094,.236,.521)
            peak=mix(a.y[own+stage],src,gate*.965)
            a.y[own+stage]=peak

def response(a,r):
    if np.max(a.lean_w)<1.e-4:return
    w=a.lean_w[:,None]
    # Solve for the lumbar contribution needed after pelvis lean is known.
    hip=-.042+.146*a.runs+a.add_hip_pitch
    offset=limit((a.lean_f-.055-.55*hip)/.45,-.43,1.00,.023)
    twist=a.y['chest_yaw']+a.pose_lead
    h=a.h
    left=a.y['hip_yaw']+a.extra_yaw
    z=a.y['hip_roll']+a.extra_roll
    lean=.84*a.y['side_bend']+a.extra_side
    roll=a.y['chest_roll']+a.tilt_corr
    back=ry(h+mix(left,twist,.61))@xyz(offset,0,limit((-lean-.49*z)/.51,-.48,.48))
    r[2]=blend(r[2],back,w[:,0]*.92)
    r[3]=blend(r[3],ry(h+.94*twist)@xyz(a.lean_rib,0,.74*roll-.18*lean),w[:,0]*.83)
    for j,s in [(6,-1),(32,1)]:
        r[j]=blend(r[j],ry(h+twist-.015*s)@xyz(a.lean_rib,0,roll),w[:,0]*.83)
    # Keep attention on the continuation of the path and soften neck at lift.
    neck=ry(h+.89*a.gaze_lead+twist*.25)@xyz(.45*a.lean_rib+.018,0,.34*roll)
    r[4]=blend(r[4],neck,w[:,0]*.75)


def blend_stance(a,f,event,spot,yaw0,mask,s):
    """Replace the stance shoe and its neighbouring free swing in one solve.
    k is a command-independent contact index on the global clock.
    """
    d=event.D;first=s==event.s
    init=event.way>0
    high=event.drive
    act=event.M;walk=event.walk
    u='r' if first else 'l'
    goal=spot+a.t[:,None]*0.
    lift=roll=toe=0.;heading=a.q0+yaw0
    grounded=a.one.copy()
    if init and first or (not init and not first):
        # The first free step and last short follow step have a single fixed
        # neighboring contact. An identical clock works with a mirrored lead.
        moment=event.k+(.39 if init else -.615)
        anchor=a.eu([moment],f['anchor'])[0]
        heading1=a.eu([moment],f['yaw'])[0]
        if init:
            start=-1.035+.081*high;end=-.044+.134*high
            progress=mix(walk['progress'],smoother(d,start,end),high)
            progress=limit(progress,.0,1.,.005)*ease(progress,.0,.052)
            progress=mix(progress,1.,ease(d,-.113,.1))
            x=progress
            mixw=mask*(1.-ease(d,.167,.452))
            travel=(anchor-spot)*x[:,None]
            swing=ease(d,-1.28,-.66)*(1-ease(d,-.08,.177))
            roll=mix(walk['rtoe'],act['r_footp'],high)*swing
            toe=roll*(.49+.13*high)
            loft=mix(walk['flight'],act['r_h'],high)*swing
            transit=.082
        else:
            start=-.188+.018*high;end=.968-.016*high
            progress=mix(walk['progress'],smoother(d,start,end),high)
            progress=progress*ease(progress,.0,.052)
            progress=mix(progress,1.,ease(progress,.82,.992))
            progress=mix(progress,1.,ease(d,.64,1.04))
            x=1.-progress
            mixw=mask*ease(d,-.69,-.39)
            travel=(anchor-spot)*x[:,None]
            swing=ease(d,-.47,-.027)*(1-ease(d,.64,1.14))
            roll=mix(walk['ltoe'],act['l_footp']*.843,high)*swing
            toe=roll*(.62+.12*high)
            loft=mix(walk['flight'],act['l_h'],high)*swing
            transit=.059
        flex=4.*x*(1-x)
        loft=limit(loft,.0,.13,.003)*ease(flex,.0,.124)
        lift=mix(loft,transit*flex,.43*high)
        lift=np.maximum(.022*flex,lift)
        clearance=(.016+high*.008)*ease(flex,.011,.231)
        lift+=.0032*np.logaddexp(0.,(clearance-lift)/.0032)*ease(flex,.0,.022)
        heading=mix(yaw0,heading1,x)+.034*s*flex
        grounded=1.-ease(flex,.012,.192)
        goal=goal+travel+mv(ry(heading),V(s*.025*flex,0,0))
    elif init:
        # Rear support rotates over its ball. Wait until the loaded shoe
        # has rolled forward to hand it off to the first free running swing.
        mixw=mask*(1.-ease(d,-.094+.12*(1-high),.591+.126*(1-high)))
        roll=mix(walk['ltoe'],act['l_footp'],high)*ease(d,-.899,-.11)
        toe=roll*(.109+.205*ease(d,-.25,.16))
        lift=np.maximum(0.,mix(walk['lift_l'],act['l_h'],high))*ease(d,-.134,.242)
    else:
        # Front braking shoe. Move into a fixed support, then remain there
        # through the brief recovery. A backward pitch contacts at the heel.
        mixw=mask*ease(d,-.615,-.018)
        roll=mix(walk['rtoe'],act['r_footp'],high)*(1-ease(d,.006,.246))
        toe=roll*.82
        lift=np.maximum(.0,mix(walk['lift_r'],act['r_h'],high))*(1-ease(d,-.42,-.016))
    h,z=rocker(roll,toe)
    ank=goal+mv(ry(heading),V(0,0,z))
    ank[:,1]=lift+h
    f['ank']=mix(f['ank'],ank,mixw[:,None])
    f['explicit']=np.maximum(f.get('explicit',0.),mixw)
    f['p']=mix(f['p'],roll,mixw)
    f['toe']=mix(f['toe'],toe,mixw)
    f['yaw']=mix(f['yaw'],heading,mixw)
    f['lift']=mix(f['lift'],lift,mixw)
    f['lock']=mix(f['lock'],grounded,mixw)
    f['pole']=mix(f['pole'],.091*s,mixw)
    return mixw

def shoe(a,s):
    f=foot_plan(a,s)
    f['explicit']=a.q0.copy()
    # Adjust swing and contact together. A planted foot uses one constant
    # spatial correction evaluated at its own load centre.
    origin=a.phi-f['phase']
    stamp=origin+.18
    shift=mv(a.R,V(0,0,a.forward_support))
    fixed=a.at(shift,stamp)
    f['ank']+=mix(shift,fixed,f['lock'][:,None])
    f['anchor']+=fixed
    f['anchor'][:,1]=0.
    for st in a.stops:
        d=st.breakin;g=st.launch
        mark=st.pos+ry(st.h)@np.array([s*.5*st.width,0.,-.038+s*st.sign*.5*st.bias])
        yaw0=st.h+.111*s-.038*st.sign
        # The two operators overlap only while both are exactly the shared
        # footprint. Otherwise even a 15% residual of the old running cycle
        # creates a ghost step in the middle of a quick restart.
        body=1.-ease(g,-1.49,-1.15)
        rear=ease(d,1.04,1.407)
        if st.before:
            e=st.before
            blend_stance(a,f,e,mark,yaw0,body,s)
        if st.after:
            e=st.after
            blend_stance(a,f,e,mark,yaw0,rear,s)
        # Before leaving, and once settled, use the same non-periodic
        # stance field that generated the quiet body.
        inside=ease(d,-.96,1.22)*(1-ease(g,-1.18,.63))
        knee=a.rest_signal[('r' if s>0 else 'l')+'_knee']
        if hasattr(st,'engage'):
            bias=.924+.196*s*st.sign*(1-2.*ease(d,.51,2.52))
            knee=mix(knee,bias,st.engage)
        f['bend']=mix(f['bend'],knee,inside)
        for e in (st.before,st.after):
            if e is None:continue
            i='r' if e.s==s else 'l'
            onset=e.way>0
            v=e.D
            m=ease(v,-1.46 if onset else -1.63,-.73 if onset else -.68)
            m*=1-ease(v,.21 if onset else .63,1.24 if onset else 1.63)
            y=mix(e.walk[i+'knee'],e.M[i+'_knee'],e.drive)
            w0=.80 if e.drive>.5 else .93
            f['bend']=mix(f['bend'],y,m*w0)
    f['ank']=smooth(f['ank'],.014*a.p.hz)
    f['p']=smooth(f['p'],.011*a.p.hz)
    f['toe']=smooth(f['toe'],.012*a.p.hz)
    f['bend']=smooth(f['bend'],.014*a.p.hz)
    return f

def finish(a):
    feet=[shoe(a,s)for s in (-1,1)]
    r={0:np.broadcast_to(ID,(len(a.t),3,3)),1:straight_hip(a)}
    vertical(a,feet,r[1])
    # Bias the mean, keep the phase-dependent compression and flight.
    mean=smooth(a.y_info['desired'],a.p.hz*.108)
    aim=.885-a.low_hip
    a.y_info['desired']+=a.lean_w*limit(aim-mean,-.089,.082,.016)*.63
    joint_solve(a,feet,r[1])
    solve_legs(a,feet,r)
    a.feet=feet
    torso(a,r)
    response(a,r)
    arms(a,r)
    a.world=r
    return fixq(from_world(a.root,r)[a.window].copy())

