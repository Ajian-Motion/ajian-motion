"""Whole-body response on the AC02 rig, solved from the coupled movement signals."""
from phase12 import *
from feet12 import legs
from kin12 import EX,EY,EZ,expv,rotvec
def ray(pitch,lateral):
    z=np.sqrt(np.maximum(.002,1.-lateral*lateral))
    return V(lateral,-z*np.cos(pitch),z*np.sin(pitch))
def arm_axis(v,rest,pitch,s,swivel=0):
    r=xyz(-pitch,-s*swivel,0)
    return align(mv(r,rest),v)@r
def hand_basis(s,tilt,abduct,twist):
    j=9 if s<0 else 35
    palm=.48*L[j+4]+.32*L[j+7]+.20*L[j+1]
    neutral=degrees(5.,-s*16.,-s*31.)
    rel=xyz(-tilt,0,0)@neutral
    along=ray(tilt,abduct*s)
    return expv(along*(-s*twist[:,None]))@align(mv(rel,palm),along)@rel
def fingers(r,w,s,grip,twist=0.):
    # Basis follows the palm. Use continuous metacarpal and phalangeal curls.
    across=unit(T[w+1]-T[w+10])
    forward=unit(T[w+4]-T[w])
    normal=unit(np.cross(across,forward))*(-s)
    for finger,j in enumerate([w+1,w+4,w+7,w+10]):
        axis=unit(np.cross(L[j+1],normal))
        weight=[.74,.87,1.07,1.23][finger]
        for i,amp in enumerate([.29,.79,.58]):
            angle=(grip*amp*weight+(.012 if i==0 else .036))
            q=expv(axis*angle[:,None])
            if i==0:q=q@expv(normal*((1.5-finger)*s*.051*(1-grip))[:,None])
            r[j+i]=r[par[j+i]]@q
    for i in range(3):
        j=w+13+i
        bend=(.28 if i==0 else .34 if i==1 else .25)*grip+.065
        r[j]=r[par[j]]@xyz(-bend*.55,s*bend*.5,-s*bend*.38)
def torso(a,r):
    p=a.p;f=a.y;s=a.runs
    breath=(np.sin(2*PI*(a.t/3.76+.15))+.29*np.sin(2*PI*a.t/1.93))*p.life
    balance=time_noise(a.t,a.seed,1.11,.96)*p.life
    fwd=f['pitch']*.73+RAD*(1.78+.28*breath)+a.extra_lean
    bend=f['side_bend']*.84+a.extra_side
    twist=f['chest_yaw']+a.pose_lead
    roll=f['chest_roll']*1.04+a.tilt_corr
    z0=f['hip_roll']+a.extra_roll
    y0=f['hip_yaw']+a.extra_yaw
    hip_forward=-.042+.146*s+a.add_hip_pitch
    # Mean displacement from pelvis through spine, then the ribcage.
    mid=limit((fwd-.51*hip_forward-.042)/.49,-.48,.58)
    midroll=limit((-bend-.49*z0)/.51,-.28,.28)
    if hasattr(a,'applied_bank'):
        amt=ease(abs(a.applied_bank),.034,.258)
        midroll=mix(midroll,limit((-bend-.53*z0)/.47,-.49,.49,.029),amt)
    chest=fwd*.62+RAD*(4.25+.48*breath)+.28*a.extra_lean
    if hasattr(a,'power'):
        from rush12 import upper
        fwd,mid,chest=upper(a,r,fwd,mid,chest,roll)
    r[2]=ry(a.h+mix(y0,twist,.61))@xyz(mid,0,midroll)
    r[3]=ry(a.h+twist*.91)@xyz(chest,0,roll*.76-bend*.22)
    # The head responds to the route and the trunk at different frequencies.
    neckx=f['neckx']
    nx=limit(-neckx*2.51,-.125,.125)
    turn=smooth(twist,.047*p.hz)*.33+(balance*.88)*RAD+a.gaze_lead
    gaze=balance*1.8*RAD+time_noise(a.t,a.seed,.74,.012)*p.life
    nod=fwd*.087+np.gradient(a.vertical,a.dt)*.071-.009*breath+.008*balance
    r[4]=ry(a.h+turn*.80+gaze*.36)@xyz(.24*chest+nod*.55+RAD*3.8,0,nx*.8-roll*.16)
    r[5]=ry(a.h+turn+gaze)@xyz(RAD*(1.1+s*1.88)+nod+a.eyes,0,nx*.26+.012*balance-bend*.12)
    if hasattr(a,'power'):
        from kin12 import blend
        power=a.power;d=a.sprint
        # Preserve the direction of attention as the torso lowers.
        drive=limit(d['head_pitch']*.237+.034,-.137,.303,.025)
        heading=a.h+a.gaze_lead+gaze*.66+.277*twist+.18*d['head_yaw']
        r[4]=blend(r[4],ry(heading*.80+(a.h*.20))@xyz(.62*chest+nod*.62,0,.51*roll),power)
        r[5]=blend(r[5],ry(heading)@xyz(drive+.39*nod+a.eyes,0,.34*roll+.22*d['head_roll']),power)
    if hasattr(a,'rest_signal'):
        s0=a.rest_signal
        ar=a.head_idle
        n=ry(a.h+.55*s0['head_yaw']+.51*a.gaze_lead)@xyz(s0['neck_pitch']*.7,0,s0['neck_roll']*.83)
        hd=ry(a.h+.82*s0['head_yaw']+a.gaze_lead)@xyz(s0['head_pitch']*.77+.019,0,s0['head_roll']*.8)
        r[4]=r[4]@expv(rotvec(tr(r[4])@n)*ar[:,None])
        r[5]=r[5]@expv(rotvec(tr(r[5])@hd)*ar[:,None])
    r[6]=ry(a.h+twist+.81*RAD)@xyz(chest,0,roll)
    r[32]=ry(a.h+twist-.81*RAD)@xyz(chest,0,roll)
def arms(a,r):
    run=a.runs;u=a.walkweight;life=a.p.life
    time=a.t
    field=getattr(a,'running_mode','raw')!='raw' and np.max(run)>0.
    if field:
        from run_wrist12 import pump_response,apply,blend
        amount=np.clip(run*a.armlife*(1.-getattr(a,'armrest',0.)),0.,1.)
    for s,j in [(-1,7),(1,33)]:
        f=lambda key:a.get(s,key)
        drift=time_noise(time,a.seed,.89,.018)*life
        swing=(a.p.arm-1)*a.walkweight
        angle=f('up_arm')+swing*(f('up_arm')+.073+.426*run)
        fore=f('fore')+swing*(f('fore')-.31-.81*run)
        body=a.upper_swing
        angle=angle-.013+.32*drift+body*.52
        fore=fore-.028+drift+body
        side=limit(f('out_arm')-.033,-.01,.53)
        side_low=limit(f('out_fore')-.016,-.50,.39)
        if field:
            high,low0=pump_response(a,s,angle,fore,side,side_low)
            if hasattr(a,'power'):
                rp=a.power
                high=mix(high,side,rp*.84)
                low0=mix(low0,side_low,rp*.88)
            side,side_low=high,low0
        # Preserve a relaxed elbow and hand-thigh clearance around mid-stance.
        passing=np.exp(-((angle*.54+fore*.46)/.36)**2)
        reach=side*length(L[j+1])+side_low*length(L[j+2])
        # Account for AC02's narrower ribcage and the hand sweeping beside a loaded hip.
        ahead=np.sin(angle)*length(L[j+1])+np.sin(fore)*length(L[j+2])
        alongside=np.exp(-((ahead-.008)/.105)**2)
        safe=(.055+.043*alongside)*(1.-run)+(.023+.074*(1.-ease(ahead,.004,.193)))*run
        if field:
            inner=ease(ahead,.115,.316)
            safe=mix(safe,.096-.172*inner,run)
        need=.007*np.logaddexp(0,(safe-reach)/.007)
        need=smooth(need,.036*a.p.hz)
        side+=need*.23/length(L[j+1])
        side_low+=need*.77/length(L[j+2])
        # Blend into the rest configuration if a footfall sequence is stopping.
        g=a.armlife
        angle=mix(-.104+.24*drift,angle,g)
        fore=mix(.206+drift*.55,fore,g)
        side=mix(.184,side,g);side_low=mix(.182,side_low,g)
        if hasattr(a,'rest_signal'):
            rest=a.rest_signal
            source='l_' if s<0 else 'r_'
            weight=a.armrest
            angle=mix(angle,rest[source+'ua']-.027,weight)
            fore=mix(fore,rest[source+'fore']-.047,weight)
            side=mix(side,rest[source+'out']+.006,weight)
            side_low=mix(side_low,rest[source+'spread']+.037,weight)
            reserve=side*length(L[j+1])+side_low*length(L[j+2])
            avoid=.007*np.logaddexp(0,(.093-s*a.sway*.225-reserve)/.007)*weight
            side+=avoid*.334/length(L[j+1]);side_low+=avoid*.666/length(L[j+2])
        if hasattr(a,'i_start'):
            u=a.tau;d=u-a.n
            init=a.i_start;halt=a.i_stop
            on=('r'if s==a.first_sign else 'l');off=('r'if s==a.last_sign else 'l')
            warm=ease(u,-1.25,-.49)*(1-ease(u,.18,1.27))
            recover=ease(d,-.34,.31)*(1-ease(d,1.23,2.37))
            # The hand on the first stepping side lags behind the chest. On
            # settling the forearm continues through a smaller return arc.
            strength=.69-.30*run
            angle=mix(angle,init[on+'upper']-.024,warm*strength)
            fore=mix(fore,init[on+'fore']-.096,warm*strength)
            angle=mix(angle,halt[off+'upper']-.024,recover*strength)
            fore=mix(fore,halt[off+'fore']-.082,recover*strength)
        if getattr(a,'side_move',False):
            # The knee of the opening leg moves under the hand. Let the
            # upper arm anticipate the new thigh position, the wrist trails.
            leg=69 if s<0 else 83
            thigh=mv(tr(a.R)@r[leg],L[leg+1])
            out=smooth(.010*np.logaddexp(0,(s*thigh[:,0]-.015)/.010),a.p.hz*.083)
            keep=.032*np.tanh(out/.057)+.11*out
            side+=a.shift(keep,.078)*.67/length(L[j+1])
            side_low+=a.shift(keep,-.025)*.55/length(L[j+2])
            fore-=s*a.shift(np.gradient(out,a.dt),-.075)*.081
        if hasattr(a,'arm_guard'):
            side,side_low=a.arm_guard(a,r,j,s,angle,fore,side,side_low,ray)
        arm=ray(angle,side*s);low=ray(fore,side_low*s)
        ref=ry(a.h+a.arms_turn) if hasattr(a,'arms_turn') else a.R
        if hasattr(a,'arm_bank'):
            relative=tr(a.R)@ref
            ref=a.R@xyz(0,0,-a.arm_bank)@relative
        r[j]=ref@arm_axis(arm,L[j+1],angle,s,.19+.061*run)
        r[j+1]=ref@arm_axis(low,L[j+2],fore,s,.263+.091*run)
        palm=a.shift(fore,-.024-.011*run)-RAD*(5.8+.9*s)+drift*.4
        twist=(.13+.066*run)*np.sin(fore)-.106*angle-.428*run-.075+drift*1.10
        r[j+2]=ref@hand_basis(s,palm,.67*side_low+.034*passing,twist)
        curl=.342+.482*run+.028*s*np.sin(.5+1.45*time)*life+.037*np.sin(angle)
        if field:
            digits=apply(a,r,j,s,arm,low,ref,angle,fore,amount)
        fingers(r,j+2,s,curl)
        if field:
            w=j+2
            ori=np.stack([tr(r[par[bone]])@r[bone] for bone in range(w+1,w+16)],1)
            local=blend(ori,digits,amount[:,None])
            for ix,b in enumerate(range(w+1,w+16)):
                r[b]=r[par[b]]@local[:,ix]
def render(a):
    r=legs(a)
    torso(a,r)
    arms(a,r)
    a.world=r
    x=from_world(a.root,r)
    return fixq(x[a.window].copy())
def solve(cfg,debug=False):
    if isinstance(cfg,dict):cfg=Walk(**cfg)
    timeline=Timeline(cfg)
    a=render(timeline)
    return (a,timeline)if debug else a
