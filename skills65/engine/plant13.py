"""World-space support for a sharp change of course. This module generates
new footprints from the incoming and outgoing velocities, not from sampled data."""
from cut13 import *
def support(a,f,amplitude=1.):
    d=a.cut;q=a.request;sg=f['s'];n=q.hz;u=d.u
    local=f['phase']
    footpoint=a.phi-local+.19
    hit=a.at(u,footpoint)
    # A force direction in the floor, obtained from the difference
    # between the entering and leaving momentum. It remains defined
    # at an exact reversal even when the velocity is zero.
    drive0=np.array([.0,.0,q.speed])
    drive1=ry(d.curve)@np.array([.0,.0,q.exit])
    push=unit(drive0-drive1)
    peel=smoother(local,-.224,.026)*(1.-smoother(local,.315,.684))
    offset=.071+.161*d.fast+.076*d.sharp
    offset*=q.drive*(.653+.372*d.steer)*amplitude
    # Outer foot carries more lateral load when a second step follows
    # very quickly. Antecedent and outgoing steps also absorb some load.
    effort=1. if sg==d.land else .84
    target=offset*effort*np.exp(-.5*((hit+.062)/(.276+.049*d.sharp))**2)
    outward=(.046+.047*d.sharp)*d.load*np.exp(-.5*((hit+.107)/.302)**2)
    alter=push*target[:,None]+mv(ry(a.at(a.h,footpoint)),EX)*(sg*outward)[:,None]
    shift=alter*peel[:,None]
    # The flying leg folds under the pelvis prior to changing sides.
    # Dampen the linear forward reach of a full running stride at the apex.
    compression=(.236+.428*d.sharp)*d.body
    h0,r0=rocker(f['p'],f['toe'])
    anchor=f['ank']-V(np.sin(f['yaw'])*r0,h0,np.cos(f['yaw'])*r0)
    ankle=mv(tr(a.R),anchor-a.root)
    recover=(1.-smoother(f['lock'],.0,.937))*d.body
    press=(1.-peel)*compression
    # Yaw remains constant through the flat plant, starts to rotate as
    # the heel leaves and finally follows the pelvis on release.
    pivot_heading=a.at(a.h,footpoint)
    twist=pivot_heading-a.h
    smooth_lock=smoother(local,-.185,.046)*(1.-smoother(local,.297,.65))
    lock=mix(f['lock'],smooth_lock,d.active*.843)
    splay=limit(f['yaw']-a.h-f['lock']*twist,-.17,.171,.011)
    splay=mix(splay,sg*.085,lock)
    angle0=a.h+splay+lock*twist
    f['yaw']=mix(f['yaw'],angle0,d.active)
    f['pole']+=d.body*(.696*(f['yaw']-a.h)-.42*f['pole']+.101*sg)
    # Arc away from the support shin while the leg flies through.
    broad=.075+.043*d.sharp
    arc=sg*recover*broad*ease(f['lift'],.009,.094)
    anchor+=shift+mv(a.R,V(arc,u*.0,-.41*ankle[:,2]*press))
    f['anchor']+=alter
    f['lift']*=1.-compression
    cap=.046+.031*d.fast
    f['lift']+=.023*recover*ease(f['lift'],.006,.072)
    f['explicit']=.672*d.active
    f['p']*=1.-.203*d.body
    f['toe']*=1.-.246*d.body
    hh,z=rocker(f['p'],f['toe'])
    anchor[:,1]=mix(anchor[:,1],f['lift'],d.active)
    f['ank']=anchor+V(z*np.sin(f['yaw']),hh,z*np.cos(f['yaw']))
    f['push']=target;f['time']=hit;f['release13']=recover

def clear_swing(a,feet):
    w=a.window;n=a.p.hz;d=a.cut
    # Move only the free foot around its neighbour if they would share
    # the same space at mid-swing. Keep the pivot stationary.
    for _ in range(2):
        delta=mv(tr(a.R),feet[1]['ank']-feet[0]['ank'])
        risk=np.exp(-np.minimum(35,(delta[:,2]/.207)**4+(delta[:,1]/.319)**4))
        gap=(.121+.016*d.body)*risk-delta[:,0]
        need=.009*np.logaddexp(0.,gap/.009)*d.active*risk
        if np.max(need[w])<.002:return
        locks=[f['release13']**1.2 for f in feet]
        for k,f in enumerate(feet):
            correction=np.minimum(.118,need*locks[k]/np.maximum(.12,locks[0]+locks[1]))
            f['ank']+=a.R[:,:,0]*(f['s']*smooth(correction,.042*n)*(1.-f['lock']))[:,None]
def suit(a,r,feet):
    n=a.p.hz;d=a.cut;u=d.u;h=a.h
    # Vertical anticipation is based on both possible knee lengths,
    # then fed into the same simultaneous solver as the rest of the run.
    ref=a.y_info['desired']
    top=a.y_info['top']
    breathing=ref-smooth(ref,n*.128)
    target=.841-.037*d.fast-d.dip+.356*breathing
    desired=mix(ref,target,d.active)
    excess=.006*np.logaddexp(0.,(desired-top+.009)/.006)
    loss=np.maximum(smooth(excess,n*.073),excess*.856)
    desired-=loss*d.active
    desired=smooth(desired,n*.019)
    a.y_info['desired']=mix(ref,desired,d.active)
    pos=a.root.copy();pos[:,1]=a.y_info['desired']
    for j,f in zip((69,83),feet):
        hpos=pos+mv(r[1],L[j]);gap=f['ank']-hpos
        A=length(L[j+1]);B=length(L[j+2])
        bend=np.arccos(np.clip((dot(gap,gap)-A*A-B*B)/(2.*A*B),-.911,.986))
        safe=smooth(bend,n*.034)
        f['bend']=mix(f['bend'],.397*bend+.603*safe,d.active*.989)
    joint_solve(a,feet,r[1])
def shoulder(a,r,weight):
    d=a.cut;u=d.u
    side=d.side
    roll=-.34*d.lateral+.33*a.y['hip_roll']
    head=limit(.242*d.forward+.035+.017*np.sin(12.*u),-.148,.216,.018)
    # The weight transfer can lead the trunk. Avoid pulling the neck
    # backwards when the centre-of-mass path reverses.
    target=spine(a.h,d.forward,d.incline,.392*a.y['hip_yaw'],
        d.rib-a.h+.421*a.y['chest_yaw'],roll,d.roll+.302*a.y['chest_roll'],d.lateral,
        view=head,gaze=d.neck-a.h,head_roll=-.285*d.lateral)
    for j,v in target.items():
        if j==1:continue
        r[j]=blend(r[j],v,weight)
def guard(a,r,j,s,high,low,lat,out,ray):
    d=a.cut
    side=1 if s!=d.side else -1;u=d.u;w=d.body*d.load
    press=smoother(u,-.64,-.231)*(1.-smoother(u,-.024,.291))
    widen=side*press*.108+.117*w
    lat=lat+.165*w+widen*w
    out=out+.134*w-.092*press*w*side
    return lat,out
def pump(a):
    d=a.cut;w=d.body
    for side in (-1,1):
        outside=side!=d.side
        k='l_'if side<0 else'r_'
        aim=d.open('extElbow'if outside else'intElbow')
        high=a.y[k+'up_arm'];low=a.y[k+'fore']
        pulse=np.exp(-((d.u+.103)/.25)**2)
        throw=(-1. if outside else 1.)
        fresh=.743*high-.098-.16*d.sharp+.262*throw*pulse
        elbow=limit(.674*(low-high)+.326*aim,1.04,1.927,.076)
        a.y[k+'up_arm']=mix(high,fresh,w)
        a.y[k+'fore']=mix(low,fresh+elbow,w)
    a.arm_guard=guard
def emit(a,load=1.):
    q=a.request;d=a.cut
    r={0:np.broadcast_to(ID,(len(a.t),3,3)),1:straight_hip(a)}
    rp=ry(a.h+.392*a.y['hip_yaw'])@xyz(d.incline,.0,-.34*d.lateral+.33*a.y['hip_roll'])
    r[1]=blend(r[1],rp,d.active)
    feet=[foot_plan(a,s)for s in (-1,1)]
    for f in feet:support(a,f,load)
    clear_swing(a,feet)
    vertical(a,feet,r[1])
    suit(a,r,feet)
    solve_legs(a,feet,r)
    a.feet=feet
    torso(a,r)
    shoulder(a,r,d.active)
    pump(a)
    arms(a,r)
    a.world=r
    x=fixq(from_world(a.root,r)[a.window].copy())
    if q.alignment:
        from action12 import orient_world
        x=orient_world(x,q.alignment)
    if not np.isfinite(x).all():raise ArithmeticError('Nonfinite redirect')
    # Retain the actual touchdown and release in the display markers.
    f=feet[0 if d.land<0 else 1]
    z=(f['lock']>.658)&(abs(d.u+.045)<.285)
    if z.any():
        candidates=np.where(z)[0]
        pivot=candidates[np.argmin(abs(d.u[candidates]+.046))]
        ix=pivot
        while ix>0 and f['lock'][ix-1]>.658:ix-=1
        a.events[1][1]=float(a.t[ix])
    return x
def redirect(params=None,debug=False,*,model=None):
    q=Redirect(**params)if isinstance(params,dict)else params or Redirect()
    a=create(q,model)
    x=emit(a)
    return (x,a)if debug else x
