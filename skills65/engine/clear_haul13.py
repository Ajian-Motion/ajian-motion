"""I9 | Step out of the reach, flow back to walking.
Use the current support at release as the entry constraint. The turn
field supplies the lead of the head and thorax; fingers leave the rail
on the existing object clock. No body frames are supplied by a caller.
"""
from freight13 import *
from shift_frame13 import outshift
from exit_flow13 import assist
from swing_load13 import heel_ready
from carry_balance13 import stable_turn
from pass_by12 import track_blend
def exit_clock(a,turn,first,egress=None):
    q=a.p;h=a.hz;angle=q.leave_turn
    # Split the tightest reversals across a directional step and the
    # following free step. A right-angle departure needs no extra curve.
    start_angle=np.clip(angle,-121.,121.)
    close=angle-start_angle
    route=()if abs(close)<.001 else ((.0,.0),(.156,.473*close),(.343,.937*close),(.439,close),(1.,close))
    back=.0
    if egress is not None:start_angle,route,back=egress(a,start_angle,route)
    p=Freight(height=-1.,finish='hold',speed=q.leave_speed,lead='auto',
             seed=q.seed+4477,hz=q.hz,before=.521,after=q.after,load=.0,width=.279,
             life=q.life,travel=q.walk_off,departure=start_angle,bends=route,pace=q.pace)
    b=transport_clock(p.closed())
    k=int(np.clip(round((a.u+.045/a.fast)*h),0,len(a.t)-1))
    face=a.h[k]
    room=ry(face)
    anchor=a.root[k].copy();anchor[1]=.0
    # The horizontal pivot is measured from the balls of the feet. A
    # forward lunge does not carry its full bias into the departing stride.
    feet=(ball(a.feet[0])[k]+ball(a.feet[1])[k])*.5
    rear=feet*V(1.,.0,1.)-mv(room,EZ)*.115
    low=(1.-ease(a.goal,.324,.818))if a.put else 0.
    anchor=mix(anchor,rear,.55+.124*low)
    stance=[]
    for f in a.feet:
        stance.append(dict(ank=mv(room.T,f['ank'][k]-anchor),p=f['p'][k],toe=f['toe'][k],
                  yaw=wrap(f['yaw'][k]-face),pole=wrap(f['pole'][k]-face)))
    plan_steps(b,turn,lambda m,v:outshift(m,v,first)-back*EZ,stance)
    assist(b,.183,1.432,.017);heel_ready(b,None,'same')
    stable_turn(b)
    touch=.719+.182*low+.049*q.load
    lag=float(np.clip(touch/a.fast,.592,1.076))
    t0=round((a.u+lag-b.launch[0].peak)*h)
    return NS(b=b,k=k,face=face,room=room,origin=anchor,i=t0,t=t0/h,low=low,lag=lag)
def extend_state(a,plan):
    b=plan.b;n0=len(a.t);n=plan.i+len(b.t)
    assert n>n0
    idx=np.minimum(np.arange(n),n0-1)
    src=np.clip(np.arange(n)-plan.i,0,len(b.t)-1)
    def extend0(u):
        if isinstance(u,np.ndarray)and u.ndim>0 and len(u)==n0:return u[idx]
        return u
    def delay(obj):
        for k,u in list(vars(obj).items()):
            if isinstance(u,np.ndarray):setattr(obj,k,extend0(u))
    delay(a)
    a.t=np.arange(n)/float(a.hz)
    for part in (a.r,a.pre,*a.feet):
        for k,v in list(part.items()):part[k]=extend0(v)
    for hand in a.hands.values():
        delay(hand)
        if hasattr(hand,'profile'):delay(hand.profile)
    return src
def clean_release(a,turn,first,egress=None):
    p=a.p
    if not p.walk_off:return
    leave=exit_clock(a,turn,first,egress)
    follow=leave.b;z=extend_state(a,leave)
    h=a.hz;t=a.t;u=(t-a.u)*a.fast
    low=leave.low;root=leave.origin;rot=leave.room
    # Keep shoulder motion continuous through release and supervise the
    # first weight transfer. The plateau at u<=0 includes the last grip.
    torso=smoother(u,.165,.79+.153*low)
    trunk=smoother(u,.074,.696+.223*low)
    need=leave.t+follow.launch[0].peak
    turn_gate=smoother(t,a.u+.108/a.fast,need+.037)
    face=leave.face+follow.h[z]
    a.h=mix(a.h,face,turn_gate)
    # Keep the grip before u=0 and let the body move away before both
    # arms have fully returned to a free gait.
    before=a.r.copy()
    fixed_root=a.root.copy()
    for j in a.r:
        if j==0 or j>=69:continue
        target=follow.pre[j][z]
        if j>=7 and j!=32:
            parent=par[j]
            base=tr(before[parent])@before[j]
            rel=tr(follow.pre[parent][z])@target
            active=smoother(u,.229-.027*(j in (7,33)),.872+.081*low)
            if j in (8,9,34,35):
                rel1=track_blend(base,rel,active,int(np.argmin(abs(u-.546))))
            else:rel1=blend(base,rel,active)
            a.r[j]=a.r[parent]@rel1
        else:
            drive=trunk if j in (1,2)else torso
            if j in (4,5):
                drive=smoother(u,.049,.662+.204*low)
            aligned=rot@target
            center=int(np.argmin(abs(u-.498)))
            a.r[j]=track_blend(before[j],aligned,drive,center)
    base=root+mv(rot,follow.root[z])
    approach=smoother(u,.071,.676+.188*low)
    horizontal=smoother(t,a.u+.057/a.fast,need-.041)
    body=combine(a.root,base,horizontal)
    body[:,1]=mix(a.root[:,1],base[:,1],approach)
    a.root=body
    for f,g in zip(a.feet,follow.feet):
        old=ball(f)
        point=root+mv(rot,ball(g)[z])
        # The pose resolver had been about to step back after setting
        # the load down. Replace that recovery with the new departure.
        sw=smoother(u,.025,.183)
        for k in ('p','toe','yaw','pole'):
            value=g[k][z]
            if k in ('yaw','pole'):
                value=leave.face+value
                value+=2.*PI*round(float(f[k][leave.k]-value[leave.k])/(2.*PI))
            f[k]=mix(f[k],value,sw)
        place_ankle(f,combine(old,point,sw))
    # Solve finally only after its preceding constraints have been applied.
    old_root=a.root.copy()
    old_r=a.r.copy()
    a.cost+=with_legs(a,a.root)
    protected=smoother(u,.018,.181)
    a.root=combine(old_root,a.root,protected)
    for j in (69,70,71,72,83,84,85,86):
        a.r[j]=blend(old_r[j],a.r[j],protected)
    # Preserve the exact previous prefix, including the hand-off frame.
    pinned=t<=a.u
    a.root[pinned]=fixed_root[pinned]
    for j in a.r:
        if j:a.r[j][pinned]=before[j][pinned]
    a.leave=leave
