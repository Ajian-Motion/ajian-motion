"""Ground-to-bench carry. Effort is a continuous parameter, never kilograms.
The model files contain aggregate response scalars, no skeleton timelines.
"""
import os
from pathlib import Path
import frame_freight13 as F
from entry_smoothload13 import settings,correction
from entry_stacked_tray13 import departing
from support_arc13 import support_arc
from carry_room13 import furnish,fruit_caddy
from objects12 import object_tracks,box
from kin12 import *
from dataclasses import replace
from types import SimpleNamespace as NS
def reaction(p,coeff=None):
    if coeff is None:
        with np.load(Path(os.environ['AM12_MODELS'])/'I13/response.npz') as f:coeff=dict(f)
    low=coeff['low'];e=p.load;h=p.height+p.size*p.grip
    pitch,distance=np.array([1.,e-.5,h-.73,(e-.5)*(h-.73)])@coeff['steady']
    q=mix(low[0],low[1],e)
    # Treat height as a confounder. A low handle on an empty box still
    # requires the knees to bend and the hands to reach the ground.
    hgoal=q[1]+.75*(h-q[0])
    return NS(hip=hgoal,knee=q[2],reach=q[3],lag=q[5]-q[4],spine=q[6]-q[4],
        steady=.64*q[7]+.36*pitch,carry=.59*q[8]+.41*distance,intensity=e,clock=q[4])
def prep(a,d,g):
    b=a.stations[0];p=a.p;e=d.intensity;u=b.u
    # Keep the ground contact at zero. Share preparation between legs
    # and upper body without delaying the planted foot during the lift.
    k=np.argmin(abs(u)); now=(a.root[:,1]+b.root[:,1])[k]
    support=smoother(u,-.465,-.06)*(1.-smoother(u,.135,.64))
    settle=smoother(u,-.42,.027)*(1.-smoother(u,.047,.436))
    push=float(np.clip(d.hip-now,-.022,.077))
    b.root[:,1]+=g*support*(.76*push-.009*e*settle)
    b.root[:,2]+=g*support*(.009+.014*e)
    # A sharper fold is possible at light effort. Let the chest lead
    # the end of the rise when both legs are heavily flexed.
    b.bend+=g*support*((1.-e)*.038-e*.012)
    b.bend-=g*(.024+.064*e)*smoother(u,.065,.378)*(1.-smoother(u,.436,.764))
    # Slow the beginning of a loaded extension, without a static hold.
    # Strip out the carried pelvis velocity from the temporal warp.
    goal=.047*(e-.44)+.54*(d.clock-.389)
    rate=np.clip(goal,-.045,.061)
    tau=u-rate*smoother(u,-.20,.134)*(1.-smoother(u,.43,.845))*g
    b.u=tau
    b.f=F.lift_motion(tau,b.height,e)
    for name in ('bend','az','active','side','yaw'):
        v=getattr(b,name);setattr(b,name,np.interp(tau,u,v))
    b.root=np.column_stack([np.interp(tau,u,v)for v in b.root.T])
def adjust(a,d,g):
    p=a.p;t=a.t;e=p.load;u=a.stations[0].u
    leave=(a.u-t)*a.fast
    steady=smoother(u,.215,.759)*smoother(leave,.26,.927)
    take=ease(u,.012,.242)*(1.-smoother(u,.332,.766))
    # Limit the forward detour according to the knee envelope, not the
    # amount of time for which the object has been airborne.
    pos=mv(ry(-a.h),a.itemCenter-a.root)
    depth=p.depth
    guard=.50*(depth-.321)
    near=d.carry+.035+guard+.10*(p.width-.428)-.016*e
    near=np.clip(near,.5*depth+.115,.39)
    # The two knees may pass the bottom corners at different instants.
    kneeZ=np.maximum(*[mv(ry(-a.h),F.estimate(a.root,a.r,j)-a.root)[:,2]for j in (70,84)])
    path=d.reach+guard+.018-(.035+.042*e)*ease(u,.132,.42)
    floor=a.itemCenter[:,1]-p.grip*p.size
    top=np.maximum(*[F.estimate(a.root,a.r,j)[:,1]for j in (70,84)])
    room=(1.-ease(floor-top,-.071,.055))
    safe_target=np.maximum(path,np.minimum(.585,kneeZ+.5*depth+.032)*room)
    newdepth=mix(pos[:,2],safe_target,.876*take)
    newdepth=mix(newdepth,near+.23*(pos[:,2]-.325),steady)
    delta=newdepth-pos[:,2]
    a.itemCenter+=mv(ry(a.h),V(a.zero,a.zero,g*delta))
    # Move the torso toward the reference support envelope and release
    # the lean gradually through the first step and turn.
    sh=(F.estimate(a.root,a.r,7)+F.estimate(a.root,a.r,33))*.5-a.root
    fd=mv(ry(-a.h),sh)
    tilt=np.arctan2(fd[:,2],fd[:,1])
    ctrl=d.steady*RAD
    current=np.median(tilt[(u>.79)&(u<1.14)])
    bias=float(np.clip(ctrl-current,-.23,.084))
    recovery=smoother(u,.178,.777)*(1.-.33*smoother(u,.875,1.52))*smoother(leave,.317,.973)
    steady_pitch=g*bias*recovery
    # Keep the upper body and hands aligned through the weight transfer.
    for j,strength in [(1,.587),(2,1.04),(3,1.26),(6,1.06),(32,1.06)]:
        a.r[j]=ry(a.h)@xyz(steady_pitch*strength)@ry(-a.h)@a.r[j]
    a.lean+=steady_pitch
    a.root+=mv(ry(a.h),V(a.zero,.009*e*steady,-.115*steady_pitch))
    a.cost+=F.with_legs(a,a.root)
def appearance(p,contents):
    if contents=='fruit':return fruit_caddy(p)
    if contents not in ('hollow','dense','plain'):raise ValueError('Unknown cargo')
    # Keep wall, footprint, handhold and underside identical for all three.
    parts=fruit_caddy(p)[:51]
    if contents=='dense':
        for i in range(3):
            w=(p.width-.054)/3
            h=p.size*.845
            parts.append(box([(i-1)*(w+.004),h/2+.014-p.size*p.grip,0],[w,h,p.depth-.052],[.326,.399,.437]))
            for j in (-1,1):
                parts.append(box([(i-1)*(w+.004),h+.014-p.size*p.grip,j*.068],[w-.014,.003,.019],[.51,.594,.605]))
    return parts
def solve(cfg,coeff=None,weights=None,recovery=None,net=None):
    c=cfg.copy();g=c.pop('response_gain',1.);fill=c.pop('contents','plain')
    if not 0<=g<=1.15:raise ValueError('response_gain')
    opt,task=settings(c)
    for k in ('room','table','keep_end','round_table','carrier','steer','gap','support'):opt.pop(k,None)
    p=F.Freight(kind='box',**opt).closed()
    if not (p.finish=='put' and .0<=p.height<=.115 and .458<=p.destination<=.91 and not p.inbound and not p.take_inset and not p.put_inset and p.travel>0 and p.walk_off):
        raise ValueError('Expected a low box, carry and put-down followed by walking away')
    d=reaction(p,coeff)
    e=p.load
    p=replace(p,delay=p.delay+g*(.014+.127*e*e))
    turn,first=weights if weights is not None else (None,None)
    a=F.transport_clock(p)
    F.plan_steps(a,turn,lambda b,w:F.outshift(b,w,first))
    F.assist(a,.183,1.432,.017);F.heel_ready(a,None,'same');F.stable_turn(a)
    if g:prep(a,d,g)
    F.moving_support(a)
    F.load_path(a)
    F.take_weight(a,1.)
    if g:adjust(a,d,g)
    F.confer(a);F.gaze(a);F.brace_arms(a);F.stage(a)
    F.clean_release(a,turn,first,egress=departing)
    F.stage(a)
    if p.release:F.turn_out(a,recovery,.917*p.release,.431,10.,.0,False,1.)
    F.leave_arms(a,.89)
    F.refresh_tables(a);F.events(a)
    a.events+=[['转身离开',float(a.leave.t+a.leave.b.launch[0].peak)],['下一步',float(a.leave.t+a.leave.b.launch[1].peak)]]
    furnish(a,'fruit','bench')
    a.scene['objects'][0].update(name='搬运箱',blocks=appearance(p,fill))
    if task!='none':correction(a,task,net)
    support_arc(a,.57,.79,.4,.0)
    return fixq(from_world(a.root,a.r)),a
def solve_preset(mode,cfg):
    if mode!='LoadTransfer':raise ValueError('Expected LoadTransfer')
    x,a=solve(cfg)
    return x,object_tracks(a.scene,a.hz,len(x)),a.events
