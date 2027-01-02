"""Reach ahead, behind or sideways without restarting locomotion.
Coordinate convention: +Y up, +Z forward, +1 the actor's right arm.
The trained field supplies posture. A separate transition planner chooses
nearby takeoff/recovery frames. The callers may subsequently fit a prop.
"""
from dataclasses import dataclass
from types import SimpleNamespace as Record
import numpy as np
from am import (RAD, HZ, L, EY, EX, EZ, angle, length, unit, dot, cross, mv, tr, ry, xyz, align, blend,
                smooth, expv, set_world_parent, arr, fk, generate, body12, reach12, brace12)
from control import Actor
from reach_context import context,inputs,summarize,wrapped
import reach_basis as rb
from reach_transition import schedule,smooth5

def unbend(upper,lower,flex):
    up=unit(upper);low=unit(lower)
    # The averaged bending plane is more reliable than the norm of the averaged endpoint.
    h=low-up*dot(low,up)[:,None];r=length(h)
    base=np.arctan2(r,dot(up,low))
    alpha=.66*smooth5((r-.046)/.128)
    phi=np.clip((1.-alpha)*base+alpha*flex,.102,2.423)
    low=unit(np.cos(phi)[:,None]*up+np.sin(phi)[:,None]*unit(h))
    return up,low
def sat(x,k):return k*np.tanh(x/k)
@dataclass(frozen=True)
class Reach:
    side:int=1
    toward:float=1.
    begin:float=None
    end:float=None
    model:str='shared'
    timing:str='polar'
    strength:float=1.
    trunk:float=.901
    gaze:float=.48
    free:float=.462
    relax:float=.154
    clearance:float=.094
    palm:str='in'
    open_hand:float=.712
    coupling:str='legacy'
    def check(self):
        if self.coupling not in ('legacy','attached'):raise ValueError('free arm transport')
        if self.side not in (-1,1):raise ValueError('side must be -1 or +1')
        if not -1.<=self.toward<=1.:raise ValueError('toward must lie in [-1,1]')
        for k in ('strength','trunk','gaze','free','relax','open_hand'):
            if not .0<=getattr(self,k)<=1.:raise ValueError(k+' is a fraction')
        if not 0.<=self.clearance<=.13:raise ValueError('invalid near-hip clearance')
        if self.palm not in ('in','down','back','keep'):raise ValueError('palm direction')
        return self

def _carrier(ray,B):
    # Use the direction across the lane to preserve roll while the incoming
    # swing and the new arm direction oppose each other. An instantaneous
    # shortest rotation is ill-conditioned for nearly antiparallel vectors.
    across=B[:,:,0]
    y=cross(ray,across)
    tiny=length(y)<.12
    if tiny.any():
        z=B[:,:,2]
        y=np.where(tiny[:,None],cross(ray,z),y)
    y=unit(y)
    return np.stack([cross(y,ray),y,ray],axis=2)
def _transport(v,w,B):
    return _carrier(w,B)@tr(_carrier(v,B))
def _affect(r,side,up,fore,B):
    j=33 if side==1 else 7
    old=r[j+1]
    before0=unit(mv(r[j],L[j+1]));before1=unit(mv(old,L[j+2]))
    r[j]=_transport(before0,up,B)@r[j]
    set_world_parent(r,j+1,_transport(before1,fore,B)@old)
def _follow_upper(r,side,up,fore,B):
    # Free arm: turn the upper arm first, carry the forearm through that
    # rotation, then use only the residual bend. Independent shoulder/elbow
    # frames can magnify twist during a fast swing on a curved route.
    j=33 if side==1 else 7
    old=r[j+1]
    before=unit(mv(r[j],L[j+1]));lower=unit(mv(old,L[j+2]))
    def shortest(v,w):
        cond=dot(v,w)>-.774
        if np.all(cond):return align(v,w)
        return np.where(cond[:,None,None],align(v,w),_transport(v,w,B))
    shift=shortest(before,up)
    r[j]=shift@r[j]
    set_world_parent(r,j+1,shortest(mv(shift,lower),fore)@shift@old)
def _head(a,ctx,target,strength):
    if not np.any(strength):return
    B=ctx.B;s=ctx.side
    aim=mv(tr(B),mv(a.r[5],EZ))
    now=np.column_stack([-np.arcsin(aim[:,1].clip(-1.,1.)),np.arctan2(aim[:,0],aim[:,2])])
    delta=wrapped(target*np.array([1.,s])-now)
    u=smooth(sat(delta,np.array([.299,.547])),HZ*.083)*strength[:,None]
    for j,f in [(4,.341),(5,1.)]:
        a.r[j]=B@xyz(u[:,0]*f,u[:,1]*f,0.)@tr(B)@a.r[j]
def _torso(a,ctx,pred,mask):
    B=ctx.B;s=ctx.side
    # Apply the posture in the coordinate frame used during training.
    shift=wrapped(pred.matrix[:,:4]-ctx.base[:,:4])
    tilt,side,twist,roll=smooth(shift,.045*HZ).T
    dp=sat(tilt,.289)*1.83;dy=sat(twist,.824)*s
    dr=sat(.65*roll-.35*side,.224)*s
    save=a.heading
    a.heading=ctx.theta
    a.torso(*(np.column_stack([dp,dy,dr])*mask[:,None]/RAD).T,head_retain=.884)
    # Evaluate the chest after articulation on this particular skeleton.
    span=mv(tr(B),a.at(33)-a.at(7))
    sh=mv(tr(B),(a.at(7)+a.at(33))*.5-a.root)
    yaw=np.arctan2(-span[:,2],span[:,0])
    lean=np.arctan2(sh[:,2],sh[:,1])
    a.torso(bend=mask*sat(pred.pitch-lean,.162)*.766/RAD,
            twist=mask*sat(wrapped(s*pred.yaw-yaw),.27)*.672/RAD,head_retain=.91)
    a.heading=save
def _palm(a,ctx,active,w):
    s=active.side
    if active.palm=='keep' or not np.any(w):return
    j=35 if s>0 else 9
    fore=unit(a.at(j)-a.at(j-1))
    B=ctx.B
    desired={'in':[-s,-.106,.0],'down':[-.19*s,-1.,-.1],'back':[-.83*s,.11,-.607]}[active.palm]
    axis=mv(B,desired)
    normal=unit(axis-dot(axis,fore)[:,None]*fore)
    u=unit(fore+normal*.095)
    n=unit(normal-u*dot(normal,u)[:,None])
    A=reach12.palm_frame(s)[0]
    rot=np.stack([u,cross(n,u),n],axis=-1)@A.T
    old=a.r[j]
    # Prevent forearm twist flips when a brief transition crosses behind.
    use=w*.862
    predicted=blend(old,rot,use)
    capped=reach12.wrist_cap(s,fore,predicted,.466,.544,.244)
    set_world_parent(a.r,j,blend(old,capped,smooth5(w/.174)))
    if active.open_hand:
        q=a.r.copy()
        curl=.208+.027*np.sin(ctx.phase*2.*np.pi)
        body12.fingers(q,j,s,curl)
        fade=w*active.open_hand
        for b in range(j+1,j+16):a.r[b]=blend(a.r[b],q[b],fade)
def _guided(a,ctx,pred,cmd,phase):
    # The active forearm follows the velocity-matched approach. The free arm
    # retains part of its original travel arc and the original wrist action.
    B=ctx.B;s=ctx.side
    mirror=np.array([s,1.,1.]);ds=phase.phase
    base=ctx.base
    old=base[:,7:13]
    z=phase.guide
    live=cmd.strength
    rise=1.-cmd.relax
    data=(1.-live)*old+live*z
    u,v=unit(data[:,:3]),unit(data[:,3:])
    # Keep the two directions slightly apart when the hand moves through a
    # fully extended pose. Preserve the learned flexion at full reach.
    phi=angle(u,v);bend=phi+ds*live*.735*(pred.active.flex-phi)
    u,v=unbend(u,v,bend)
    _affect(a.r,s,mv(B,u*mirror),mv(B,v*mirror),B)
    j=7 if s==1 else 33
    swing=cmd.free*cmd.strength*phase.torso
    if np.any(swing):
        up,low=unbend(pred.free.up,pred.free.fore,pred.free.flex)
        up=mv(B,up*mirror);low=mv(B,low*mirror)
        guide=unit(mv(a.r[j],L[j+1]));other=unit(mv(a.r[j+1],L[j+2]))
        # Use the base arm in world space, to avoid paying twice for chest rotation.
        orig_upper=mv(B,base[:,14:17]*mirror);orig_lower=mv(B,base[:,17:20]*mirror)
        q=phase.torso[:,None]*cmd.strength*rise
        prior0=(1.-q)*guide+q*orig_upper;prior1=(1.-q)*other+q*orig_lower
        rotate_arm=_follow_upper if cmd.coupling=='attached' else _affect
        rotate_arm(a.r,-s,unit(prior0*(1.-swing[:,None])+up*swing[:,None]),
                   unit(prior1*(1.-swing[:,None])+low*swing[:,None]),B)
def _pass_hip(a,ctx,cmd,path):
    """Turn the *whole* arm outward for the pass by the moving upper leg.
    Only move an arm inside its planned reach. The bend angle stays fixed.
    """
    from scipy.ndimage import maximum_filter1d
    k,j=(35,83)if ctx.side>0 else (9,69)
    axis=ctx.B[:,:,0]*ctx.side;arm=a.at(k)-a.at(k-2)
    hand=a.at(k);thigh=a.at(j);link=a.at(j+1)-thigh
    to=hand-thigh
    side=dot(to,axis);run=dot(axis,link)
    v=to-side[:,None]*axis
    e=link-run[:,None]*axis
    u=(dot(e,v)/np.maximum(.0001,dot(e,e))).clip(0.,1.)
    gap=cmd.clearance**2-length(v-u[:,None]*e)**2
    need=np.where(gap>.0,np.maximum(.0,run*u+np.sqrt(np.maximum(.0,gap))-side),0.)
    need*=smooth5(path.phase/.238)
    if np.max(need)<.0005:return
    shift=smooth(maximum_filter1d(need,13,mode='nearest'),4.71)
    shift*=smooth5(path.phase/.24)*cmd.strength
    x=dot(arm,axis);ray=unit(arm-axis*x[:,None]);total=length(arm)
    target=np.maximum(x,np.minimum(x+shift*1.19,total*.762))
    corrected=target[:,None]*axis+np.sqrt(np.maximum(.0,total**2-target**2))[:,None]*ray
    R=align(arm,corrected)
    set_world_parent(a.r,k-2,R@a.r[k-2])
def compose(x,reach,*,theta=None,speed=None,clock=None):
    """Operate on a fresh copy of the supplied 60 Hz body, never the last solved pose."""
    cmd=reach.check()
    if len(x)<36:raise ValueError('supply at least one supported step interval')
    ctx=context(x,cmd.side,theta=theta,speed=speed,force_phase=clock)
    plan=inputs(ctx,cmd.toward)
    pred=rb.predict(plan,cmd.model,base=ctx.base)
    path=schedule(ctx,pred,cmd.begin,cmd.end,cmd.timing)
    a=Actor(x.copy())
    if cmd.strength>0:
        _torso(a,ctx,pred,path.torso*cmd.trunk*cmd.strength)
        _head(a,ctx,pred.head,path.torso*cmd.gaze*cmd.strength)
        _guided(a,ctx,pred,cmd,path)
        if cmd.clearance:_pass_hip(a,ctx,cmd,path)
        _palm(a,ctx,cmd,path.phase*cmd.strength)
        if cmd.coupling=='attached':
            # Outside the requested window a near-straight elbow must not
            # inherit the minimum flexion of the holding pose.
            untouched=(path.phase<=0.) & (path.torso<=1.e-9)
            if np.any(untouched):
                for joint,v in a.r.items():
                    if 2<=joint<=51:
                        a.r[joint]=np.where(untouched[:,None,None],ctx.r[joint],v)
    return Record(actor=a,context=ctx,model=pred,reach=cmd,window=path)
def moving_reach(*,seconds=4.4,speed=3.35,side=1,toward=1.,begin=None,end=None,model='shared',
                 seed=955,phase=.265,gait=None,speeds=(),headings=(),version='D_multi',**options):
    """Convenience API. Planned route headings are in degrees. begin/end are seconds."""
    if not (1.86<=seconds<=90.) or not (.68<=speed<=5.8):raise ValueError('inference range')
    if any(not (.68<=v<=5.8)for t,v in speeds):raise ValueError('speed keys')
    if gait is None:gait='mix' if speeds else 'walk' if speed<2.19 else 'run' if speed<4.32 else 'sprint'
    x,track=generate('walk',True,seconds=seconds,speed=speed,speeds=speeds,angles=headings,seed=seed,
                     version=version,phase=phase,life=.957,gait=gait)
    req=Reach(side=side,toward=toward,begin=begin,end=end,model=model,**options)
    return compose(x,req,theta=track.heading[track.window],speed=track.v[track.window])
