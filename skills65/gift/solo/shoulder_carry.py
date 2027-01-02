"""Carrying something on one shoulder. Input is an existing M1 route, or a
walking command. Output is one coherent the public skeleton clock and an optional rigid load.
All model files are tables of coefficients or small numeric network weights.
"""
from dataclasses import dataclass
from types import SimpleNamespace as Record
import numpy as np
from am import (RAD,HZ,LEG,EY,EZ,EX,L,ID,angle,blend,ry,xyz,flat,unit,dot,length,align,wrap,
                mv,tr,cross,vec,arr,smoother,smooth,from_world,fk,generate,set_world_parent)
from control import Actor,Rigid,shift_time
from moving_reach import _follow_upper,_head
from reach_context import context
from carriage_field import inputs,predict,KINDS
@dataclass(frozen=True)
class Carry:
    side:int=1
    kind:str='beam'
    model:str='combined'
    blend:float=.865
    free:float=.662
    posture:float=1.
    assist:float=.912
    length:float=1.879
    radius:float=.071
    pitch:float=3.2
    offset:float=None
    advance:float=.155
    mode:str='prop'
    turn:float=.54
    grasp_angle:float=None
    hand_turn:float=None
    seat:bool=False
    curve:float=.0
    column:float=.0
    def check(self):
        if self.kind not in KINDS:raise ValueError('unsupported role')
        if self.side not in (-1,1):raise ValueError('side = -1 left or 1 right')
        if not all(.0<=v<=1. for v in [self.blend,self.free,self.posture,self.assist,self.turn,self.curve,self.column]):raise ValueError('weight must be in [0,1]')
        if self.mode not in ('prop','body'):raise ValueError('unknown geometry mode')
        if self.mode=='prop'and self.kind not in ('sack','beam'):raise ValueError('these other roles have no prop geometry')
        if not .83<=self.length<=3.2 or not .029<=self.radius<=.109:raise ValueError('outside the beam range')
        if not -15.<=self.pitch<=18. or not -.18<=self.advance<=.41:raise ValueError('pitch or anticipation range')
        if self.grasp_angle is not None and not .08<=self.grasp_angle<=1.35:raise ValueError('grasp angle in radians')
        if self.hand_turn is not None and not -.82<=self.hand_turn<=1.1:raise ValueError('hand rotation in radians')
        if self.offset is not None and not .146<=self.offset<=.348:raise ValueError('grip ahead of shoulder')
        return self

def cap(z,k):return k*np.tanh(z/k)
def posture(ctx,cmd):
    t=ctx.t;v=ctx.velocity;f=ctx.cadence
    k=cmd.kind
    moving=smoother(smooth(v,.116*HZ),.026,.789)
    # A stopped actor still carries weight. Average the predicted posture
    # over gait phase when there is no active stance transition.
    pace=np.clip(.52*v+.48*smooth(v,.204*HZ),.728,5.74)
    cadence=np.clip(f,.625,1.995)
    turn=smooth(np.clip(ctx.turn,-3.12,3.12),.119*HZ)
    ph=ctx.phase
    x=inputs(ph,pace/LEG,cadence,turn,k)
    guess=predict(x,cmd.model)
    if moving.min()<.999:
        still=predict(inputs(np.arange(14)/14.,.778/LEG,.738,.0,k),cmd.model).mean(0)
        guess=moving[:,None]*guess+(1.-moving[:,None])*still
    pred=smooth(guess,.041*HZ)
    return Record(ctx=ctx,t=t,x=x,y=pred,heading=ctx.theta,base=ctx.base,
            turn=turn,moving=moving,sgn=np.array([cmd.side,1.,1.]),cmd=cmd)

def _directions(a,f):
    B=f.ctx.B;s=f.cmd.side
    shoulder=.5*(a.at(7)+a.at(33))
    span=unit(mv(tr(B),a.at(33)-a.at(7)))
    d=unit(mv(tr(B),shoulder-a.root))
    edge=mv(align(d,EY),span)
    return np.column_stack([np.arctan2(d[:,2],d[:,1]),s*np.arcsin(d[:,0].clip(-1.,1.)),
       s*np.arctan2(-edge[:,2],edge[:,0]),s*np.arcsin(span[:,1].clip(-1.,1.))])

def shift_load(a,f):
    c=f.cmd;B=f.ctx.B;s=c.side;y=f.y;p=f.ctx.p
    gain=c.blend*c.posture
    if gain<.0001:return
    # Counter the loaded shoulder while preserving the foot placement and
    # complete trajectory of the original locomotion model.
    lin=mv(tr(B),unit(a.at(83)-a.at(69)))
    hip=s*np.arctan2(-lin[:,2],lin[:,0])
    roll=s*np.arcsin(lin[:,1].clip(-1.,1.))
    dhead=gain*cap(wrap(y[:,4]-hip),.238)
    dh=gain*cap(wrap(y[:,5]-roll),.105)
    base=mv(tr(B),p[1]-.5*(p[71]+p[85]))[:,0]*s/LEG
    offset=cap(smooth(y[:,29]-base,.132*HZ)*LEG,.037)
    down=np.clip(.295*(1.053-y[:,30])*LEG,-.009,.047)
    bias=smooth(.46*offset+.087*y[:,1],.087*HZ)
    a.support(side=gain*s*bias,down=gain*smooth(down,.156*HZ),heading=f.heading/RAD,
              twist=s*dhead/RAD,roll=s*dh/RAD,pitch=gain*(.392*y[:,0])/RAD)
    a.heading=f.heading.copy()
    # One spine tilt sets the shoulder midpoint, and a clavicular lift
    # handles the remaining line-of-shoulders difference independently.
    target=y[:,:4]
    for rate in [1.62,.746]:
        raw=wrap(target-_directions(a,f))
        residual=smooth(raw,.047*HZ)
        bend=cap(residual[:,0],.431)
        bank=cap(-residual[:,1],.247)
        twist=cap(residual[:,2],.537)
        a.torso(bend=gain*rate*bend/RAD,twist=gain*s*.665*rate*twist/RAD,
                roll=gain*s*rate*bank/RAD,head_retain=.902)
    missing=wrap(target[:,3]-_directions(a,f)[:,3])
    for i,j in [(-1,6),(1,32)]:
        weight=1. if i==s else .326
        elevate=weight*s*cap(2.49*missing,.324)*gain
        skew=-i*gain*(.036 if i==s else .0)
        rot=B@xyz(f.t*.0,f.t*.0+skew,elevate)@tr(B)
        set_world_parent(a.r,j,rot@a.r[j])
    # Human gaze is an authored task parameter. Retain natural anticipation
    # from the underlying gait; neck position alone does not define eye direction.
    gaze=np.stack([.484*y[:,0]+.124*cap(y[:,6]-y[:,0],.52),
              .388*cap(y[:,33],.416)+.116*f.turn],1)
    _head(a,f.ctx,gaze,np.full(len(y),.576*gain))
    a.heading=f.ctx.theta.copy()
    a.travel_yaw=f.ctx.theta.copy()

def free_arm(a,f):
    s=f.cmd.side;j=7 if s>0 else 33
    B=f.ctx.B;ctx=f.ctx;y=f.y
    gain=(.236+.764*f.moving)*f.cmd.free*f.cmd.blend
    up=unit(mv(ctx.r[j],L[j+1]));fore=unit(mv(ctx.r[j+1],L[j+2]))
    u0=unit(mv(a.r[j],L[j+1]));f0=unit(mv(a.r[j+1],L[j+2]))
    carrier=f.cmd.blend*f.cmd.posture
    neutral_u=(1.-carrier)*u0+carrier*up
    neutral_f=(1.-carrier)*f0+carrier*fore
    u=mv(B,unit(y[:,8:11])*f.sgn);v=mv(B,unit(y[:,11:14])*f.sgn)
    guide=unit(neutral_u+gain[:,None]*(u-neutral_u))
    hand=unit(neutral_f+gain[:,None]*(v-neutral_f))
    _follow_upper(a.r,-s,guide,hand,B)
def planned_body(a,f):
    # Measured upper/forearm directions with a local palm. Used when the
    # experimental source contains no independent object geometry.
    j=7 if f.cmd.side<0 else 33;s=f.cmd.side;B=f.ctx.B
    u=mv(B,unit(f.y[:,14:17])*f.sgn);v=mv(B,unit(f.y[:,17:20])*f.sgn)
    _follow_upper(a.r,s,u,v,B)
    # Rotate fingers towards the support side without locking the wrist bend.
    from brace12 import flat_palm
    from grip12 import wrist_cap
    palm=unit(f.y[:,23:26]);ad=unit(f.y[:,26:29])
    ray=unit(cross(ad,palm))
    guide=mv(B,ray*f.sgn)
    normal=mv(B,palm*f.sgn)
    target=flat_palm(s,guide,normal)
    new=wrist_cap(s,v,target,.403,.713,.294)
    set_world_parent(a.r,j+2,new)
    if f.cmd.curve:
        from grip12 import shaped_fingers,shape_at
        shape=shape_at(s,'shaft',.035,np.zeros(len(f.t)))
        active=np.full(len(f.t),f.cmd.curve)
        shaped_fingers(a.r,s,shape,active,active*.46+.316)

def arrange(body,*,theta,speed,load=None):
    if load is None:load=Carry()
    c=load.check()
    ctx=context(body,c.side,theta=theta,speed=speed)
    f=posture(ctx,c)
    a=Actor(body)
    if c.column:
        from back_line import predict_frame,adjust
        predict_frame(f)
    shift_load(a,f)
    if c.column:adjust(a,f)
    free_arm(a,f)
    if c.mode=='body':
        planned_body(a,f)
        prop=pose=None
    else:
        from shoulder_prop import contact
        prop,pose=contact(a,f)
    return Record(actor=a,body=a.finish(),trajectory=f,prop=prop,pose=pose,config=c)

def shoulder(*,seconds=5.42,speed=1.36,gait=None,speeds=(),headings=(),phase=.337,seed=358,load=None):
    if not 1.94<=seconds<=90. or not .717<=speed<=5.8:raise ValueError('walking span or speed')
    if gait is None:gait='mix'if speeds else 'walk'if speed<=2.17 else 'run'if speed<=4.45 else 'sprint'
    x,m=generate('walk',True,seconds=seconds,speed=speed,speeds=speeds,angles=headings,seed=seed,
                 version='D_multi',life=.956,gait=gait,phase=phase)
    return arrange(x,theta=m.heading[m.window],speed=m.v[m.window],load=load)
