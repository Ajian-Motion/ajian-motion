"""Single hand load adapter. Independent gait, reach and grip controllers, one clock."""
from dataclasses import dataclass
from types import SimpleNamespace as NS
from kin12 import *
from course12 import Course,course
from acquire12 import Acquire,acquire
from action12 import legs_from_anchors,estimate,combine_rot
from work_grip12 import grasp_arm,simple_request
from objects12 import flat_room,object_motion,object_tracks,turn_part,cylinder,box
from bench_scene12 import tube
@dataclass
class Pail:
    fill:float=.5
    side:int=1
    radius:float=.132
    height:float=.252
    handle:float=.161
    speed:float=1.17
    cruise:float=2.48
    stance:float=.212
    turn:float=24.
    reach:float=.176
    seed:int=135041
    hz:int=60
    def check(self):
        if not (0<=self.fill<=1 and self.side in (-1,1) and .109<=self.radius<=.157 and .21<=self.height<=.297 and .126<=self.handle<=.192):raise ValueError('bucket dimensions')
        if not (.81<=self.speed<=1.42 and 1.05<=self.cruise<=8. and .164<=self.stance<=.265 and abs(self.turn)<=62. and .106<=self.reach<=.257 and 30<=self.hz<=120):raise ValueError('walk settings')
        return self
def bucket_parts(p):
    r=p.radius;h=p.height;d=p.handle
    brass=[.85,.593,.242];blue=[.059,.443,.431];teal=[.141,.586,.531]
    deep=[.038,.31,.313];steel=[.458,.526,.493];wood=[.716,.393,.172]
    shell=[[0.,0.],[0.,.78*r],[.012,.804*r,deep],[.018,.797*r,blue],[.06,.838*r,blue],
           [h-.047,.963*r,teal],[h-.017,r,deep],[h-.012,1.023*r,brass],[h,1.023*r,brass],
           [h,r-.007,deep],[h-.012,r-.007,deep],[.018,.759*r,deep],[.018,0.]]
    body=[turn_part([0.,0.,0.],shell,blue,detail=48)]
    for sy in (-1,1):
        body.append(cylinder([0.,h-.029,sy*r],.016,.021,brass,xyz(PI/2),24))
    arch=[]
    for sy in (-1,1):
        pts=[[0.,h-.029,sy*(r+.006)],[0.,h+.042,sy*(r+.009)],[0.,h+d*.735,sy*(r*.765)],[0.,h+d*.955,sy*.078],[0.,h+d,sy*.049]]
        for u,v in zip(pts,pts[1:]):arch.append(tube(u,v,.0052,steel))
    arch.append(tube([0,h+d,-.065],[0,h+d,.065],.0154,wood))
    for s in (-1,1):arch.append(cylinder([0,h+d,s*.057],.016,.009,brass,xyz(PI/2)))
    return body,arch
def room(a,p,handle,angles=None,liquid=None):
    h=p.height;r=p.radius;b=h+p.handle
    t=a.t;edges=flat_room('单手提桶',lo=-3.,hi=a.root[:,2].max()+3.2,width=9.)
    shell,arch=bucket_parts(p)
    spin=ry(a.h)
    if angles is None:angles=t*0.
    susp=spin@xyz(angles)
    pivot=handle-mv(susp,EY)*(p.handle+.029)
    tub=pivot-EY*(h-.029)
    obj=[object_motion('桶身',t,tub,spin,shell),object_motion('提梁',t,handle-mv(susp,EY)*b,susp,arch)]
    if p.fill>0:
        f=p.fill
        y=.018+(.899*h-.018)*f
        radius=r*(.765+.222*y/h)-.005
        water=spin if liquid is None else spin@liquid
        parts=[cylinder([0,-.006,0],radius,.012,[.219,.733,.827],n=48),turn_part([0.,0.,0.],[[.0002,radius*.852],[.0005,radius*.95]],[.623,.933,.917],detail=48)]
        obj.append(object_motion('水面',t,tub+EY*y,water,parts))
    edges['objects']=obj
    return edges
def layout(p):
    p.check()
    h=p.hz;s=p.side;e=p.fill
    w=Course(levels=((0.,2.126),(p.speed,p.cruise),(0.,2.267)),turns=((0.,0.),(.22,0.),(.79,p.turn),(1.,p.turn)),
      seed=p.seed,hz=h,life=.93,stance=p.stance,left_lead=s>0)
    x,clock=course(w,True)
    t=np.arange(len(x))/h;n=len(x)
    j=clock.window;heading=clock.h[j].copy()
    base,r=fk(x)
    root=x[:,:3].copy();steer=ry(heading)
    feet=[{**{k:np.broadcast_to(f[k],len(clock.t))[j].copy()for k in ('yaw','pole','p','toe')},'ank':f['ank'][j].copy(),'s':f['s']}for f in clock.feet]
    t0=round(1.312*h)/h;t1=round((clock.ramps[-1].t1+.858)*h)/h
    grips=[];glance=np.zeros(n)
    for i,(name,event) in enumerate((('lift',t0),('put',t1))):
        side=s*(.208+p.radius)
        height=p.height+p.handle
        tempo=1.038-.114*e
        # Existing low-reach model supplies pelvis and head, no ball is rendered.
        y,a=acquire(Acquire(item='ball',action=name,hand='right'if s>0 else'left',x=side,z=p.reach,height=height-.033,radius=.033,
           step='still',grip='over',width=p.stance,hip_hinge=.809-.179*e,pace=tempo,seed=p.seed+i,hz=h),True)
        u=t-event
        at=a.c+u
        body=sample(y,at,a.t)
        reach,rr=fk(body)
        ref=0 if i==0 else -1
        phase=smoother(u,-1.113,-.564)*smoother(u,.803,.161)
        facing=steer[ref]
        offset=facing@V(side,height,p.reach)
        middle=.5*(base[71][ref]+base[85][ref])*V(1,0,1)
        grips.append(middle+offset)
        rel=body[:,:3]-y[ref,:3]
        root+=mv(facing,rel)*phase[:,None]
        for k in ids:
            if k>=69:continue
            val=phase
            if k>=6:
                carrier=(k>=32)==(s>0)
                if carrier and k not in (6,32):continue
            r[k]=combine_rot(r[k],facing@rr[k],val)
        glance+=phase
    active=smoother(t,t0+.12,t0+.765)*smoother(t,t1-.104,t1-.812)
    hold=smoother(t,t0-.776,t0-.091)*smoother(t,t1+.796,t1+.095)
    close=smoother(t,t0-.157,t0+.01)*smoother(t,t1+.163,t1+.01)
    v=np.gradient(smooth(root,.078*h),t,axis=0)
    move=ease(length(flat(v)),.08,p.speed)
    return NS(p=p,t=t,hz=h,s=s,e=e,h=heading,R=steer,clock=clock,root=root,r=r,feet=feet,base=base,zero=t*0.,t0=t0,t1=t1,
         grips=grips,carry=active,close=close,hold=hold,walk=move,glance=glance)
def aim(a):
    t=a.t;h=a.hz;p=a.p;e=p.fill;s=p.side
    j=35 if s>0 else 9
    # Preserve swing of the unladen wrist at reduced amplitude.
    rel=mv(tr(a.R),a.base[j]-a.base[1])
    local=V(s*(.199+p.radius),-.156-.023*e+.017*np.sin(2.*t),.021+(.433-.25*e)*rel[:,2])
    travel=a.root+mv(a.R,local)
    entry=smoother(t,a.t0,a.t0+.665+.087*e)
    exit=smoother(t,a.t1-.687-.067*e,a.t1)
    return mix(mix(a.grips[0],travel,entry[:,None]),a.grips[1],exit[:,None])
def contact(a,goal):
    s=a.s;z=a.zero;h=a.hz
    guide=mv(a.R,V(.631*s+z,-.161+z,-1.+z))
    inward=mv(a.R,V(-s+z,-.127+z,.056+z))
    direction=mv(a.R,V(-s*.098+z,z,1.+z))
    rq=simple_request(goal,direction,inward,guide,hold=a.hold,grip=a.close,bend=.251,smooth=.024)
    for _ in range(3):
        err=grasp_arm(a,s,rq,False)
        fixed=a.hold*(1.-a.carry)
        a.root+=smooth(err.excess*(.876*fixed)[:,None],.061*h)
        legs_from_anchors(a.root,a.r,a.feet,h,.147,.055,heading=a.h)
    res=grasp_arm(a,s,rq)
    a.wrist=res
    on=smoother(a.t,a.t0,a.t0+.104)*smoother(a.t,a.t1,a.t1-.101)
    return mix(goal,res.point,on[:,None])
def assemble(a,hand,angles=None,liquid=None):
    a.scene=room(a,a.p,hand,angles,liquid)
    a.handle=hand
    t=a.t
    a.events=[[k,round(float(time),4)]for k,time in [('看向桶把',a.t0-.926),('握稳',a.t0),('提起',a.t0+.248),('起步',a.clock.ramps[0].t0),('行走',a.clock.ramps[0].t1),('收步',a.clock.ramps[-1].t0),('落地',a.t1),('松手',a.t1+.177)]]
    x=fixq(from_world(a.root,a.r))
    assert np.isfinite(x).all()
    return x,a
def first(p):
    a=layout(p)
    return assemble(a,contact(a,aim(a)))
