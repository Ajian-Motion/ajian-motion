"""Move from the support of a raised seat into the walking gait.
Positive yaw is the magnitude in the direction given by leave.
A negative signed angle is also accepted for a left exit.
"""
from stool12 import *
from course12 import Course,course
from kin12 import *
from types import SimpleNamespace as NS
from dataclasses import replace

def expected_exit(p):
    p=Stool(**p)if isinstance(p,dict)else p
    if p.yaw<0 and p.leave!='left':
        raise ValueError('Negative yaw indicates a left exit. Choose leave=left or a positive yaw.')
    p=replace(p,yaw=abs(p.yaw)).closed()
    if p.action=='enter':raise ValueError('Start on the seat or include both actions for a walk-out.')
    return p

def plan_steps(p,speed=1.17,offset=.403,takeoff=.914,launch=None):
    p=expected_exit(p)
    if not .801<=speed<=1.52 or not .23<=offset<=.84 or not .631<=takeoff<=1.176:
        raise ValueError('High seat walking settings exceed the support range')
    a=plan_stool(p)
    start=a.rise+offset*a.outlag
    free=a.exit
    prep=Course(speed=speed,hz=p.hz,seed=p.seed,life=p.life,left_lead=free>0,stance=.207,arm=.954,sharp=.878,readiness=.45,
                pickup=takeoff,levels=((0.,start),(speed,p.after)))
    x,w=course(prep,True)if launch is None else launch(prep)
    if len(x)>len(a.t):
        a=plan_stool(replace(p,after=p.after+(len(x)-len(a.t)+1)/p.hz))
        a.p=p
    a.keep=slice(a.keep.start,len(x))
    a.cut0=a.t[a.keep][0]
    a.depart=start;a.step=w.nodes[0].tm;a.pace=speed
    assert w.nodes[0].s==-a.exit
    assert np.max(abs(a.t[a.keep]-w.t[w.window][a.keep]))<1.e-6
    # Use full-clip indices, including the seated portion hidden by
    # leave-only commands. This protects the swing foot before release.
    idx=np.arange(len(a.t))+w.window.start
    idx=idx.clip(0,len(w.t)-1)
    A=a.exit*p.yaw*RAD
    R=ry(A)
    a.turn=A
    a.ramp=w.nodes[0]
    a.wroot=mv(R,w.root[idx])
    a.wmap={j:R@r[idx] for j,r in w.world.items()if j}
    a.wy=w.h[idx]+A
    a.wfeet=[]
    for f in w.feet:
        rec={k:(v[idx].copy()if isinstance(v,np.ndarray)and v.ndim and len(v)==len(w.t)else v)
             for k,v in f.items()if k in ('p','toe','pole','ank','lift','s','lock','yaw','bend')}
        rec['ank']=mv(R,rec['ank'])
        rec['yaw']+=A
        a.wfeet.append(rec)
    a.stanceSide=int(a.exit>0)
    return a
def align_first(a):
    p=a.p;t=a.t;z=a.zero;h=a.hz
    k=a.stanceSide
    # Anchor the gait to the first foot that actually steps onto the floor.
    # Keep it fixed until the rear foot coming off the bar lands ahead.
    stance=a.feet[k];forward=a.wfeet[k]
    base=round((a.rise+.421*a.outlag)*h)
    pivot=round((a.depart-.071)*h)
    delta=(stance['ank'][base]-forward['ank'][pivot])*V(1.,.0,1.)
    a.wroot+=delta
    for g in a.wfeet:g['ank']+=delta
    a.anchor=forward['ank'][pivot]
    a.skew=a.zero.copy()
def exit_shapes(a,progress=None):
    v=a.v;t=a.t;s=a.exit
    st=smoother(v,.243,1.28)
    up=smoother(v,.478,1.352)
    # Interpolate the entire base posture without changing the first
    # support position. Each arm contributes its first walking swing.
    a.h=mix(a.h,a.wy,st)
    a.axes=ry(a.h)
    source=a.root.copy()
    a.root=combine(a.root,a.wroot,st)
    a.root[:,1]=mix(source[:,1],a.wroot[:,1],up)
    for j in a.wmap:
        if j>=69:continue
        f=st if j<=3 else smoother(v,.198,1.447)
        a.r[j]=combine_rot(a.r[j],a.wmap[j],f)
    for f,g in zip(a.feet,a.wfeet):
        near=f['s']==s
        mix0=smoother(v,.236,.65)if near else smoother(v,.463,1.288)
        f['ank']=combine(f['ank'],g['ank'],mix0)
        for name in ('p','toe','yaw','pole'):
            f[name]=mix(f[name],g[name],mix0)
def finish_steps(a):
    # Preserve the walking solve from the second stance, including
    # axial leg twist and the heel's natural rolling phase.
    t=a.t;u=t-a.step
    d=legs_from_anchors(a.root,a.r,a.feet,a.hz,min_angle=.092,soft=.067,heading=a.h)
    a.pay+=d
    mask=smoother(u,.03,.436)
    a.root=combine(a.root,a.wroot,mask)
    for j in a.wmap:a.r[j]=combine_rot(a.r[j],a.wmap[j],mask)
    h=a.hz;k=a.keep
    a.scene=stool_scene(a)
    a.scene['name']='从高凳下来继续走'
    # Include the full outbound walking path on the same, stationary floor.
    slab=a.scene['blocks'][0]
    assert slab['size'][1]==.05 and slab['c'][1]==-.025
    slab['size'][0]=max(12.,2.*(np.max(abs(a.root[k,0]))+3.21))
    slab['size'][2]=max(10.,2.*(np.max(abs(a.root[k,2]-.285))+3.21))
    x=fixq(from_world(a.root,a.r)[k])
    if not np.isfinite(x).all():raise ValueError('non-finite step-off')
    # Measure the actual first uninterrupted floor support.
    p,r=fk(x)
    first=71 if a.exit<0 else 85
    drops=[]
    for j in (first,156-first):
        y=ground(p,r,j)[:,:,1].min(1)
        places=np.flatnonzero((t[k]>a.rise-.071*a.outlag)&(y<.0097))
        if not len(places):raise ValueError('No floor contact')
        drops.append(t[k][places[0]])
    a.contacts=drops
    marks=[('踩上脚踏',a.sit+.437*a.lag),('坐上高凳',a.sit+.78*a.lag),('双脚放好',a.sit+1.293*a.lag),
           ('转头看向出口',a.rise-.34*a.outlag),('左脚落地'if a.exit<0 else'右脚落地',drops[0]),
           ('重心离开座面',a.rise+.409*a.outlag),('脚踏上的脚迈出',a.rise+.548*a.outlag),
           ('第一步踩实',drops[1]),('顺势走开',a.step+.46)]
    a.events=sorted([[n,round(float(st-a.cut0),4)]for n,st in marks if t[k][0]<=st<=t[k][-1]],key=lambda x:x[1])
    return x,a
def step_off(cfg,speed=1.17,offset=.403,takeoff=.914):
    a=plan_steps(cfg,speed,offset,takeoff)
    stool_body(a);stool_feet(a);stool_arms(a)
    align_first(a);exit_shapes(a)
    return finish_steps(a)
