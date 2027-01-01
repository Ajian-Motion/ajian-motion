"""Shared clock and support exchange for a tray with two handles."""
from kin12 import *
from dataclasses import replace
from copy import copy
import fixture12 as J
from objects12 import place_parts
from bench_scene12 import tube,WOOD,DEEP

def exchange(spec,debug=False):
    opt=dict(spec)
    change=opt.pop('change',1)
    duration=opt.pop('handover',1.19)
    lift=opt.pop('lift',.067)
    relay=opt.pop('relay',0.)
    if not 0.<=relay<=1.:raise ValueError('relay ranges from 0 to 1')
    secure=.45+.038*relay
    release=.544-.032*relay
    p=J.Fixture(**opt).closed()
    if p.kind!='wipe' or type(change)!=int or not 0<change<p.rounds or not(.82<=duration<=1.85 and .035<=lift<=.119):
        raise ValueError('The handoff must be between wiping strokes')
    a=J.station(p)
    st=a.sg;end=-st
    before=a.t.copy();hz=p.hz
    cut=a.at[2*change]
    nh=round(duration*hz/p.tempo)
    duration=nh/hz
    t=np.arange(len(before)+nh)/hz
    u=(t-cut)/duration
    # Stop the cloth on the work surface. The right and left hands
    # change in sequence while the body and the gaze keep moving.
    old=np.where(t<cut,t,np.maximum(cut,t-duration))
    a.t=t
    for name in ('zero','gate','theta','motion','rate','advance','press','stern','dynamics','step','heel','breath'):
        setattr(a,name,np.interp(old,before,getattr(a,name)))
    a.breath=.66*np.sin(t*3.46+p.seed*.033)+.34*np.cos(t*2.54-p.seed*.17)
    table={}
    for side in (-1,1):
        side0=J.station(replace(p,active='left'if side<0 else'right'))
        J.place(side0)
        table[side]=side0
    J.plant_transfer(a,-st,p.width,.099,a.heel*.64,outward=.139)
    def sample(v):
        return np.interp(old,before,v)if v.ndim==1 else np.column_stack([np.interp(old,before,row)for row in v.T])
    def sw(v):
        return np.where((u<.5)[:,None],sample(getattr(table[st],v)),sample(getattr(table[end],v)))
    z=a.zero;k0=table[st];k1=table[end]
    # The cloth returns near the center of the tray at the end of one pass.
    dock=a.pos+mv(a.rot,V(0,p.height+.046,-.065))
    pad=np.minimum(smoother(t,cut-.437/p.tempo,cut-.027),smoother(t,cut+duration+.431/p.tempo,cut+duration+.015))
    a.cloth=mix(sw('cloth'),dock,pad[:,None])
    az=np.where(u<.5,sample(k0.yaw),sample(k1.yaw))
    a.yaw=mix(az,p.orientation*RAD,pad)
    a.finger=mv(ry(a.yaw),EZ)
    a.normal=V(z,-1.+z,z)
    a.goal=a.cloth+.012*EY-.024*a.finger
    a.watch=a.cloth+.073*a.finger
    a.requests={};a.signals={};a.hold={};a.anchors={}
    for s in [-1,1]:
        w=smoother(u,.022,secure) if s==st else 1.-smoother(u,release,.976)
        a.hold[s]=w
        obj=table[-s]
        anchor={k:sample(v) if isinstance(v,np.ndarray) else v for k,v in obj.requests[s].items()}
        a.anchors[s]=anchor
        a.signals[s]=mix(a.goal-.043*a.finger+.068*EY,sample(obj.signals[s]),w[:,None])
        a.signals[s]+=EY*(np.sin(w*PI)*lift)[:,None]
    direction=st*(1.-2.*smoother(u,-.16,1.088))
    a.sg=direction
    a.policy={i:z for i in J.COORDS}if p.mode=='kinematic'else J.body_response(a.signals[-1],a.signals[1],a.feet,a.h,p.hz,mode=p.mode)
    J.follow(a)
    a.sg=st
    freeing=np.sin(PI*np.clip(u,0,1))**2
    a.pitch-=.095*freeing
    a.nominal[:,0]-=.025*st*np.sin(2.*PI*np.clip(u,0,1))*freeing
    a.nominal[:,1]+=.012*freeing
    for _ in range(5):
        J.pose(a,False)
        errs=[]
        for s in (-1,1):
            req=J.grasp_arm(a,s,a.anchors[s],False)
            root=J.estimate(a.root,a.r,J.wrist(s)-2)
            goal=a.signals[s]
            _,_,elbow,wrist=J.aim_joint(root,goal,mv(a.rot,V(s*.79,-.38+z,-.837)),s,straight=.262,fold=2.321,fade=.022)
            errs.append(mix(goal-wrist,req.excess,a.hold[s][:,None]))
        lft,rgt=errs
        w=length(lft)/np.maximum(.001,length(lft)+length(rgt))
        bias=J.combine(rgt,lft,w)
        a.offset=J.limit(a.offset+smooth(bias*.76,.074*hz),[-.124,-.148,-.121],[.124,.063,.139],.013)
        a.backadd=J.limit(a.backadd+.652*(bias[:,2]-.77*bias[:,1]),-.195,.293,.026)
        a.twistadd=J.limit(a.twistadd+.841*smooth(lft[:,2]-rgt[:,2]-.37*(lft[:,1]-rgt[:,1]),.048*hz),-.314,.31,.015)
    J.pose(a,False)
    for s in [-1,1]:
        J.arm_vectors(a.r,s,a.h,J.ray(.142+z,s*(.28+z)),J.ray(.856+z,s*(.072+z)),curl=.263)
    a.pre=a.r.copy()
    watch=a.watch+mv(a.rot,V(st*.142*np.sin(PI*np.clip(u*2.,0,1)),z,z))
    J.angle_look(a,J.warp_ahead(watch,hz,.13,.151),z+.831,span=.918,limit_down=1.302)
    a.rBase=a.r.copy()
    for s in (-1,1):
        j=J.wrist(s);r0=a.r
        anchor=copy(a);anchor.r=a.rBase.copy()
        J.grasp_arm(anchor,s,a.anchors[s],True)
        active=copy(a);active.r=a.rBase.copy()
        active.guide=mv(a.rot,V(s*(.73+.152*a.press),-.372+z,-.836))
        J.touch(active,s,True)
        # Both full-arm solutions share the trunk. Interpolate inside the
        # local shoulder/elbow/wrist chains, then arc the open palm upward.
        hold=a.hold[s]
        moving=np.sin(PI*hold)
        for jj in range(j-2,j+16):
            if jj not in active.r:continue
            parent=par[jj]
            qa=tr(active.r[parent])@active.r[jj];qb=tr(anchor.r[parent])@anchor.r[jj]
            r0[jj]=r0[parent]@blend(qa,qb,hold)
        target0=J.estimate(a.root,r0,j)
        target0+=moving[:,None]*(lift*EY+.021*s*EX-.014*EZ)
        shoulder=J.estimate(a.root,r0,j-2)
        wrist=J.estimate(a.root,r0,j)
        corr=align(wrist-shoulder,target0-shoulder)
        for jj in range(j-2,j+16):
            if jj in r0:r0[jj]=corr@r0[jj]
    x=fixq(from_world(a.root,a.r))
    a.stay=a.anchors[-st]['center']
    a.scene=J.geometry(a)
    a.scene['name']='换手擦盘'
    point=a.anchors[st]['center'][0]
    parts=[tube([-.073,0,0],[.073,0,0],.0128,WOOD)]
    for sign in (-1,1):parts.append(tube([sign*.07,0,0],[sign*.07,-.072,0],.0087,DEEP))
    a.scene['blocks'].extend(place_parts(point,a.rot,parts))
    hand=lambda s:'左手' if s<0 else '右手'
    a.events=[[hand(st)+'擦拭',float(a.at[0])],['布巾停在盘中',cut],[hand(st)+'扶好托盘',cut+duration*secure],[hand(end)+'松开把手',cut+duration*release],[hand(end)+'接手擦拭',cut+duration*.976],['收力',float(t[-1]-.12)]]
    a.events=[[name,round(float(sec),4)]for name,sec in a.events]
    a.window=(cut,cut+duration)
    return (x,a)if debug else x