"""Flat-ground swing protection for AC02. Keep pivot/contact anchors
untouched. Estimate low-clearance risk from relative foot passage, command
speed and a speed-conditional population envelope. Load in the shared solve."""
from functools import lru_cache
from pathlib import Path
import os
from kin12 import *
from feet12 import foot_plan,vertical,straight_hip,solve_legs,rocker
from couple12 import joint_solve
from body12 import torso,arms,render
@lru_cache(2)
def data(family='R1'):
    with np.load(Path(os.environ['AM12_MODELS'])/family/'lift.npz')as z:return dict(z)
def passage(a,feet,model,quant=1):
    v=a.v;t=a.t;hz=a.p.hz
    y=model['passage'][:,:,quant];bins=model['speed'];times=model['times']
    z=mv(tr(a.R),feet[1]['ank']-feet[0]['ank'])[:,2]
    curves=[]
    for j,f in enumerate(feet):
        delta=smooth(z,.019*hz)*(j*2-1)
        profile=np.zeros_like(t);window=np.zeros_like(t)
        for k in np.flatnonzero((delta[1:]>=0)&(delta[:-1]<0)):
            at=t[k]-delta[k]/(delta[k+1]-delta[k])/hz
            near=abs(t-at)<.16
            speed=np.interp(at,t,v)
            if speed<.49 or np.ptp(delta[near])<.25:continue
            idx=min(len(bins)-1,max(1,int(np.searchsorted(bins,speed))))
            alpha=lin(speed,bins[idx-1],bins[idx])
            target=mix(y[idx-1],y[idx],alpha)
            u=t-at
            # Late swing belongs to touchdown. The shoulder of our lower
            # envelope drops to zero *before* the contact lock begins.
            span=np.clip(.311-.023*speed,.167,.276)
            band=smoother(u,-.171,-.074)*(1.-smoother(u,.115,span))
            profile=np.maximum(profile,band*np.interp(u,times,target))
            window=np.maximum(window,band)
        curves.append((profile,window))
    return curves
def guard_feet(a,feet,model,mode,amount=1.):
    if mode=='base':return
    for j,(f,curves)in enumerate(zip(feet,passage(a,feet,model))):
        predicted,gate=curves
        # The heel/toe rocker gives the actual height at a valid ground
        # pose. Corrections only apply where no weight is intended.
        h,z=rocker(f['p'],f['toe'])
        raw=f['ank'][:,1]-h
        free=(1.-smoother(f['lock'],.015,.429))*smoother(f['lift'],.0008,.014)
        soft=lambda v,b:.5*(v+np.sqrt(v*v+b*b))
        if mode=='rule':
            target=.027*gate
            need=np.minimum(.026,soft(target-raw,.003))
            power=.795*gate*(1.-smoother(raw,.041,.106))
        else:
            target=np.minimum(.888*predicted+.002*gate,.106*gate)
            need=np.minimum(.039,soft(target-raw,.003))
            power=.908*gate*(1.-smoother(raw-target,.007,.065))
        if mode=='pass':need*=.0
        f['goal13']=target
        f['guard13']=amount*power*free
        f['explicit']=np.maximum(f.get('explicit',.0),smooth(f['guard13'],a.p.hz*.0136))
        offset=smooth(need*amount*free,.021*a.p.hz)*free*gate
        f['ank'][:,1]+=offset
        f['lift']=f['lift']+offset
        f['offset13']=offset

def result(a,hip,feet):
    solve_legs(a,feet,hip)
    a.feet=feet
    torso(a,hip)
    arms(a,hip)
    a.world=hip
    return fixq(from_world(a.root,hip)[a.window].copy())
def solve_motion(a,model=None,mode='learn',amount=1.):
    if mode=='base':return render(a)
    if mode not in ('rule','pass','learn','couple'):raise ValueError('Unknown support mode')
    if model is None:model=data()
    feet=[foot_plan(a,s)for s in (-1,1)]
    hip={0:np.broadcast_to(ID,(len(a.t),3,3)),1:straight_hip(a)}
    guard_feet(a,feet,model,mode,amount)
    vertical(a,feet,hip[1])
    if mode=='couple':
        import copy
        saved=[{k:v.copy() if hasattr(v,'copy')else v for k,v in f.items()}for f in feet]
        y=copy.deepcopy(a.y_info)
    joint_solve(a,feet,hip[1])
    if mode=='couple':
        for new,prior in zip(saved,feet):
            f,_=rocker(prior['p'],prior['toe'])
            miss=new['goal13']+f-prior['ank'][:,1]
            err=np.logaddexp(0.,miss/.002)*.002
            rise=np.minimum(.044,smooth(err,.024*a.p.hz)*1.283)*new['guard13']
            new['ank'][:,1]+=rise
            new['lift']+=rise
        a.y_info=y;feet=saved
        joint_solve(a,feet,hip[1])
    return result(a,hip,feet)
