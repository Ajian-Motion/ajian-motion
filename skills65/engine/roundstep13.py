"""Keep the intended locomotion mode through a brief speed trough.
World-space support and temporal foot clearance for continued curved travel."""
from sweep13 import *
import touchdown13 as toe
from dataclasses import dataclass
@dataclass
class ArcControl:
    anchor:float=.867
    clearance:float=.149
    flexion:float=.68
    tight:float=.871
    spread:float=.133
    memory:float=.118
    run:bool=True
    recover:float=.91
class RouteTime(SweepTime):
    def __init__(self,q,net,b,override=None,unchanged=False):
        self.bend=q;self.net=net;self.override=override;self.unchanged=unchanged
        cfg=course_of(q)
        if b.run and min(q.enter,q.exit)>=2.031 and q.apex>=1.21:
            # A runner slowing down for a single stance is still running.
            # Switching to a walk for 4 frames produced a knee flick.
            cfg=replace(cfg,gait='run')
        Timeline.__init__(self,cfg)
        learned_turn(self)
        n=q.hz
        if hasattr(self,'outside'):
            raw=self.outside
            slow=smooth(raw,b.memory*n)
            self.outside=mix(raw,slow,.91)
            cap=.119+.085*ease(self.v,1.65,3.04)
            self.outside=cap*np.tanh(self.outside/cap)
        self.ctrl13=b

def anchor(a,f,hip,b):
    hz=a.p.hz;sign=f['s'];l=69 if sign<0 else 83
    angle=f['yaw'];p=f['p'];toe0=f['toe']
    h,z=toe.rocker(p,toe0)
    base=f['ank']-mv(ry(angle),V(0.,h,z))
    feet=base.copy();track=angle.copy()
    original=f['ank'].copy();u=a.t
    flatfoot=f['lock']>.836
    rows=list(zip(np.flatnonzero(np.diff(np.r_[0,flatfoot].astype(int))>0),
          np.flatnonzero(np.diff(np.r_[flatfoot,0].astype(int))<0)))
    ix=[];shifts=[];dx=[]
    centre=a.root+mv(hip,L[l])
    for i,j in rows:
        if j-i<=.036*hz:continue
        k=(i+j)//2
        weight=.5+.5*smoother(f['lock'][i:j+1],.86,.992)
        mark=np.average(base[i:j+1],0,weight);mark[1]=.0
        fav=np.median(angle[i:j+1])
        width=np.mean(a.runs[i:j+1])
        present=a.path[k]
        side=a.R[k,:,0]
        axis=a.R[k,:,2]
        adjusted=mark.copy()
        # Bias toward a wider arc only when the foot crosses under the body.
        steering=abs(a.heading_speed[k])
        load=width*ease(steering,.285,1.898)
        adjusted+=side*(sign*.022*load)
        horiz=adjusted-centre[i:j+1]
        radius=length(flat(horiz))
        rise=.822-.009*a.runs[i:j+1]+centre[i:j+1,1]-original[i:j+1,1]
        cap=np.sqrt(np.maximum(.056,(LEG-.014)**2-rise**2))
        miss=radius-cap
        q=np.argmax(miss)
        if miss[q]>.0:
            adjusted-=unit(horiz[q]*[1.,.0,1.])*min(.104,miss[q]*.629)
        delta=(adjusted-mark)*b.tight
        ix.append((i,j));shifts.append(delta)
        dt=base[i:j+1,1]
        feet[i:j+1]=mark+delta
        feet[i:j+1,1]=dt
        track[i:j+1]=fav
    for n,((i0,i),(j,j0)) in enumerate(zip(ix,ix[1:])):
        if i+1>=j:continue
        sl=slice(i+1,j)
        t=np.linspace(.0,1.,j-i+1)[1:-1]
        left=1.-smoother(u[sl],u[i]-.013,u[i]+.121)
        right=smoother(u[sl],u[j]-.129,u[j]+.014)
        dev0=feet[i]-base[i];dev1=feet[j]-base[j]
        offset=mix(dev0,dev1,smoother(t)[:,None])
        lock0=(feet[i]-base[sl])-offset
        lock1=(feet[j]-base[sl])-offset
        # At full speed the toe must be moving before it is fully clear.
        # Keep only the tangent mismatch at either boundary.
        w=mix(.52,.746,a.runs[sl])
        moved=base[sl]+offset+(lock0*left[:,None]+lock1*right[:,None])*w[:,None]
        moved[:,1]=base[sl,1];feet[sl]=moved
        d0=track[i]-angle[sl];d1=track[j]-angle[sl]
        track[sl]=angle[sl]+.68*(left*d0+right*d1)
    q=a.bend
    active=smoother(a.t,q.before-.641,q.before-.119)*(1.-smoother(a.t,q.before+q.width+.075,q.before+q.width+.672))
    active*=.253+.747*ease(a.runs,.11,.948)
    change=smooth(feet-base,hz*.017)*active[:,None]*b.anchor
    yaw1=angle+smooth(track-angle,hz*.019)*b.anchor*active
    f['ank']=base+change+mv(ry(yaw1),V(0.,h,z))
    f['yaw']=yaw1
    f['contacts']=ix;f['markDelta']=change;f['strength13']=active
def clear(a,feet,b):
    hz=a.p.hz;n=len(a.t)
    for _ in range(2):
        delta=mv(tr(a.R),feet[1]['ank']-feet[0]['ank'])
        width=b.clearance+.017*ease(abs(a.heading_speed),.72,2.863)
        danger=np.exp(-.5*((delta[:,2]-.025)/.199)**2-.5*(delta[:,1]/.207)**2)
        need=.014*np.logaddexp(0.,(width-delta[:,0])/.014)*danger
        if need[a.window].max()<.003:break
        for f in feet:
            correction=np.zeros(n)
            for (_,i),(j,_)in zip(f['contacts'],f['contacts'][1:]):
                if j<=i+1:continue
                sl=slice(i,j+1);ph=np.linspace(.0,1.,j-i+1)
                motion=np.sin(np.pi*ph)**2
                p=need[sl]*motion**.25
                if p.max()<.003:continue
                nominal=ph[p.argmax()]
                profile=motion*np.exp(-.5*((ph-nominal)/.236)**2)
                correction[sl]=min(b.spread,np.max(p)*b.recover)*profile/np.maximum(.723,profile.max())
            corr=smooth(correction,hz*.027)*(1.-f['lock']*.986)*f['s']
            f['ank']+=a.R[:,:,0]*corr[:,None]
            f['explicit']=np.maximum(f['explicit'],ease(abs(corr),.01,.066))

def recover(a,feet,r,b):
    target=a.y_info['desired'];speed=a.v;t=a.t;n=a.p.hz
    # The pelvis and leg-length requests must agree before the final solve.
    hmax=a.y_info['top']
    response=feet[0]['strength13']
    extra=.013*np.logaddexp(.0,(target-hmax+.012)/.013)
    target=target-response*smooth(extra,n*.032)*.686
    target=mix(target,smooth(target,n*.032),response*.769)
    a.y_info['desired']=target
    pos=a.root.copy();pos[:,1]=target
    for j,f in zip((69,83),feet):
        hip=pos+mv(r[1],L[j]);diff=f['ank']-hip
        A=length(L[j+1]);B=length(L[j+2])
        knee=np.arccos(np.clip((dot(diff,diff)-A*A-B*B)/(2*A*B),-.97,.982))
        yaw1=np.abs(a.heading_speed)
        gain=(.732+.225*ease(yaw1,.525,1.744))*b.flexion
        f['bend']=mix(f['bend'],.611*knee+.389*smooth(knee,n*.029),response*gain)
        f['explicit']=np.maximum(f['explicit'],response*.602)
    toe.joint_solve(a,feet,r[1])
    return toe.result(a,r,feet)
def footwork(a,lift,b,q):
    feet=[toe.foot_plan(a,s)for s in (-1,1)]
    hip={0:np.broadcast_to(ID,(len(a.t),3,3)),1:toe.straight_hip(a)}
    toe.plan(a,feet,lift,q.flags)
    for f in feet:
        if q.repair!='plain':toe.patch_swing(a,f,q.repair,1.)
        anchor(a,f,hip[1],b)
    clear(a,feet,b)
    toe.vertical(a,feet,hip[1])
    return recover(a,feet,hip,b)
def arc(params=None,debug=False,*,models=None,adjust=None):
    q=Sweep(**params)if isinstance(params,dict)else params or Sweep()
    q.checked()
    if q.plan=='base':return sweep(q,debug,models=models)
    b=adjust or ArcControl()
    if models is None:models=(weights('M8'),upper_model('M8'),lift_model('M8'))
    net,upper,lift=models
    start=RouteTime(q,net,b,None,True)
    prior=start.support13;prior.delta=.0;prior.new=prior.old
    options=decision(q,None,prior)
    trials=[];done=[]
    for k in options:
        a=start if k is None else RouteTime(q,net,b,None if k=='forecast'else k)
        ctrl=a.support13
        if any(abs(float(ring(ctrl.new-s)))<.014 for s in done):continue
        done.append(ctrl.new)
        if q.plan not in ('phase','base','swing'):
            upper_response(a,upper,q.upper);out_of_bend(a)
        if q.plan=='phase':x=render(a)
        else:x=footwork(a,lift,b,q)
        score=rate(x,a,ctrl,prior)
        if not np.isfinite(x).all() or not np.isfinite(score['score']):raise ValueError('Invalid rounding')
        trials.append((score,x,a,k))
    j=min(range(len(trials)),key=lambda k:trials[k][0]['score'])
    _,x,a,key=trials[j]
    a.events=[['入弯',q.before],['换重心',q.centre],['出弯',q.centre+.296*q.width]]
    a.scores=[dict(val,option=opt)for val,_,__,opt in trials];a.choice=j
    return (x,a)if debug else x
