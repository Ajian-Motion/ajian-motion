"""Ajian Motion 12.3 | one independent continuous pursuit.

Runtime inputs are a numerical task, AC02 rig proportions and the pinned
12.x inference engines. No animation is supplied by the caller.
"""
from dataclasses import dataclass,asdict,replace
from types import SimpleNamespace
from vault12 import vault,Vault
from shelter7 import shelter,Shelter
from body12 import solve
from phase12 import Timeline,Walk
from grip12 import *
from kin12 import *
@dataclass
class Pursuit:
    height:float=.913
    thickness:float=.134
    approach:float=5.16
    runout:float=4.76
    take_in:float=2.47
    direction:float=8.0
    approach_wall:float=1.33
    brace_height:float=1.575
    rest:float=.455
    duration:float=1.628
    withdraw:float=1.076
    peek_speed:float=1.216
    seed:int=1663
    hz:int=60
    def checked(self):
        if not (30<=self.hz<=90 and .78<=self.height<=1.014 and .087<=self.thickness<=.182 and
            4.39<=self.approach<=5.4 and 4.28<=self.runout<=5.02 and 1.92<=self.take_in<=4.2 and
            abs(self.direction)<=18 and .97<=self.approach_wall<=2.63 and 1.45<=self.brace_height<=2. and
            .34<=self.rest<=1.3 and 1.35<=self.duration<=2.42 and .756<=self.withdraw<=2.691 and
            .89<=self.peek_speed<=1.38):
            raise ValueError('Outside the rehearsed corridor')
        return self
def high_run(q,v,x):
    # The approach is a freshly generated M4 acceleration. Match its
    # continuous stride clock to the foot the vault generator will load.
    t=v.t;cut=v.onset-.423;hz=q.hz
    # A compressed approach still needs an ordered speed curve. The
    # two centre nodes mark the beginning and end of cruising. Reserve
    # room before the drive signal regardless of frame-grid rounding.
    cruise_end=v.onset-1.14
    cruise_start=min(.848,cruise_end-.096)
    progress=cruise_start/.848
    speeds=((.0,.828*q.approach),(.45*progress,.956*q.approach),(cruise_start,q.approach),
        (cruise_end,q.approach),(v.onset-.635,.79*q.approach+.192*v.launchV),
        (v.onset-.145,v.launchV))
    cfg=Walk(gait='sprint',speed=q.approach,seconds=t[-1],hz=hz,effort=.115,
        speeds=speeds,seed=q.seed,life=.88,version='D_multi',phase=0.)
    clock=Timeline(cfg)
    tau=float(np.interp(cut,t,v.e.phi-clock.phi[clock.window]))
    cfg=replace(cfg,phase=tau%1.)
    high=mirror(solve(cfg))
    a=high[:,:3];b=x[:,:3]
    # Fit the lateral and forward offset only. Do not align the pelvis
    # vertically because both legs already know the actual support plane.
    zone=np.exp(-((t-cut)/.125)**2)
    high[:,:3]+=np.average(b-a,weights=zone,axis=0)*[1.,0.,1.]
    w=smoother(t,cut-.251,cut+.201)
    p=combine(high[:,:3],x[:,:3],w)
    r=mat(high[:,3:].reshape(-1,51,4));s=mat(x[:,3:].reshape(-1,51,4))
    rate=np.repeat(w[:,None],51,axis=1)
    for i,j in enumerate(ids):
        if j in (4,5):rate[:,i]=smoother(t,cut-.326,cut+.157)
    y=blend(r,s,rate)
    return fixq(np.column_stack((p,quat(y).reshape(len(t),-1))))
def find_join(q,x,v,y,c):
    # Choose one translation and time origin by matching support, direction,
    # angle and momentum across several instants (not at one frame per join).
    n=q.hz
    a,ar=fk(x);b,br=fk(y)
    av=unit(smooth(np.gradient(x[:,:3],axis=0)*[1,0,1],n*.14))
    bv=unit(smooth(np.gradient(y[:,:3],axis=0)*[1,0,1],n*.14))
    def body(p):
        return np.stack([p[k]-p[1]for k in (71,85,72,86,70,84,9,35,8,34,4,5)],axis=1)
    ax=body(a);bx=body(b);va=np.gradient(ax,axis=0)*n;vb=np.gradient(bx,axis=0)*n
    target=v.landing+1.44
    A=int(round(target*n));B=int(round(.496*n))
    grid=np.arange(-int(.238*n),int(.238*n)+1,max(1,int(n/30)))
    weights=np.array([1.6,1.6,.466,.466,1.,1.,.35,.16,.35,.18,.273,.197])
    def spot(i,j):
        k=i+grid;l=j+grid
        alpha=yaw(bv[j])-yaw(av[i]);r=ry(alpha)
        err=length(mv(r,ax[k])-bx[l])
        e=length(mv(r,va[k])-vb[l])
        nz=y[l,:3]-mv(r,x[k,:3])
        local=nz-nz.mean(0)*[1.,0.,1.]
        score=np.mean(np.sum((err+.033*e)*weights,1))/weights.sum()
        score+=np.mean(length(local))*.84+.051*abs(alpha)+.046*((i-A)/n)**2+.044*((j-B)/n)**2
        return (float(score),i,j,float(alpha),nz.mean(0)*[1.,0.,1.])
    # Coarse and fine search. Never change the source clocks to force a close match.
    best=None;stride=max(1,int(n/24))
    amin=int((v.landing+.995)*n);amax=len(x)-int(.411*n)
    bmin=int(.416*n);bmax=int(min(1.02,c.cut-.752)*n)
    for i in range(amin,amax,stride):
        for j in range(bmin,bmax,stride):
            test=spot(i,j)
            if best is None or test[0]<best[0]:best=test
    _,u,w,*_=best
    for i in range(max(u-stride,amin),min(u+stride+1,amax)):
        for j in range(max(w-stride,bmin),min(w+stride+1,bmax)):
            test=spot(i,j)
            if test[0]<best[0]:best=test
    return best
def locomotion(q):
    q.checked()
    x,v=vault(Vault(height=q.height,depth=q.thickness,style='single',speed=q.approach,exit_speed=q.runout,
      departure=q.direction,energy=1.055,before=q.take_in,after=2.32,left=True,life=.882,seed=q.seed,hz=q.hz),True)
    x=high_run(q,v,x)
    y,c=shelter(Shelter(height=q.brace_height,look='edge',left=False,speed=q.runout,power=.824,
      angle=q.direction,run_in=q.approach_wall,wait=q.rest,duration=q.duration,after=q.withdraw,tempo=q.peek_speed,
      clear=.404,lean=1.068,eye=3.2,brace=True,release=False,life=.821,seed=q.seed+412,hz=q.hz),True)
    score,a,b,turn,offset=find_join(q,x,v,y,c)
    delta=(a-b)/q.hz
    # Express everything in the wall frame. The new rail shares the exact
    # rigid transform used to locate the incoming actor and the runway.
    x=orient_world(x,turn/RAD)
    x[:,:3]+=offset
    A=np.arange(a-b+len(y));t=A/q.hz
    ta=np.minimum(A,len(x)-1)
    tb=np.maximum(0,A-(a-b))
    w=(A-a)/q.hz
    m=smoother(w,-.373,.376)
    root=combine(x[ta,:3],y[tb,:3],m)
    pose0=mat(x[ta,3:].reshape(-1,51,4))
    pose1=mat(y[tb,3:].reshape(-1,51,4))
    rates=np.repeat(m[:,None],51,axis=1)
    for i,j in enumerate(ids):
        if j in (4,5):rates[:,i]=smoother(w,-.401,.236)
        if 6<=j<=50:rates[:,i]=smoother(w,-.266,.376)
    pose=blend(pose0,pose1,rates)
    body=fixq(np.column_stack((root,quat(pose).reshape(len(t),-1))))
    v.yaw=turn;v.offset=offset
    v.bar=mv(ry(turn),V(0.,q.height,v.z))+offset
    return SimpleNamespace(q=q,t=t,v=v,c=c,x=body,delta=delta,join=a/q.hz,cost=score,
        events=[['向前冲刺',0.],['起跳',v.onset],['左手撑栏',v.onset+.43*v.d],['落地',v.landing],
          ['接回快跑',v.landing+.636]]+[[key,time+delta] for key,time in c.events])