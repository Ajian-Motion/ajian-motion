"""A continuous, editable work clock. The load and return can share
one trajectory while having different durations and velocity profiles."""
from two_hand12 import *
from chair_field12 import phase_terms
from functools import lru_cache
@lru_cache(1)
def stroke_table():
    with np.load(model_folder()/'I6/strokes.npz',allow_pickle=False)as m:return dict(m)
def pulse_plan(kind,count,hz,tempo,life,seed,step=-1,change=.0,custom=None,start=.283,end=.474):
    data=stroke_table()
    row=list(data['keys']).index(kind if kind in data['keys']else 'push')
    speed=data['duration'][row] if custom is None else np.asarray(custom)
    rng=np.random.default_rng(seed+21703)
    half=np.tile(speed,count).astype(float)/tempo
    jitter=np.clip(rng.normal(size=2*count),-1.36,1.91)
    half*=1.+life*.063*jitter
    half[0]*=1.115;half[-1]*=1.163
    if 0<step<count:
        half[2*step-1]+=.231*change/tempo
        half[2*step]+=.329*change/tempo
    at=start+np.r_[0.,np.cumsum(half)]
    t=np.arange(int(np.ceil((at[-1]+end)*hz))+1)/hz
    m=SimpleNamespace(hz=hz,t=t,zero=t*.0,at=at,period=half,n=count,tempo=tempo,
             jitter=jitter,row=row,kind=kind,rand=np.clip(rng.normal(size=(8,count+1)),-1.714,1.714)*life)
    i,u,p=timing(m,t)
    m.i=i;m.u=u;m.pulse=p;m.cycle=i//2
    m.crest=np.sin(PI*p)**2
    return m
def timing(a,t):
    i=np.clip(np.searchsorted(a.at,t,side='right')-1,0,len(a.period)-1)
    u=np.clip((t-a.at[i])/a.period[i],0.,1.)
    half=i%2
    if a.kind in ('mop','rake','sweep','push'):
        m=stroke_table()
        B=phase_terms(u,m['weight'].shape[2])
        c=m['weight'][a.row,:,:,0]
        raw=np.einsum('ij,ij->i',B,c[half])
        endpoints=phase_terms(np.array([.0,1.]),c.shape[1])@c.T
        z=np.clip((raw-endpoints[0,half])/(endpoints[1,half]-endpoints[0,half]),0.,1.)
        gain=.786*ease(u,.0,.133)*ease(1.-u,.0,.143)
    else:
        z=smoother(u);gain=.239
    base=.5-.5*np.cos(PI*u)
    phase=mix(base,z,gain)
    return i,u,np.where(half==0,phase,1.-phase)
def drive_at(a,offset):
    x=timing(a,a.t+offset)[2]
    return smooth(x,.032*a.hz)
def history(a):
    # Couple the impulses by a shared alternating phase basis. Deviations
    # are measured relative to neutral, without storing individual poses.
    m=stroke_table()
    u=np.linspace(0.,1.,81)
    b=phase_terms(u,7)
    f=b@m['weight'][a.row,0]
    g=(b@m['weight'][a.row,1])[::-1]
    common=.5*(f+g)
    full=common[-1]-common[0]
    a0=f-common;a1=(g-common)[::-1]
    delta=np.stack([a0,a1])
    delta0=delta[:,0,None,:]*(1.-u)[None,:,None]+delta[:,-1,None,:]*u[None,:,None]
    cur=delta-delta0
    raw=sample(u,cur[0],a.u)
    out=sample(u,cur[1],a.u)
    contact=np.where((a.i%2==0)[:,None],raw,out)
    natural=(a.pulse-.5)[:,None]*full[None]+contact
    return dict(zip(m['signals'].tolist(),smooth(natural,.068*a.hz).T))
def warp_ahead(v,hz,seconds,blur=.034):
    return smooth(shift(v,seconds*hz),blur*hz)
def vary(a,index,bias=0.,offset=.0):
    y=a.rand[index]
    return knot(a.t+offset,*zip(a.at[::2],y),soft=.074,hz=a.hz)+bias
def plant_transfer(a,sign,width,stagger,heel,step=0,turn=0.,distance=.0,outward=.13):
    t=a.t
    a.h=a.zero.copy();a.move=V(a.zero,a.zero,a.zero)
    a.turn_angle=turn*RAD
    a.hop=a.zero;a.change=a.zero
    steps={}
    start0=step>0 and step<a.n and abs(turn)+abs(distance)>.005
    if start0:
        j=step*2
        begin=a.at[j]-.51*a.period[j-1];end=a.at[j]+.658*a.period[j]
        mid=mix(begin,end,.461)
        steps[-sign]=(begin,mid)
        steps[sign]=(mid+(end-begin)*.063,end)
        travel=V(distance*np.sin(.5*a.turn_angle)+np.sin(a.turn_angle)*.138,
                 .0,distance*np.cos(.5*a.turn_angle)-.011*abs(a.turn_angle))
        ratio=smoother(t,begin-.144,end+.094)
        a.h=a.turn_angle*smoother(t,begin-.177,end+.096)
        a.move=ratio[:,None]*travel
        a.change=ratio
        a.step_at=[begin,mid,end]
    a.axes=ry(a.h)
    a.feet=[];a.load=heel
    for s in [-1,1]:
        front=s==-sign
        loc=V(s*width*.5,0.,stagger*.5*(1 if front else -1))
        angle0=s*(.076 if front else outward)
        go=a.zero
        stepflight=a.zero
        if start0:
            lo,hi=steps[s]
            go=smoother(t,lo,hi)
            stepflight=4.*go*(1.-go)
            a.hop=np.maximum(a.hop,stepflight)
            at=combine(loc,travel+ry(a.turn_angle)@loc,go)
            at+=mv(a.axes,V(s*.018*stepflight,.0,(.037 if front else -.016)*stepflight))
        else:at=loc+t[:,None]*.0
        alpha=angle0+go*a.turn_angle+.058*s*stepflight
        base=(.022*heel if front else heel.copy())
        if start0:base*=1.-ease(stepflight,.0,.297)
        pitch=base+.195*stepflight*(.58-go)
        toe=.174*base+.126*stepflight*(.46-go)
        up=(.059 if front else .047)*stepflight
        y,z=rocker(pitch,toe)
        at=at+mv(ry(alpha),V(.0,y+up,z))
        pole=.083*s+.642*wrap(alpha-a.h)
        a.feet.append(dict(ank=at,yaw=alpha,p=pitch,toe=toe,lift=up,pole=pole,s=s,lock=1.-ease(stepflight,.042,.41)))
    a.hop=smooth(a.hop,.042*a.hz)
    a.transfer=steps
    return a
def footing_bias(a,amount=.047):
    if not a.transfer:return a.move*0.
    # During a reposition, load the opposite foot before it leaves.
    x=a.zero.copy();z=x.copy()
    for s,(lo,hi)in a.transfer.items():
        k=.5*(lo+hi)-.067
        w=max(.126,(hi-lo)*.497)
        g=np.exp(-((a.t-k)/w)**2)
        x-=amount*g*s
        z-=(.037 if a.feet[int(s>0)]['ank'][0,2]>0 else -.037)*g
    return mv(a.axes,V(x,.0,z))

