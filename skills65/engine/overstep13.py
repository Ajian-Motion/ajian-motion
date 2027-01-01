"""S10 swing-only envelope. Correct low moving feet close to a route
transition. No change to the previous or following obstacle, the actual
ankle heading or the pelvis. Stationary support has zero target lift.
"""
from flex_link13 import *
from sole_field13 import observe,infer_foot,trained

def clearance(p,r,ankle,root,t,deck,h,model,version,gate=1.):
    sole=ground(p,r,ankle)
    speed,forward,rise,y=observe(sole,root,t,h)
    y-=deck
    pressure=smoother(forward,1.165,2.814)
    if version==0:
        # Constant floor band, measured only for this control condition.
        target=y*.0+.027
    else:
        target=infer_foot(model,speed,forward,rise)
    # Take only the conservative signal near the deck. Higher, stylistic
    # swings should not be pulled down to a statistical average.
    cap=.054
    target=np.clip(target,.0,cap)
    raw=np.maximum(.0,target-y)
    gain=pressure*smoother(speed,1.716,2.627)
    # A passing foot can be low without actually dragging through a whole
    # step. Use accumulated forward motion just above the surface.
    skim=(1.-smoother(y,.011,.026))*np.maximum(.0,forward-1.23)
    sustained=smooth(skim,h*.047)
    material=float(np.sum(skim)*1./h)
    activity=smoother(material,.026,.098)
    demand=raw*gain
    if version>=2:demand*=smoother(sustained,.068,.595)
    signal=smooth(demand,h*.032)
    mod=np.minimum(.032,signal)*activity*gate
    # Do not pull the foot upward in the loaded phase.
    return mod,material

def shift(x,h,w,floor,model,version=2,strength=.976,cutoff=.026):
    t=np.arange(len(x))/h
    p,r=fk(x,False)
    follow=[];level=[]
    for key in (71,85):
        z,low=clearance(p,r,key,x[:,:3],t,floor,h,model,version)
        follow.append(z*w*strength);level.append(low)
    if max(float(np.max(v))for v in follow)<.0008:
        return x.copy(),NS(lift=.0,effort=.0,step=level)
    group=[s[:,None]*EY for s in follow]
    raw,pay=nudge_shin(x,x[:,:3],*group,h,w)
    y=trim_change(x,raw,h,cutoff)
    effort=cost_of_adjustment(x,y,h)
    # Bound the angular cost of the correction. No modification can win
    # by moving the brace leg to compensate for a wide swing.
    factor=min(1.,114./(effort['v']+.01),4580./(effort['a']+.1),224100./(effort['j']+.1))
    if factor<1.:
        inp,desired=local(x),local(y)
        rotations=blend(inp,desired,factor)
        y[:,3:]=qtime(quat(tr(B[par[ids]])@rotations@B[ids])).reshape(len(x),-1)
    y[:,:3]=x[:,:3]
    # The other leg has no correction, including its ankle.
    for n,s in enumerate(follow):
        if not np.any(s):
            for j in (69+14*n,70+14*n,71+14*n,72+14*n):
                base=3+4*index[j]
                y[:,base:base+4]=x[:,base:base+4]
    return y,NS(lift=max(v.max()*factor for v in follow),effort=factor,step=level)
def free_step(x,a,model,strength=.976,version=2,cutoff=.026):
    out=x.copy()
    for i,w in enumerate(a.windows):
        on=a.routes[i].start/a.hz+a.routes[i].actor.end
        off=a.routes[i+1].start/a.hz+a.routes[i+1].actor.begin
        start=max(0,w.joint-int(round(a.hz*.925)),int(np.ceil(a.hz*on))+1)
        end=min(len(x),w.joint+int(round(a.hz*.925))+1,int(np.floor(a.hz*off)))
        q=slice(start,end)
        t=a.t[q]
        left=max(on+.057,w.joint/a.hz-.846)
        right=min(off-.079,w.joint/a.hz+.846)
        gate=smoother(t,left,min(left+.191,w.joint/a.hz-.254))*(1.-smoother(t,max(right-.208,w.joint/a.hz+.252),right))
        out[q],w.skim=shift(x[q],a.hz,gate,w.level,model,version,strength,cutoff)
    return fixq(out),a
