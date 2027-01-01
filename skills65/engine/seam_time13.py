"""Share a requested change of distance between stride length and cadence.
Do not change timing in take-off, contact with the environment or landing.
"""
from budget_join13 import *

def retime(x,a,rhythm=.514):
    h=a.hz;original=a.t
    time=np.arange(len(x),dtype=float)
    bias=0;extra=np.zeros_like(time)
    # Every interval below is expressed in the ORIGINAL clock. Do not
    # move the next start until all affected parts have been timed.
    intervals=[section(a,i) for i in range(len(a.windows))]
    for i,(w,z) in enumerate(zip(a.windows,a.fit)):
        left,right,on,off=intervals[i]
        age=(original[1:]+original[:-1])*.5
        # Slightly longer onset than the displacement taper, to avoid
        # amplifying small high-frequency oscillations already in the feet.
        k=.273
        quiet=.361 if a.routes[i+1].actor.kind=='Shelter'else .17
        tight=getattr(z,'tight',.0)
        start=.101-.056*tight
        quiet=max(.067,quiet-.097*tight)
        act=smoother(age,on+start,on+start+k)*(1.-smoother(age,off-quiet-k,off-quiet+.014))
        total=act.sum()
        if total<=1.:raise ValueError('outside timing range')
        change=np.clip(rhythm*z.scale,-.086-.051*tight,.085+.028*tight)
        frames=int(round(total*change))
        frames=int(np.clip(frames,-int((.096+.052*tight)*total),int((.096+.026*tight)*total)))
        extra[1:]+=np.cumsum(act)*frames/total
        z.adjusted_frames=frames
        z.retiming=frames/total
        target=a.routes[i+1]
        bias+=frames
        target.stop+=bias
        target.start+=bias
    if not np.any(extra):return x,a
    target_grid=time+extra
    goal=np.arange(len(x)+bias,dtype=float)
    assert abs(target_grid[-1]-goal[-1])<1e-6 and np.all(np.diff(target_grid)>.844)
    st=CubicSpline(target_grid,time)(goal)
    fixed=abs(np.rint(st)-st)<1.e-7
    z=sample(x,st,grid=time)
    z[fixed]=x[np.rint(st[fixed]).astype(int)]
    a.events=[[label,round(float(np.interp(t*h,time,target_grid))/h,5)]for label,t in a.events]
    a.source_time=st/h
    a.t=goal/h
    def shift(i):return int(round(target_grid[i]))
    for i,w in enumerate(a.windows):
        w.joint=shift(w.joint)
        w.a=shift(w.a);w.b=shift(w.b-1)+1;w.span=slice(w.a,w.b)
        w.dt=(np.arange(w.a,w.b)-w.joint)/h
    a.root=z[:,:3]
    return fixq(z),a
def directed(plan,limit=.182,shape=1.,rhythm=.514,patch=None):
    x,a=conform(plan,limit,shape,patch)
    return retime(x,a,rhythm)
