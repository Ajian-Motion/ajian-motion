"""Respond to a reach cancellation using the already played motion.
Future rotations alone may change. In particular the hips, steps, other
arm and earlier frames never feed back into the locomotion clock.
"""
from reroute_item13 import *
from scipy.linalg import solve
from objects12 import round_shape
@dataclass
class Passing(ErrandPlus):
    recovery:float=1.
    settle:float=.626
    resume:float=.759
    momentum:float=.467
    def check(self):
        super().check()
        if any(not .0<=x<=1. for x in (self.recovery,self.settle,self.resume,self.momentum)):
            raise ValueError('Recovery, settle, resume and momentum must be fractions')
        return self
def back_to_stride(when,s,hz,seconds,hits):
    # Give up control before a new contact on the same side. The
    # accepted second action keeps its aim and finger orientation.
    end=when+seconds
    for other in hits:
        if other.s!=s or not other.got:continue
        start=other.incoming.touch/hz-.132
        if start<when:
            if not other.placed or other.outgoing.touch/hz+.081>=when:return when
        else:end=min(end,start)
    return end
def smooth_join(samples,first,last,hz,span,jerk):
    # Same minimum acceleration and jerk cost at every sample rate.
    # Padding at both ends preserves the incoming and outgoing slopes.
    n=len(samples)
    D2=np.diff(np.eye(n),2,axis=0)
    D3=np.diff(np.eye(n),3,axis=0)
    reg=(hz*span)**4*(D2.T@D2)+(hz*jerk)**6*(D3.T@D3)
    ids=slice(first,last)
    work=samples.reshape(n,-1)
    patch=solve(np.eye(last-first)+reg[ids,ids],-reg[ids]@work,assume_a='pos')
    out=samples.copy()
    out[ids]+=patch.reshape(out[ids].shape)
    return out
def joint_chart(h):
    # Put the centre of the chart near the motion itself. Avoid a
    # principal-log branch transition for rotations near a half turn.
    origin=h[len(h)//2]
    offset=rotvec(tr(origin)[None]@h)
    if np.any(length(np.diff(offset,axis=0))>PI):
        for i in range(1,len(h)):
            v=offset[i]
            adj=v-2*PI*unit(v)
            changed=length(adj-offset[i-1])<length(v-offset[i-1])
            v[changed]=adj[changed]
    return origin,offset
def recovery_span(a,f):
    p=a.p;r=f.incoming
    run=ease(r.speed,1.29,3.79)
    return (.387+.256*p.settle+.062*r.depth-.069*run)
def withdraw_arm(a,f,at):
    s=f.s;w=wrist(s);h=a.hz;p=a.p
    if p.recovery<.0001:return
    if p.occupied==('right'if s>0 else'left'):return
    g=f.incoming
    if g.outer or g.blocked:return
    if not np.any(g.signal>.0) or g.t-at>g.attack+.239:return
    run=ease(g.speed,1.32,3.67)
    duration=recovery_span(a,f)
    end=back_to_stride(at,s,h,duration,a.trips)
    if end-at<.17:return
    t=a.t
    lo=np.searchsorted(t,at+1.e-10)
    hi=min(len(t)-3,np.searchsorted(t,end))
    if hi-lo<5 or lo<3:return
    a0=lo-3
    span=slice(a0,hi+3)
    body=a.r
    raw=a.pre
    # The moving target is the ordinary free arm on the same gait.
    # Work in a parent-relative frame, so a turn of the ribcage
    # produces the correct shoulder displacement without stretching.
    chain=[w-2,w-1,w]
    def read(q):return np.stack([tr(q[par[j]][span])@q[j][span]for j in chain],axis=1)
    x=read(body);neutral=read(raw)
    d=t[span]-at
    amount=min(p.resume,1.)*smoother(d,-.008,.217)*(1.-smoother(d,.288,end-at))
    target=blend(x,neutral,amount[:,None])
    target[:3]=x[:3];target[-3:]=x[-3:]
    pole,v=joint_chart(target)
    factor=(1.+.11*run)*(.749+.427*p.momentum)
    alpha=factor*(.042+.046*p.settle)
    beta=factor*(.038+.028*p.settle)
    free=smooth_join(v,3,len(d)-3,h,alpha,beta)
    destination=pole@expv(free)
    part=slice(lo,hi)
    dest=blend(x[3:-3],destination[3:-3],p.recovery)
    before=body[w][part].copy()
    for i,j in enumerate(chain):
        body[j]=body[j].copy()
        body[j][part]=body[par[j]][part]@dest[:,i]
    shift=body[w][part]@tr(before)
    for j in range(w+1,w+16):
        body[j]=body[j].copy()
        body[j][part]=shift@body[j][part]
    a.released.append(dict(order=int(f.idx),at=float(at),bound=float(end),side=int(s),rows=int(hi-lo)))
def revise(old,new,at):
    previous=list(getattr(old,'released',()))
    current=on_decision(old,new,at)
    current.released=previous
    for f in current.trips:
        if f.item.cancel==at and f.incoming.abort and f.command is not None:
            withdraw_arm(current,f,at)
    return hands(current)
def step_driver(a,f,net):return ease_hand(a,f,net)
step_driver.resolve=confirm
step_driver.switch=revise
def delivery(p,debug=False,*,models=None,driver=step_driver):
    q=Passing(**p)if isinstance(p,dict)else p
    if q.changes:raise ValueError('Use moving-destination mode for changes')
    return show_delivery(narrow(q),debug,models=models,driver=driver)
