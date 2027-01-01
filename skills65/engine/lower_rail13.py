"""Support-to-step-down transfer for S8. Keep the approach and braced hand
in their original world frame. Additional flight time accrues after release.
Compute the landing against the actual lower floor before re-solving the arms.
"""
from vault12 import *
from scipy.interpolate import CubicSpline
def ledge_clock(a,drop):
    a.loss=drop
    a.flight_extra=.0
    a.after_z=.0
    if not drop:
        a.remaining=np.zeros_like(a.t)
        return
    h=a.hz
    old=a.t;top=a.d
    initial=max(.925,min(2.776,-np.gradient(smooth(a.root[:,1],h*.027),old)[a.j]))
    arriving=np.sqrt(initial*initial+19.62*drop)
    delta=max(1,round((arriving-initial)/9.81*h))/h
    # Early arm pressure has one clock. The free limb and hips use the
    # same new clock after lift-off. The runout is rebuilt on that clock.
    t,d,i,j=timebase(a.p,top+delta)
    clear_at=[.554,.53,.612 if a.p.exchange else .562][a.idx]
    start=clear_at*top
    u=ease(t,start,d)
    diff=d-top
    old_t=np.clip(t-diff*u,old[0],old[-1])
    def lift(v):return CubicSpline(old,v,axis=0)(old_t)
    a.r={k:near_rotation(lift(v))for k,v in a.r.items()}
    a.root=lift(a.root)
    a.u=np.interp(old_t,old,a.u)
    n=j-a.j
    a.e.root=np.pad(a.e.root,((0,n),(0,0)),mode='edge')
    a.e.r={k:np.pad(b,((0,n),(0,0),(0,0)),mode='edge')for k,b in a.e.r.items()}
    a.l.phi=np.pad(a.l.phi,(n,0),mode='edge')
    velocity=a.travel/top*.57+.43*a.catchV
    extra=velocity*diff
    a.root[:,2]+=extra*u
    a.travel+=extra
    a.t,a.d,a.n,a.i,a.j=t,d,len(t),i,j
    a.flight_extra=diff;a.after_z=extra
    gain=arriving-initial
    # Maintain downward speed through the instant of touchdown. The
    # first knee absorbs the remainder in the new ground frame.
    handover=min(.044,.0278*gain,drop*.249)
    tail=min(.097,2.94*handover/max(.0001,gain))
    # Avoid a late ankle snap on the highly damped seat passes.
    down=min(gain,2.87*(drop-handover)/(d-start))
    a.remaining=hermite(t,[start,d,d+tail],[drop,handover,.0],[.0,-down,.0])
    a.remaining=np.clip(a.remaining,.0,drop)
    a.warp=old_t

def floor_scene(a,q,x):
    low=float(x[:,2].min()-1.32);high=float(x[:,2].max()+1.38)
    width=float(max(2.84,2.*abs(x[:,0]).max()+1.68))
    base=court(q.height,a.z,q.depth,low,high,width)
    if not q.drop:return base
    edge=a.z+.5*q.depth
    stage=ledges([edge],[.0,-q.drop],low,high,width=width,name='越栏与落差')
    stage['blocks'].extend(base['blocks'][-4:])
    stage['obstacle']=base['obstacle']
    return stage
