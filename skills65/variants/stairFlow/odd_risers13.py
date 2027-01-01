"""Half-rise scheduling for a requested odd landing.
The original through-return controller remains authoritative on even flights.
On odd flights the shortened support is planned before IK on the ascent only.
The down-slope, top elevation and numbered two-step exit keep the requested geometry.
"""
from through_stairs12 import ThroughReturn,through,plan,power
from energy_stairs12 import *
from switchrun12 import branch,ledges,orient_world,time_sample,motion,continuous_path,free_hands,apply_lower,mirror
from landing12 import set_passes
from types import SimpleNamespace
from dataclasses import replace
from step_model12 import evaluate,steps

def adjust_schedule(g,p,request,short=1):
    k=g['k'];active=(k>=1)&(k<=g['n'])
    if p.skip!=2 or p.count%2!=1 or not (1<=short<=(request.highest+1)//2-2):
        raise ValueError('Single load must precede the final two upward passes')
    # The shorter load is usually the first. Move it to the second tread
    # when the approach calls for a long leading stride.
    ind=np.clip(2*k-(k>=short),0,p.count).astype(int)
    w=g['world']
    delta=np.diff(ind,prepend=0)
    dur=np.diff(g['times'],prepend=g['times'][0]-.268)
    shortened=k==short
    dur[shortened]=np.clip(dur[shortened]*.885,.203,.272)
    # Keep the last transfer and the fraction of the pivot devoted
    # to braking on compatible clocks. Tread coordinates do not move.
    landing=(request.highest+1)//2
    expected=0.282*request.turn_time+0.016*(request.rise-.153)/.038
    boost=np.maximum(.0,expected-dur)
    dur+=boost*smoother(k,landing-3.3,landing-.877)*(1.-smoother(k,landing,landing+1.3))
    if short==1:
        last=(k>=-2)&(k<=0)
        old=g['wide'][last]
        width=np.minimum(old,np.array([1.162,.975,.672])*(.942+.058*request.approach/4.1))
        set_passes(g,last,dur[last],width,p)
    set_passes(g,active,dur[active],delta[active]*p.tread,p)
    g['y']=w.levels[ind]
    g['anchor'][:,1]=g['y']
    # Redecode the learned knee and trunk conditions next to the shorter rise.
    size=delta.astype(float)
    count=(size>0).astype(float)
    n=count+np.roll(count,-1)
    mean=np.where(n>0.,(size+np.roll(size,-1))/np.maximum(n,1.),2.)
    g['ds']=np.clip(mean*p.tread,.218,.71)
    g['rs']=mean*p.rise
    g['phase']=evaluate(g['ds'],g['rs'],g['at_time'],g['run'],np.gradient(g['head'])*g['foot'],p.assertive)
    g['motion']=dict(zip(steps()['keys'].tolist(),g['phase'].transpose(2,0,1)))
    g['contacts']=ind
    assert np.allclose(g['center'][active,2]+.5*p.tread+.055,p.tread*ind[active],atol=.00001)
    assert np.array_equal(ind[k==(request.highest+1)//2],[request.highest])
class IrregularAscent(FlightEnergy):
    def __init__(self,p,request,short):
        self.force=request.strength;self.speed=request.approach;self.request=request
        self.schedule=make_plan(p,self.speed,self.force)
        self.surface=self.schedule['world']
        plan(self.schedule,p,request)
        adjust_schedule(self.schedule,p,request,short)
        Timeline.__init__(self,replace(p,seconds=self.schedule['total']))
        power(self,request)
def climb(p,cmd,short):
    a=IrregularAscent(p,cmd,short)
    posture=cmd.response
    if hasattr(cmd,"brake"):
        from staggered12 import respond_power
        respond_power(a,cmd)
    feet=[stair_foot(a,s)for s in (-1,1)]
    if hasattr(cmd,'runout'):
        from landing12 import light_steps
        light_steps(a,feet)
    from step_inertia13 import drift_in
    drift_in(a,feet)
    r=stair_legs(a,feet);a.arm_guard=guard_shin
    if hasattr(cmd,'runout'):
        from landing12 import accept_load
        accept_load(a,feet,r)
    torso(a,r);arms(a,r)
    a.world=r
    if posture:adjust(a,FreeTerrain(asdict(p),response=posture*.838))
    # Relax the neck separately on the flat sprint where earlier
    # programs had forced the head above an extended ribcage.
    power=a.rapid
    chest=mv(tr(a.R)@r[3],EY);neck=mv(tr(a.R)@r[4],EY)
    pitch0=np.arctan2(neck[:,2],neck[:,1]);bend=np.arctan2(chest[:,2],chest[:,1])
    uncurl=limit(bend+.066,.128,.717,.03)
    r[4]=a.R@xyz((uncurl-pitch0)*power*.88)@tr(a.R)@r[4]
    a.world=r
    if hasattr(cmd,'runout'):
        from landing12 import linked_upper
        linked_upper(a,r)
    x=fixq(from_world(a.root,r)[a.window].copy())
    assert np.isfinite(x).all()
    return x,a

def upward(p,short):
    # Retain the existing overrun only for the planned knee clearance
    # near the turn. Physical floor geometry is built from p below.
    count=p.highest+p.extra
    count=count+int(count%2==0)
    mid=(p.highest+1)//2
    path=Stairs(count=count,tread=p.tread,rise=p.rise,skip=2,period=p.period,tempo=1.,speed=p.speed,
                before=p.before,after=3,left_lead=(mid%2==1),gait='run',assertive=.932,effort=p.sprint,
                hz=p.hz,seed=p.seed)
    body,a=climb(path,p,short)
    g=a.schedule;ix=mid-g['k'][0]
    assert g['foot'][ix]==-1. and g['contacts'][ix]==p.highest
    return SimpleNamespace(x=body,at=g['times'][ix],t=a.t[a.window],sp=g,cmd=path)
def crossing(p,short):
    a=upward(p,short);b=branch(p,False)
    w=p.turn_time
    hz=p.hz
    end=.438*w+p.wait
    duration=a.at+end+b.t[-1]-b.at
    t=np.arange(round(hz*duration)+1)/hz
    tdiff=t-a.at
    # During an intentional hold the movement slows at the instant of
    # reversal. Feet continue through the load, even on a longer check.
    v=tdiff/w
    if p.wait:
        half=p.wait/(2*w);q=v-.138-half
        scale=.109+.46*half
        v-=half*(1.+np.tanh(q/scale))
    u=time_sample(a.x,t,a.t)
    d=time_sample(b.x,tdiff-end+b.at,b.t)
    u[:,:1]-=.5*p.exit
    offset=(p.highest+p.extra-1)*p.tread
    d=orient_world(d,180.)
    d[:,:3]+=V(p.exit*.5,p.rise*(p.highest+p.extra),offset)
    z0=(p.highest-.5)*p.tread
    q0=p.highest*p.rise
    return SimpleNamespace(cfg=p,a=a,b=b,t=t,hz=hz,clock=v,absolute=tdiff,sec=t[-1],phase=end,here=V(0.,q0,z0),
        y=q0,z=z0,zero=t*0.,in0=u,out0=d,start=a.at,finish=a.at+end,
        scene=ledges(np.arange(p.highest+p.extra)*p.tread,np.arange(p.highest+p.extra+1)*p.rise,
                 min(-2.,u[:,2].min()-1.91,d[:,2].min()-1.91),offset+1.23,width=1.82,name='楼梯中段折返'))
def uneven(spec,debug=False,*,short=1):
    p=ThroughReturn(**spec) if isinstance(spec,dict)else spec
    if p.stride==1 or p.highest%2==0:
        return through(p,debug)
    if not (5<=p.highest<=21) or p.stride!=2 or type(p.highest)!=int:
        raise ValueError('Expected a stair count from 5 to 22 and a step length of one or two')
    replace(p,highest=p.highest+1).closed()
    spec=p
    a=crossing(spec,short)
    motion(a)
    if spec.approach:continuous_path(a)
    if hasattr(spec,'brake'):
        from staggered12 import finish_clock
        finish_clock(a)
    apply_lower(a)
    if spec.approach:free_hands(a)
    x=fixq(from_world(a.root,a.r))
    if spec.turn=='left':x=mirror(x)
    a.events=[['踏上楼梯',float(a.a.sp['times'][1-a.a.sp['k'][0]])],['转肩刹步',float(a.start-.139)],
       ['重心换向',float(a.start+.139*spec.turn_time+spec.wait*.5)],['沿阶向下',float(a.finish)],
       ['冲出梯段',float(a.finish+a.b.sp['times'][a.b.sp['n']-a.b.sp['k'][0]]-a.b.at)]]
    a.body=x
    assert np.isfinite(x).all()
    return (x,a)if debug else x
