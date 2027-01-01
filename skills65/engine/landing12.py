"""Transition from a stepped descent to a flat floor.
Independent control of the lead loading leg, trailing recovery, two
short redirection steps and the later return to normal running."""
from staggered12 import FlowReturn,power_return
from energy_stairs12 import *
from kin12 import from_world,fixq,EY,EX,EZ
@dataclass
class QuickReturn(FlowReturn):
    approach:float=4.49
    runout:float=2.821
    softness:float=1.
    carriage:float=.951
    def closed(self):
        super().closed()
        assert 1.97<=self.runout<=4.79 and .0<=self.softness<=1. and .0<=self.carriage<=1.21
        return self
def set_passes(g,idx,durations,widths,p):
    k=g['k']
    dur=np.diff(g['times'],prepend=g['times'][0]-(g['times'][1]-g['times'][0]))
    dr=widths-g['wide'][idx]
    delta=np.zeros_like(dur)
    delta[idx]=dr;delta=np.cumsum(delta);delta-=delta[k==0][0]
    g['wide'][idx]=widths
    for key in ['center','anchor']:g[key][:,2]+=delta
    dur[idx]=durations
    time=np.cumsum(dur);time-=time[k==-p.before][0]
    g['times']=time;g['total']=float(time[k==g['n']+p.after][0])
    g['at_time']=.5*(dur+np.roll(dur,-1))
    g['world'].path=g['center'][(k>=-p.before)&(k<=g['n']+p.after)]
def exit_profile(g,p,request):
    k=g['k'];n=g['n']
    i=k>n;u=k[i]-n
    stride=p.tread;speed=request.runout;duration=request.descend
    # Alternating short placements before widening after the second
    # landing. Preserve cadence through the bottom. Widen without bobbing.
    final=60./np.interp(speed,[1.94,2.52,3.5,4.43,5.3],[173.,179.,194.,208.,218.])
    unitStep=np.clip(stride+.067,.334,.424)
    last=final*speed
    duration0=.71*duration+.29*.241
    response=smoother(u,.42,5.016)
    phase=duration0+(.079*duration0)*(1.-response)
    d=mix(phase,final,response)
    w=mix(unitStep,last,smoother(u,.041,5.377))
    w[0]=unitStep
    w[1]=min(w[1],.531)
    set_passes(g,i,d,w,p)
def ascent_profile(g,p,request):
    if p.skip>1:return
    # The last step is short because the tread is short. Avoid shortening
    # the penultimate flat stride to the length of a stair as well.
    k=g['k'];i=k<=0
    u=k[i];dt=np.gradient(g['times'])[i]
    w=g['wide'][i]
    w[-4:]=np.maximum(w[-4:],[.958,.882,.764,.538])
    time=np.diff(g['times'],prepend=g['times'][0]-.293)[i]
    time[-3:]=np.minimum(time[-3:],[.288,.271,.25])
    set_passes(g,i,time,w,p)
class CompactEnergy(FlightEnergy):
    def __init__(self,p,speed,force,request):
        self.force=force;self.speed=speed;self.request=request
        self.schedule=make_plan(p,speed,force)
        self.surface=self.schedule['world']
        if p.rise<0.:exit_profile(self.schedule,p,request)
        else:ascent_profile(self.schedule,p,request)
        if hasattr(request,'small_steps'):
            from through_stairs12 import plan
            plan(self.schedule,p,request)
        Timeline.__init__(self,replace(p,seconds=self.schedule['total']))
        if hasattr(request,'small_steps'):
            from through_stairs12 import power
            power(self,request)
            if hasattr(request,'release_gain'):
                from compact_recovery12 import transfer
                transfer(self,request)
def trailing(a,f):
    g=a.schedule;n=g['n'];s=f['s'];hz=a.p.hz;h=abs(a.p.rise)
    k,u=indices(a,s);idx=g['k'][k]-n
    ip=np.flatnonzero(g['k']==n)[0]
    drop=idx==0
    # When the trailing ankle clears the final edge, the ground is already
    # flat under the foot. Stop charging the full two-riser swing.
    m=drop*smoother(u,-.891,-.472)*(1.-smoother(u,.593,.955))*a.request.softness
    interior=(idx<0)*smoother(u,-.85,-.41)*(1.-smoother(u,.484,.864))*a.request.softness
    low=drop*smoother(u,-.559,-.292)*(1.-smoother(u,.284,.702))*a.request.softness
    sl=idx==1
    ordinary=sl*smoother(u,-.887,-.404)*(1.-smoother(u,.35,.844))*a.request.softness
    floor=f['ank'][:,1]+a.groundY
    oldh,z0=rocker(f['p'],f['toe'])
    ankle=f['p'].copy();toe=f['toe'].copy()
    amount=1.-.317*m-.171*interior-.258*ordinary
    if hasattr(a.request,'yielding'):
        from soften_exit12 import pitch_weights
        amount*=pitch_weights(a,idx,u)
    ankle*=amount;toe*=amount
    # Bend less once the foot is clear of the step. Feed the new
    # geometry to the whole leg solve instead of rotating a single knee.
    h1,z1=rocker(ankle,toe)
    z=f['ank'][:,2]-.549*(z0-z1)
    y=floor-oldh+h1
    y-=interior*np.minimum(.039,.214*h)*smoother(u,-.354,.014)*(1.-smoother(u,.232,.604))
    rise=h*np.clip(1.-smoother(u,-.489,.297),0.,1.)
    air=(.026+.011*np.sin(u*4.1))*np.cos(np.clip(u,-1,1)*PI*.5)**2
    y=mix(y,rise+h1+air+g['y'][ip],m)
    y-=ordinary*.018
    if hasattr(a.request,'yielding'):
        from soften_exit12 import lower_arc
        y,z=lower_arc(a,f,idx,u,y,z,ankle,toe)
    # Maintain the forefoot on the actual last tread. Only then allow
    # the heel to sweep forward and down.
    pos=f['ank'].copy();pos[:,2]=z
    edge=step_clearance(a.surface,pos,f['yaw'],ankle,toe,buffer=.004)
    add=envelope(edge+.001-y,a.dt,.048)
    y+=add
    active=(g['k'][k]>=1)&(idx<=2)
    d=smooth((y-floor)*active,.018*hz)
    f['ank'][:,1]+=d;f['ank'][:,2]=smooth(z,.009*hz)
    f['p']=ankle;f['toe']=toe
    f['lift']=np.maximum(.0,f['lift']+d+oldh-h1)
    f['bend']-=RAD*(24.*low+7.8*interior+7.6*ordinary)
    f['relative_pitch']=ankle
def light_steps(a,feet):
    if a.p.rise>0:return
    p=a.request;phase=a.passClock-a.schedule['n'];hz=a.p.hz
    for f in feet:trailing(a,f)
    # Settle over the support foot. Make delayed running depth independent
    # of assumed horizontal speed at the beginning of the stair descent.
    hold=smoother(phase,-1.37,-.113)*(1.-smoother(phase,1.282,3.266))
    v=a.depth
    a.root[:,2]+=p.softness*hold*(.059-v)
    a.preload+=.018*a.stair*p.softness*(1.-smoother(phase,-1.11,-.135))
    a.preload-=.012*np.exp(-((phase-.04)/.36)**2)
    a.vertical*=1.-.231*hold
    if hasattr(a.request,'yielding'):
        from soften_exit12 import carry
        carry(a,phase)
def accept_load(a,feet,r):
    """Blend projected support intervals, then respect the pair of
    attainable leg lengths with one common hip height. No knee clamping."""
    g=a.schedule;n=g['n'];hz=a.p.hz;k=a.passClock;w=k-n
    if a.p.rise>0:return
    unload=a.request.softness
    for f in feet:
        side=f['s']
        mid,u=indices(a,side)
        index=np.where(u<0.,mid-1,mid+1)
        # In mid swing both envelopes vanish. Each stance has a single
        # anchor including the foot at the bottom landing.
        slot=g['k'][index];age=k-slot
        count=slot-n
        enter=smoother(age,-.493,-.254)
        leave=1.-smoother(age,.196,.536)
        window=enter*leave
        initial=(count==0)
        around=unload*smoother(w,-1.05,-.51)*(1.-smoother(w,1.85,3.18))
        hold=window*around
        v=f['ank'].copy()
        ground=g['anchor'][index]
        h,depth=rocker(f['p'],f['toe'])
        aim=ground+mv(ry(f['yaw']),V(.0,h+.0013,depth))
        v+=smooth((aim-v)*hold[:,None],.018*hz)
        # Lift the recovering leg over the support instead of pushing its
        # heel forward along the ground as it catches up.
        on=(g['k'][mid]-n==1)
        free=on*smoother(u,-.68,-.352)*(1.-smoother(u,.354,.723))
        wave=np.maximum(.0,1.-np.abs(u))
        arc=.034*free*wave**.52
        v[:,1]+=arc
        anchor=g['anchor'][mid-1];goal=g['anchor'][mid+1]
        travel=smoother(u,-.636,.668)
        desired=mix(anchor[:,2],goal[:,2],travel)+.541*depth
        v[:,2]+=free*.476*(desired-v[:,2])
        # Floor is evaluated for the swept toe and heel separately.
        clearing=step_clearance(a.surface,v,f['yaw'],f['p'],f['toe'],buffer=.004)
        v[:,1]+=envelope(clearing-v[:,1]+.0012,a.dt,.047)*smoother(w,-2.1,-1.28)
        if hasattr(a.request,'release_gain'):
            from compact_recovery12 import float_to_step
            v=float_to_step(a,side,v,f['p'],f['toe'])
        f['ank']=v
    if hasattr(a.request,'yielding'):
        from soften_exit12 import absorb
        absorb(a,feet,w)
    settle_reach(a,feet,r[1])
    solve_legs(a,feet,r)
def linked_upper(a,r):
    p=a.p;c=a.request;up=p.rise>0
    k=a.passClock;g=a.schedule;hz=p.hz
    w=smoother(k,-1.78,.511)if up else 1.-smoother(k,g['n']-.329,g['n']+2.439)
    arrival=np.exp(-((k-g['n']-.03)/.807)**2) if not up else 0.
    # Residual body travel after subtracting change of terrain height.
    varying=a.root[:,1]-smooth(a.root[:,1],.196*hz)
    load=-np.tanh(3.48*np.gradient(smooth(varying,hz*.031),a.t))
    strength=c.carriage*w
    lean=(.058 if up else .041)*strength+.053*arrival+.022*strength*load
    for j,scale in [(2,.861),(3,1.),(4,.697),(5,.347),(6,.816),(32,.816)]:
        r[j]=a.R@xyz(lean*scale)@tr(a.R)@r[j]
    # Move shoulder girdle gently before the change in foot support.
    for s,j in [(-1,6),(1,32)]:
        y=s*(.041*arrival+.035*strength*load+.054*strength*np.sin(2.*PI*a.phi+.474)*s)
        r[j]=a.R@xyz(.0,.0,y)@tr(a.R)@r[j]
    if hasattr(c,'yielding'):
        from soften_exit12 import shoulder_action
        shoulder_action(a,r,load)
def rapid(cfg,debug=False):
    if isinstance(cfg,dict):cfg=QuickReturn(**cfg)
    return power_return(cfg,debug)

