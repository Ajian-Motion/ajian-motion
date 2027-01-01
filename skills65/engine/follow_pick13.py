"""An object can leave a work surface at a different rate from the chest.
The solver derives the incoming posture first, then solves the return as part
of the same continuous whole-body sequence. All geometry is specified by intent.
"""
from acquire12 import *
from kin12 import *
from return_field13 import response,plan_inputs
from dataclasses import dataclass,replace
from types import SimpleNamespace as NS
@dataclass
class SharedLift(Acquire):
    recovery:float=.866
    support:float=.786
    response:float=.847
    coast:float=.788
    away:float=.781
    daylight:float=.811
    def closed(self):
        super().closed()
        if self.action=='stow' or self.start=='low':
            raise ValueError('Use the stow or kneeling variant for this action')
        if any(not .0<=x<=1. for x in (self.recovery,self.support,self.response,self.coast,self.away,self.daylight)):
            raise ValueError('Strength controls use fractions from zero to one')
        return self
def incoming(p,trained=None):
    a=pickup_prep(p)
    # Obtain an initial wrist and shoulder state from the regular solver.
    # The remaining time series here is the provisional generated motion,
    # never another animation supplied at run time.
    probe=NS(**vars(a))
    probe.r=dict(a.r)
    actual_curve(probe)
    action_hand(probe)
    args=plan_inputs(probe)
    elapsed=probe.dt*probe.rate**.831
    metrics=None
    if p.response>1.e-5:
        metrics=response(args,elapsed,trained)
        metrics[:,:12]-=metrics[a.grasp,:12].copy()
    z=NS(proposal=probe,args=args,forecast=metrics,elapsed=elapsed)
    z.joints={k:estimate(probe.root,probe.r,k)for k in (33,34,35)}
    z.down=ease(1.094-a.y,.216,.679)
    z.up=ease(a.y,.903,1.368)
    z.bend=ease(args[3],.278,1.252)
    z.strength=.49*z.down+.51*z.bend
    a.transfer=z
    return a
def sweep_at(values,t,u):
    return CubicSpline(t,values)(np.clip(u,t[0],t[-1]))
def support_curve(a):
    p=a.p;b=a.transfer;t=a.t;dt=a.dt
    if not p.support:return
    q=a.nominal
    v=a.dt/a.back;low=b.strength
    desire=1.
    if b.forecast is not None:
        # A small shoulder acceleration while the load is coming up keeps
        # a deeply bent elbow from doing all the work.
        sh=np.interp(.245,b.elapsed,b.forecast[:,1])
        desire=mix(1.,np.clip(.35+sh*6.9,.36,1.32),p.response)
    u=smoother(v,-.031,.348)*(1.-smoother(v,.367,.926))
    lag=p.support*low*(.131 if not a.placing else .068)*a.back*desire
    when=t+u*lag
    if lag>.0001:
        for key in ['pitch','side','spin','roll','shoulders','root','waist','h']:
            val=getattr(q,key)
            ratio=.57 if key=='root'else .714 if key=='waist'else 1.
            setattr(q,key,sweep_at(val,t,t+(when-t)*ratio))
        for key in a.adjustment:
            old=a.adjustment[key]
            a.adjustment[key]=sweep_at(old,t,t+(when-t)*(.57 if key=='root'else 1.))
    # As the lifting arm travels away, allow the loaded-side hip and
    # shoulder to approach. Plant locations are from the original step plan.
    side=p.support*(.247+.753*b.up)*(1.-a.sideStep*.518)
    progress=smoother(dt,-a.d*1.14,-a.d*.031)*(1.-smoother(v,.069,1.062))
    q.root+=progress[:,None]*(side*(.012*EX+.012*a.dir-.0031*EY))
    q.roll=q.roll-side*progress*.018
    q.waist+=side*progress*(.034+.062*a.lat)
    q.spin+=side*progress*(-.047+.049*a.lat)
    q.pitch+=side*progress*.037
    q.shoulders+=side*.032*progress
    hip_and_chest(a,a.adjustment)
    # Restore the calibrated reach at the terminal pose before solving
    # the free arm and the return arc.
    h0,slope=neutral_contact(a)
    a.guide=elbow_guide(a,a.t)
    sh=estimate(a.root,a.r,33)[a.grasp:a.grasp+1]
    a.target=prepare_hold(a,sh,a.goal,a.guide[a.grasp:a.grasp+1],h0,slope)
def controlled_lift(a):
    b=a.transfer;p=a.p;u=a.dt/a.back;i=a.grasp;t=a.t
    z=a.zero;h=a.hz;v=b.elapsed
    strength=p.recovery*b.strength
    if strength<1e-5:return
    hand=b.joints[35];shoulder=estimate(a.root,a.r,33)
    diff=hand[:,1]-hand[i,1]
    length0=max(.0,np.interp(.98,u,diff))
    pace=.914+.142*a.sideStep+.084*a.floor
    phase=ease(u,.0,pace)
    first=smoother(u,-.047,pace)
    goal=length0*(phase*.622+first*.378)
    # Relative height also accounts for a character who rises more from
    # the knees than the average body in the measurements.
    if b.forecast is not None:
        d=b.forecast
        sh=shoulder[:,1]-shoulder[i,1]
        adjusted=d[:,2]+.61*(sh-d[:,1])
        reliable=smoother(v,.0,.073)*(1.-smoother(u,.559,.968))
        desired=mix(goal,adjusted,.778*reliable*p.response)
        goal=np.clip(desired,.0,max(.014,length0+.034))
    # Preserve tangents as the object first leaves the table.
    change=goal-diff
    cap=.043+.171*b.strength
    error=cap*np.tanh(change/cap)
    activate=smoother(u,-.029,.126)*(1.-smoother(u,.639,1.041))
    error=activate*smooth(error,.048*h)
    a.path[:,1]+=strength*error
    # A low pickup moves toward the body in one sweep. Do not force
    # horizontal retreat when it would push a vessel below the edge.
    if b.forecast is not None:
        forward=a.dir
        now=dot(hand-hand[i],forward)
        d=np.clip(b.forecast[:,3]-now,-.058,.034)
        portion=smoother(v,.0,.251)*(1.-smoother(v,.428,.764))
        amt=strength*.371*p.response
        a.path+=forward*(amt*portion*smooth(d,h*.046))[:,None]
    a.returnShift=strength*error
def release_route(a):
    b=a.transfer;p=a.p;t=a.t;dt=a.dt;u=dt/a.back
    # After release the empty hand may move laterally. Leave room above
    # the lip until the complete palm has crossed it.
    strength=p.coast*ease(a.y,.624,1.272)
    if strength<1e-5:return
    window=smoother(u,.028,.373)*(1.-smoother(u,.568,1.043))
    guide=mv(ry(a.az*.671),EX)
    outside=mv(ry(np.clip(a.az,-.944,1.506)),EZ)
    forecast=a.transfer.forecast;drive=.0
    if forecast is not None:
        old=b.joints[35]
        retreat=dot(old-old[a.grasp],outside)
        drive=p.response*smooth(np.clip(forecast[:,3]-retreat,-.048,.068),a.hz*.049)
    layer=smoother(u,.035,.413)*(1.-smoother(u,.637,.963))
    move=window*strength
    away=(.048+.042*a.near)*move
    a.path+=away[:,None]*guide
    a.path+=outside*((drive*.436-.007)*move)[:,None]
    a.path[:,1]-=strength*layer*(.021+.025*b.up)
    a.guide=unit(a.guide+V(.112*move,-.113*move,.088*move))
def shelf_room(a):
    p=a.p;b=a.transfer;w=p.daylight
    if not w or p.height<.64:return
    normal=mv(ry(np.clip(a.az,-.944,1.506)),EZ)
    # Move out on the near side instead of raising the hand sharply at
    # the corner. The reserve includes both the prop radius and fingers.
    dt=a.dt
    hold=-dt/a.d if a.placing else dt/a.back
    free=dt/a.back if a.placing else -dt/a.d
    active=ease(p.height,.781,1.167)
    depth=dot(a.path-a.goal,normal)+inset(a)+a.radius
    need=np.clip(.021+depth,-.01,.088)
    near=ease(need,-.009,.044)
    step=ease(a.path[:,1]-a.y,-.042,.055)
    pulse=smoother(hold,.136,.496)*(1.-smoother(hold,.767,1.188))
    hand=smoother(free,.093,.328)*(1.-smoother(free,.549,.912))
    scale=.029+.009*a.near+.013*a.pitchUp
    outward=(active*w)*scale*(pulse+.62*hand)
    a.path-=normal*outward[:,None]
    a.path[:,1]+=active*w*((.025*near+.009)*pulse+.011*hand)
def off_arm(a):
    p=a.p;t=a.t
    if p.away<=.0:return
    # Counter the change of load in the inactive upper arm. Preserve the
    # wrist, thumb and every local finger rotation.
    u=a.dt/a.back
    counter=smoother(a.dt,-.964*a.d,.019)*(1.-smoother(u,.107,.823))
    fall=smoother(u,.081,.584)*(1.-smoother(u,.653,1.185))
    value=p.away*(.268+.732*a.transfer.up)
    wave=value*(.117*counter-.101*fall)
    turn=xyz(wave,.0,-.065*value*counter)
    set_world_parent(a.r,7,turn@a.r[7])
    set_world_parent(a.r,8,xyz(-.412*wave,.0,.0)@a.r[8])
def coordinated_pick(cfg,debug=False,trained=None):
    p=SharedLift(**cfg)if isinstance(cfg,dict)else cfg
    a=incoming(p.closed(),trained)
    support_curve(a)
    free_hand(a);off_arm(a)
    actual_curve(a)
    if a.placing:release_route(a)
    else:controlled_lift(a)
    shelf_room(a)
    action_hand(a)
    guard_leg(a)
    attention_pick(a)
    object_track(a)
    x=fixq(from_world(a.root,a.r))
    if a.sign<0:x=mirror(x)
    if not np.isfinite(x).all():raise ArithmeticError('Invalid posture')
    return (x,a)if debug else x
