"""Active change-of-direction residual, based on the acceleration required
by the chosen trajectory. Roll, unloading a leg, shoulder and wrist are linked.
Foot targets from the previous support solve remain the physical contacts.
"""
from kin12 import *
from dataclasses import dataclass
from feet12 import solve_legs
from direction13 import change_direction
from roundstep13 import arc
from cut13 import Redirect
from sweep13 import Sweep
from action12 import orient_world
from body12 import hand_basis,arm_axis

@dataclass
class Effort:
    weight:float=1.
    rolling:float=.126
    planted:float=.033
    torso:float=.147
    push:float=.062
    tension:float=.79

def field(a,b):
    n=a.p.hz;t=a.t
    curved=hasattr(a,'bend')
    if curved:
        form=a.bend
        angle=abs(form.turn);sign=np.sign(form.turn);u=t-form.centre
        v0=form.enter;v1=form.exit;vmin=form.apex
        span=np.clip(.244*form.width,.265,.718)
        v=a.v
        acc=np.gradient(v,t)
        activity=form.effort
    else:
        form=a.request;angle=abs(form.degrees);sign=np.sign(form.degrees)
        u=a.cut.u;v0=form.speed;v1=form.exit
        v=length(a.travel_velocity)
        vmin=float(v[abs(u)<.213].min());span=.326
        acc=np.gradient(smooth(v,n*.061),t)
        activity=np.clip(.477+form.urgency*.46,.0,.986)
    pace=.572*v0+.428*v1
    magnitude=ease(pace,2.143,4.41)
    strength=ease(abs(angle),51.,146.)*.59+.41
    force=smooth(abs(np.gradient(a.h,t))*v,n*.114)
    ratio=np.clip(vmin/max(1.,np.mean((v0,v1))),.0,1.)
    demand=np.arctan2(force,9.81)
    taper=1.-smoother(abs(u),span*1.08,span*2.78+.19)
    response=np.exp(-.5*((u+.092)/(span*.89))**2)
    loaded=ease(demand,.144,.617)
    release=ease(acc,.32,4.056)
    power=b.weight*magnitude*strength*activity
    line=power*taper
    toe_in=smoother(u,-span*.86,span*.513)
    tilt=power*taper*(.84*loaded+.16*response)
    pressure=power*(.781*response+.219*loaded)*taper
    return dict(arc=curved,power=line,force=force,roll=tilt,side=sign,press=pressure,launch=release,enter=toe_in,
          drop=(b.rolling if curved else b.planted)*pressure,u=u,span=span,ratio=ratio)
def update_load(a,b,signal):
    n=a.p.hz;delta=signal['drop'];s=signal['side'];w=signal['press'];tilt=signal['roll']
    r=a.world
    vertical=smooth(a.root[:,1],n*.091)
    oscillation=a.root[:,1]-vertical
    compensate=.49*w*oscillation
    # The maximum correction occurs while pressure is high. Avoid giving
    # a runner an extra jump or a raised foot at the turn apex.
    drop=delta+compensate
    a.root[:,1]-=drop
    weighted_tilt=tilt if signal['arc']else .74*w
    twist=s*(.106*w*(signal['enter']-.67))
    forward=signal['power']*signal['launch']
    pitch=(b.torso*(.45*w+.65*forward))
    if not signal['arc']:
        pitch*=.62
    angle=s*weighted_tilt
    rot={1:(pitch*.46,twist*.28,-.061*angle),
         2:(pitch*.89,twist*.62,-.084*angle),3:(pitch,twist,-.078*angle),
         4:(.54*pitch,.82*twist,-.037*angle),5:(.285*pitch,.44*twist,-.041*angle),
         6:(.973*pitch,twist,-.075*angle),32:(.973*pitch,twist,-.075*angle)}
    for j,(tip,yaw_delta,z)in rot.items():
        r[j]=r[j]@xyz(tip,yaw_delta,z)
    # Knee poles ease outward a little as load rises. The actual shoe
    # never changes its plant. Scope this change to the reaction envelope.
    for f in a.feet:
        free=1.-smoother(f['lock'],.08,.83)
        f['pole']+=f['s']*.068*w
        f['ank'][:,1]-=np.minimum(np.maximum(f['lift']*.36,0.),np.maximum(.0,drop*.61))*free
    solve_legs(a,a.feet,r)

def balance_arms(a,b,signal):
    w=signal['power'];drop=signal['press'];ex=signal['launch'];n=a.p.hz;t=a.t
    h=a.h;u=signal['u'];r=a.world
    bias=signal['side'];Q=ry(h)
    # Distal timing lags the shoulder response. Blend a running arc and
    # a counterweight gesture without detaching the wrists at the shoulder.
    braking=np.exp(-.5*((u+.188)/.182)**2)
    send=np.exp(-.5*((u-.142)/.176)**2)
    for j,s in [(7,-1),(33,1)]:
        side=s*bias
        thrust=side*(.215*braking-.287*send)*w*b.tension
        out=(.09*drop+.114*w*ex-.078*side*braking*w)*s
        tilt=-smooth(thrust-.093*drop,n*.038)
        lift=mv(tr(Q)@r[j],L[j+1])
        arm=-np.arctan2(lift[:,2],-lift[:,1])
        # Body-local follow-through carries energy into the next step.
        extra=b.push*w*np.clip(arm*.57,-.62,.62)
        delta=Q@xyz(tilt+extra,.026*s*drop,out)@tr(Q)
        r[j]=delta@r[j]
        far=np.interp(t-.065,t,tilt)
        fore=Q@xyz(.381*tilt+.562*far-.109*send*w,.044*s*drop,.682*out)@tr(Q)
        r[j+1]=fore@r[j+1]
        z=np.interp(t-.082,t,out)
        fwd_lag=np.interp(t-.052,t,far)
        palm=Q@xyz(.32*tilt+.693*fwd_lag-.109*send*w,.094*s*drop,.57*z)@tr(Q)
        r[j+2]=palm@r[j+2]
        # Finger bones are stored in world coordinates before packing.
        for f in range(j+3,j+18):
            if f in r:r[f]=palm@r[f]
def run_loaded(mode,params,debug,models=None,adjust=None):
    curved=mode=='Sweep'
    task=Sweep if curved else Redirect
    q=task(**params)if isinstance(params,dict)else params or task()
    if curved:raw,a=arc(q,True,models=models)
    else:raw,a=change_direction(q,True,model=models)
    b=adjust or Effort()
    signal=field(a,b)
    a.braking=signal
    if np.max(signal['power'])<.001:return (raw,a)if debug else raw
    update_load(a,b,signal)
    balance_arms(a,b,signal)
    x=fixq(from_world(a.root,a.world)[a.window].copy())
    if not curved and q.alignment:x=orient_world(x,q.alignment)
    if not np.isfinite(x).all():raise ArithmeticError('invalid body reaction')
    return (x,a)if debug else x
def loaded_arc(params=None,debug=False,*,models=None,adjust=None):
    return run_loaded('Sweep',params,debug,models,adjust)
def loaded_cut(params=None,debug=False,*,model=None,adjust=None):
    return run_loaded('Redirect',params,debug,model,adjust)
