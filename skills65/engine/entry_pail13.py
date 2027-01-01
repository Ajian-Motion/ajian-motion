"""13.1.2. Analytic rigid pail and surface. No recorded poses used for synthesis."""
import os
from pail_base13 import *
from pathlib import Path
from phase12 import limit
def predict(p,model):
    if model is None:
        with np.load(Path(os.environ['AM12_MODELS'])/'I132/lean.npz',allow_pickle=False)as data:model=dict(data)
    return dict(zip(model['labels'].tolist(),np.array([1.,p.speed-1.17,0.])@model['coef']))
def one_side(a,z,gain):
    p=a.p;s=a.s;e=a.e;u=a.t-a.t0;v=a.t1-a.t;h=a.hz
    # A liquid fraction is a relative loading hint. No water level is inferred
    # from the training labels. Shoulders stay mobile as the feet exchange.
    w=(.119+.881*e**.91)*gain
    steady=smoother(u,.083,.707+.083*e)*smoother(v,.075,.69+.078*e)
    traction=smoother(u,-.183,.038)*smoother(v,-.106,.105)
    push=(smoother(u,-.447,-.061)*smoother(u,.472,.029))
    release=smoother(v,-.358,.102)*smoother(v,.623,.154)
    ground=push+.81*release
    swing=smoother(u,.103,.594)*smoother(v,.106,.602)
    leg=mv(tr(a.R),a.base[85]-a.base[71])[:,2]*s
    gait=leg-smooth(leg,.295*h)
    phase=np.clip(gait/.38,-1.2,1.2)
    change=np.gradient(smooth(a.h,.106*h),a.t)
    lateral=np.clip(z['side'],.006,.032)
    debt=np.clip(-z['tilt'],1.3,5.5)
    high=np.clip(z['roll'],.46,7.8)
    a.root+=mv(a.R,V(-s*w*(lateral*(.68+.32*a.walk)*steady+.007*swing*phase+.006*ground),
             -w*(.032*push+.025*release+.008*steady+.005*traction),w*(.006*ground-.007*steady)))
    tilt=s*RAD*w*((debt+.91)*steady+.53*phase*swing+1.92*ground)
    roll=s*RAD*w*((high+1.)*steady+.44*swing*phase+2.35*ground)
    hip=s*RAD*w*((z['hip']+.38)*steady+.68*phase*swing)
    planar=w*steady*(.018+.041*phase)
    for j,d in [(1,hip),(2,1.12*tilt),(3,roll),(6,roll),(32,roll),(4,tilt*.64),(5,tilt*.197)]:
        a.r[j]=(a.R@xyz(0.,.047*planar*s,d)@tr(a.R))@a.r[j]
    # Open the free arm from the shoulder, preserving the original cadence.
    j=7 if s>0 else 33
    target=np.clip(z['free']-.168,.021,.077)
    flare=s*w*((target/.432+.076)*swing+.061*ground+.038*phase*swing)
    # Roll outward, away from the occupied side.
    steer=a.R@xyz(-planar*.54,0.,-flare)@tr(a.R)
    set_world_parent(a.r,j,steer@a.r[j])
    a.tension=w;a.travel=steady;a.phase=phase
    a.turn=change
def desired(a,d,gain):
    p=a.p;s=a.s;e=a.e;t=a.t;h=p.hz
    # Allow the working hand to drift behind the shoulder as the body
    # accelerates. Keep the handle outside the whole moving knee.
    j=35 if s>0 else 9
    base=mv(tr(a.R),a.base[j]-a.base[1])
    q=a.phase
    shoulder=estimate(a.root,a.r,j-2)
    f=mv(tr(a.R),shoulder-a.root)
    ratio=np.clip(d['depthSD']/.113,.114,.275)
    reach=.178+p.radius-.023*e
    off=reach+.014*q-.024*np.clip(s*a.turn,-.68,.68)
    fore=.038+mix(.531,ratio,e)*base[:,2]
    knee=84 if s>0 else 70
    lateral=mv(tr(a.R),a.base[knee]-a.root)[:,0]*s
    proximity=limit(smooth(lateral,.085*h)+p.radius+.068-off,.0,.094,.009)
    off+=proximity+.01*e
    arm=np.clip(d['elbow'],9.,27.)*RAD
    stretch=.436+.011*e-.011*np.cos(q*1.7)-.031*(arm-.234)
    drop=np.sqrt(np.maximum(.08,stretch**2-(s*(off+.023)-f[:,0])**2-(fore-f[:,2])**2))
    y=f[:,1]-drop-.042+.008*np.sin(2.21*t)
    y=mix(-.119-.017*e,y,a.travel)
    # Follow the handle until the support has actually changed.
    start=.006+.032*e
    A=smoother(t,a.t0+start,a.t0+.618+.183*e)
    B=smoother(t,a.t1-.663-.212*e,a.t1-.017)
    pos=a.root+mv(a.R,V(s*off,y,fore))
    target=mix(mix(a.grips[0],pos,A[:,None]),a.grips[1],B[:,None])
    return mix(aim(a),target,min(1.,gain))
def dynamics(a,hand):
    # Damped pendulum about the two handle pivots. The bucket stays close
    # to vertical. A second bounded mode inclines the visible water surface.
    p=a.p;t=a.t;h=a.hz;e=p.fill
    acc=mv(tr(a.R),np.gradient(np.gradient(smooth(hand,.073*h),t,axis=0),t,axis=0))
    gate=smoother(hand[:,1]-p.handle-p.height,.012,.147)
    def response(w,atten,damping,amp):
        v=0.;x=0.;result=[]
        for i,force in enumerate(atten):
            v+=(w*w*(force-x)-2*damping*w*v)/h
            x+=v/h
            if gate[i]<.001:x=v=0.
            result.append(x)
        return gate*amp*np.tanh(np.asarray(result)/amp)
    w=np.sqrt(9.81/(p.handle+.033))
    theta=response(w,-acc[:,2]/9.81,.361+.373*e,.247-.123*e)
    bob=hand-mv(a.R@xyz(theta),EY)*(p.handle+.029)
    waterAcc=mv(tr(a.R),np.gradient(np.gradient(smooth(bob,.072*h),t,axis=0),t,axis=0))
    ampl=.106+.049*np.sin(PI*e)-.044*e
    pitch=response(12.1,waterAcc[:,2]/9.81,.468,ampl)
    roll=response(11.3,-waterAcc[:,0]/9.81,.477,ampl)
    return theta,xyz(pitch,0.,roll)
def contact19(a,goal):
    s=a.s;z=a.zero;h=a.hz
    guide=mv(a.R,V(.631*s+z,-.161+z,-1.+z))
    inward=mv(a.R,V(-s+z,-.127+z,.056+z))
    direction=mv(a.R,V(-s*.098+z,z,1.+z))
    rq=simple_request(goal,direction,inward,guide,hold=a.hold,grip=a.close,bend=.251,smooth=.024)
    # Only the instant at the grounded handle can demand root travel.
    # During the carry, the hand steers a freely moving bucket.
    # Spread that one constraint smoothly over the reach and recovery.
    for _ in range(2):
        error=grasp_arm(a,s,rq,False).excess
        for tc in (a.t0,a.t1):
            u=a.t-tc
            pinned=error[int(round(tc*h))]
            relief=smoother(u,-.57,-.072)*smoother(u,.59,.088)
            a.root+=pinned[None,:]*relief[:,None]
    legs_from_anchors(a.root,a.r,a.feet,h,.147,.055,heading=a.h)
    res=grasp_arm(a,s,rq)
    a.wrist=res
    on=smoother(a.t,a.t0,a.t0+.104)*smoother(a.t,a.t1,a.t1-.101)
    return mix(goal,res.point,on[:,None])
def revised(cfg,model=None):
    cfg=dict(cfg)
    gain=cfg.pop('balance',1.)
    if not 0.<=gain<=1.2:raise ValueError('balance')
    p=Pail(**cfg).check()
    a=layout(p)
    d=predict(p,model)
    one_side(a,d,gain)
    y=desired(a,d,gain)
    grip=contact19(a,y)
    arc,surface=dynamics(a,grip)
    a.arc=arc
    return assemble(a,grip,arc,surface)
def solve_preset(mode,cfg):
    if mode!='PailBalance':raise ValueError(mode)
    x,a=revised(cfg)
    return x,object_tracks(a.scene,a.hz,len(x)),a.events
