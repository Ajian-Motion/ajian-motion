"""Signed lateral steps. A positive distance moves the character to her right.
Learned open/close trajectories, contact-aware retargeting and a live forward exit.
"""
from rest12 import *
from feet12 import vertical,straight_hip
from body12 import arms,torso
from kin12 import EX,EY,EZ
from couple12 import joint_solve
from dataclasses import replace
import math

@dataclass
class Side:
    distance:float=.48
    hz:int=60
    heading:float=0.
    count:int=0
    wait:float=.55
    settle:float=.88
    life:float=.85
    tempo:float=1.
    seed:int=244
    stance:float=.173
    look:float=16.
    forward:float=0.
    speed:float=1.23
    turn:float=0.
    version:str='D_multi'
    response:float=.81
    first_release:bool=False

@lru_cache(1)
def curves():
    with np.load(model_folder()/'M3/side.npz')as file:return dict(file)

def measured(dist):
    data=curves()
    v=data['nodes']
    z=np.clip(dist,*v[[0,-1]])
    p=CubicSpline(v,data['profiles'],axis=0)(z)
    dur=CubicSpline(v,data['stats'][:,2:],axis=0)(z)
    return p,dur

def lateral(cfg,debug=False):
    if isinstance(cfg,dict):cfg=Side(**cfg)
    p=cfg
    dist=abs(p.distance)
    assert .149<=dist<=8. and .64<=p.tempo<=1.47 and .12<=p.stance<=.27
    rate=1 if p.distance>0 else -1
    n=p.count if p.count else max(1,int(np.ceil((dist-.092)/.51)))
    if dist/n>.662 or dist/n<.145:raise ValueError('requested side step is out of range')
    vals=np.random.default_rng(p.seed+662)
    dd=np.full(n,dist/n)
    if n>1:
        pattern=vals.uniform(-.046,.046,n)*p.life
        dd=dd*(1+pattern-pattern.mean())
    data=curves();A=data['names'].tolist()
    y,duration=measured(dd)
    duration/=(p.tempo*(1.+vals.uniform(-.042,.042,(n,1))*p.life))
    if n>1:
        duration[:-1,1]*=.78
        duration[1:,0]*=.82
    start_edge=p.wait+np.r_[0,np.cumsum(duration.sum(1))]
    peak=start_edge[:-1]+duration[:,0]
    seconds=start_edge[-1]+p.settle
    # Weight transfer is present *before* the first shoe travels.
    config=Idle(seconds=seconds,hz=p.hz,seed=p.seed,life=p.life,stance=p.stance,
                stagger=.045*rate,support=-.024*rate,heading=p.heading)
    a=Still(config)
    t=a.t;z=a.q0
    a.peaks=peak;a.edges=start_edge;a.steps=n
    a.total_x=dist*rate
    a.side_move=True
    yint=.046*p.hz
    before=smoother(t,start_edge[0]-.36,start_edge[0]+.05)
    after=smoother(t,start_edge[-1]-.035,start_edge[-1]+.45)
    live=before*(1.-after)
    arm=smoother(t,start_edge[0]-.18,peak[0]-.067)*(1.-smoother(t,peak[-1]+.24,start_edge[-1]+.43))
    # Iterating over whole steps (not frames) keeps neighbouring stance states consistent.
    foot=np.zeros((len(t),2))
    lift=np.zeros_like(foot);toe=np.zeros_like(foot);sw=np.zeros_like(foot)
    transfer=z.copy()
    profiles=z[:,None]+np.zeros(len(A))
    weight=z.copy()
    motions=[]
    for k in range(n):
        tau=(t-peak[k])/np.where(t<peak[k],duration[k,0],duration[k,1])
        u=np.clip(tau,-1.52,1.52)
        z1=CubicSpline(data['time'],y[k],axis=0)(u)
        raw=dict(zip(A,z1.T))
        # A fade is only needed between neighbouring steps. Do not fade to
        # a fictitious zero-knee pose between the last contact and quiet stance.
        w=(ease(tau,-1.31,-.75) if k else np.ones_like(tau))*(1.-ease(tau,.77,1.29) if k+1<n else 1.)
        if p.first_release:
            w=ease(tau,-1.31,-.75)*(1.-ease(tau,.77,1.29))
        elif k==0 or k==n-1:
            qhold=np.clip(tau,-1.04 if k==0 else -1.52,1.06 if k==n-1 else 1.52)
            z1=CubicSpline(data['time'],y[k],axis=0)(qhold)
        weight+=w
        if p.response>0:
            from response12 import wave as response_wave
            motions.append((response_wave('side',dd[k],tau*1.52,0,p.seed+199*k,p.life),w))
        profiles+=z1*w[:,None]
        move=raw['root']
        move=mix(0.,move,ease(tau,-1.19,-.71))
        move=mix(move,1.,ease(tau,.72,1.12))
        transfer+=move*dd[k]
        for j,(pre,tag,bound)in enumerate([('r','advance',-1.),('l','following',0.)]):
            d=tau-bound
            v=raw[tag]
            # The foot in stance leads the timing. Remove small residual sliding
            # at both ends of the learned path without holding the pelvis still.
            q=mix(0.,v,ease(d,-.09,.265))
            q=mix(q,1.,ease(d,.705,1.045))
            q=smooth(clip01(q),.024*p.hz)
            flight=ease(d,-.06,.26)*(1.-ease(d,.78,1.05))
            free=np.sin(q*PI)
            foot[:,j]+=q*dd[k]
            minlift=(.026+.026*dd[k])*np.maximum(0,free)**.66
            lift[:,j]+=np.maximum(.65*raw[pre+'height']*flight+minlift*.57,minlift*.81)
            toe[:,j]+=raw[pre+'p']*flight+.056*np.sin(2*PI*q)*free
            sw[:,j]+=free
    parts=smooth(profiles/np.maximum(weight[:,None],.21),yint)
    y=dict(zip(A,parts.T))
    g=live
    # A succession of sidesteps has a single continuous centre of gravity.
    delta=transfer
    a.path=mv(a.R,V(rate*smooth(delta,yint),z,0))
    w0=rate*(-.033+.064*smoother(t,peak[0]-.052,start_edge[-1]-.078))
    if p.first_release:w0=rate*(-.033+.064*after)
    rest=stance_signal(t,p.seed,p.stance,.045*rate,w0,p.life)
    a.rest_signal=rest
    side=rest['weight']*(1-g)+rate*(-.036*np.exp(-((t-start_edge[0]-.016)/.206)**2)+
                                          (.028*smoother(t,peak[-1]-.012,start_edge[-1]-.058)+.005*np.exp(-((t-start_edge[-1]+.115)/.162)**2)))*g
    if p.first_release:
        side=rest['weight']*(1-g)+rate*(-.036*np.exp(-((t-start_edge[0]-.016)/.206)**2)+
            .025*np.exp(-((t-start_edge[-1]+.045)/.198)**2))*g
    a.sway=side
    a.depth=mix(rest['depth']-.043,y['z']*.78,g)
    a.vertical=y['y']*.94*g
    a.root=a.path+mv(a.R,V(side,z,a.depth))
    a.bias=(rest['height']-.903)*(1-g)
    a.walkweight=g;a.armlife=a.one;a.armrest=1-arm
    a.add_hip_pitch=(rest['hip_pitch']+.042)*(1-g)+.041*g
    a.head_idle=1.-g*.71
    a.pose_lead=.021*rate*arm
    # Look in the direction of travel before the first step, then refocus in front.
    look=ease(t,start_edge[0]-.405,peak[0]-.199)*(1.-smoother(t,peak[-1]-.051,start_edge[-1]+.279))
    a.gaze_lead=rate*(p.look*RAD*look+y['head']*.54*g)
    a.eyes=.041*look
    f=a.y
    f['hip_yaw']=mix(rest['hip_yaw'],rate*y['hip'],g)
    f['chest_yaw']=mix(rest['chest_yaw'],rate*y['chest']*1.06,g)
    f['chest_roll']=mix(rest['chest_roll'],rate*y['shoulder'],g)
    f['hip_roll']=mix(rest['hip_roll'],rate*y['roll'],g)
    f['side_bend']=mix(-rest['tilt'],rate*y['lean'],g)
    f['pitch']=mix(rest['pitch'],y['pitch'],g)
    feet=[]
    for s in [-1,1]:
        j=0 if s==rate else 1
        pre='r'if j==0 else 'l'
        name='r_'if s>0 else'l_'
        # Hand amplitudes follow the side of the opening foot, not a reflected camera.
        f[name+'up_arm']=y[pre+'upper']*.98
        f[name+'fore']=y[pre+'fore']-.065
        f[name+'out_arm']=y[pre+'outward']*(s*rate)*.93
        f[name+'out_fore']=y[pre+'spread']*(s*rate)+.052
        q=sw[:,j]
        ddx=foot[:,j]*rate
        dx=s*.5*p.stance+ddx
        dz=-.043+.0225*s*rate+.024*q
        pitch=smooth(toe[:,j],.025*p.hz)
        b=.71*pitch
        h,dz0=rocker(pitch,b)
        yaw=a.h+s*(.153+.205*q+.038*ease(abs(foot[:,j]),.01,.24))
        base=mv(a.R,V(dx,z,dz))
        ankle=base+mv(ry(yaw),V(0,h+lift[:,j],dz0))
        bend=mix(rest[name+'knee'],y[pre+'knee']*.899,g)
        f0=dict(s=s,p=pitch,toe=b,ank=ankle,yaw=yaw,lock=1-ease(q,.003,.155),
              anchor=base,phase=.14+q*.44,lift=lift[:,j],floor=h,bend=bend,
              pole=s*(.10+.214*g+.088*q)+.62*f['hip_yaw'],rom=q)
        feet.append(f0)
    if p.response>0.:
        from response12 import combine_steps,apply_signal
        coefficients=combine_steps(t,motions,p.hz)
        apply_signal(a,coefficients,rate,g,arm,p.response)
    r={0:np.broadcast_to(ID,(len(t),3,3)),1:straight_hip(a)}
    vertical(a,feet,r[1]);joint_solve(a,feet,r[1])
    solve_legs(a,feet,r);torso(a,r);arms(a,r)
    a.world=r;a.feet=feet
    body=from_world(a.root,r)
    if p.forward>0:
        from exit12 import sideways_forward
        body,a=sideways_forward(p,body,a)
    return (body,a)if debug else body
def clip01(y):return np.clip(y,0.,1.)
