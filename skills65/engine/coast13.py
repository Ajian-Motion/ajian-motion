"""M9B. A turn around the outside foot. Separate the approach path,
the load-bearing contact and the recovery of the unloaded leg. Use the
regressed profile only in the surrounding strides. Feet and gaze never stop.
"""
from knee_curve13 import rolling_bend,Redirect
from arc_basis13 import *
from dataclasses import dataclass
from feet12 import bend_chain

@dataclass
class Transfer:
    pitch:float=.511
    lean:float=.813
    yaw:float=.698
    arm:float=.824
    drag:float=.205
    rebound:float=.256
    toe:float=.652
    width:float=.86
    tempo:float=1.
    pitchFollow:float=.776
    head:float=.68

def normcap(x,maxval):
    return unit(x)*(maxval*np.tanh(length(x)/maxval))[:,None]

def arc_input(x,a):
    q=a.request
    t=np.arange(len(x))/q.hz;rel=t-q.before
    v=length(flat(np.gradient(smooth(x[:,:3],.079*q.hz),t,axis=0)))
    fraction=np.min(v[abs(rel)<.239])/(.5*(q.speed+q.exit))
    i=a.exitSwing['t0'];l=a.exitSwing['t1']
    duration=a.m09['end']-a.m09['start']
    return t,rel,(t-i)/(l-i),conditions(q.speed,q.exit,q.degrees,np.clip(fraction,.541,.991),l-i,duration)

def return_leg(p,r,j,s,phase,go,src,c,h):
    # Translate the full support, not the heel while it bears weight. This
    # correction is small: the ankle still runs under the body on the exit.
    f=ry(atan_h(p[83]-p[69]))
    sign=V(s,1.,1.)
    hip=p[j];knee=p[j+1];foot=p[j+2]
    upper=knee-hip;shin=foot-knee
    A=length(L[j+1]);BB=length(L[j+2])
    stage=smoother(phase,-1.14,-.584)*(1.-smoother(phase,.084,.447))
    target=np.argmin(abs(phase+.217))
    basis0=f[target]
    delta=go[target,6]-src[target,6]
    offset=basis0@EX*(s*.127*np.tanh(delta/.124)*c.width)
    swing=smoother(phase,-.041,.263)*(1.-smoother(phase,.515,.959))
    # Avoid splaying the free knee by chasing an average lateral endpoint.
    vect=(go[:,6:9]-src[:,6:9])*[.16,.448,.715]
    goal=foot+stage[:,None]*offset+mv(f,normcap(vect*sign,.082))*(c.rebound*swing)[:,None]
    reach=goal-hip
    # Bound horizontal offsets near extension, taking available slack into account.
    baseline=length(foot-hip)
    over=np.maximum(0.,length(reach)-baseline)
    slack=np.maximum(0.,A+BB-baseline-.0003)
    factor=slack/(slack+.71*over+.000007)
    factor=smooth(factor,.020*h)
    goal=mix(foot,goal,factor[:,None])
    hint=upper+mv(f,normcap((go[:,3:6]-src[:,3:6])*sign,.07))*(swing*c.drag)[:,None]
    knee1,foot1=bend_chain(hip,goal,hint,A,BB)
    r[j]=align(upper,knee1-hip)@r[j]
    r[j+1]=align(shin,foot1-knee1)@r[j+1]
    # Guide the shoe along the trailing shin, rolling it only once airborne.
    toe=p[j+3]-foot
    targetdir=unit(mv(f,go[:,9:12]*sign))
    rv=rotvec(align(toe,targetdir))
    carry=normcap(rv,.53)*(swing*c.toe)[:,None]
    adj=expv(smooth(carry,.026*h))
    r[j+2]=adj@r[j+2];r[j+3]=adj@r[j+3]

def settle_chest(p,r,s,u,rel,go,src,c,h):
    facing=atan_h(p[33]-p[7]);rot=ry(facing)
    influence=smoother(u,-1.37,-.579)*(1.-smoother(u,.944,1.731))
    # The entrance pose comes from the gait solver. Carry the local change
    # of inclination through the step; high effort is never forced on an easy turn.
    sway=smoother(u,-.17,.642)
    lower=np.argmin(abs(u+.693))
    start=go[lower,0]
    demand=go[:,0]-start
    ref0=src[lower,0]
    offset=mix(ref0*.68,start*.721,sway)
    bend=(demand+offset-src[:,0])*c.pitch
    # Lean into the new trajectory before the arm counter-swing.
    bank=(go[:,1]-src[:,1])*s*c.lean*mix(.406,1.,smoother(u,-.526,.077))
    turn=wrap(go[:,2]-src[:,2])*s*c.yaw
    rv=V(.196*np.tanh(bend/.196),.242*np.tanh(turn/.242),-.259*np.tanh(bank/.227))
    rv=smooth(rv*influence[:,None],h*.032)
    def corr(gain):return rot@expv(rv*gain)@tr(rot)
    lower=corr(c.pitchFollow)
    adj=corr(1.)
    r[2]=lower@r[2];r[3]=adj@r[3]
    r[4]=corr(1.-.53*c.head)@r[4];r[5]=corr(1.-c.head)@r[5]
    return adj,atan_h(mv(adj,p[33]-p[7])),influence

def swing_arms(p,r,s,t,go,src,c,h,adj,facing,influence):
    basis=ry(facing)
    for i,j in enumerate([7 if s==-1 else 33,33 if s==-1 else 7]):
        k=18+i*6
        m=V(s,1.,1.)
        aim=go[:,k:k+6]
        elbow=aim[:,:3].copy()
        palm=aim[:,3:].copy()
        anchor=(t>=-.632)&(t<=.87)
        # Regression shrinks phase peaks. Keep the oscillation around each
        # arm's local mean and stay inside a smooth travel envelope.
        palm[:,2]+=c.drag*(palm[:,2]-np.mean(palm[anchor,2]))
        elbow[:,2]+=c.drag*(elbow[:,2]-np.mean(elbow[anchor,2]))
        w=c.arm*influence
        upper=p[j+1]-p[j];fore=p[j+2]-p[j+1]
        a=mv(adj,upper);b=mv(adj,fore)
        expected=mv(basis,palm*m)
        proposed=a+b+normcap(expected-a-b,.32)*w[:,None]
        hint=mix(a,mv(basis,elbow*m),np.minimum(.865,w)[:,None])
        A=length(L[j+1]);B0=length(L[j+2])
        d=length(proposed)
        maximum=np.sqrt(A*A+B0*B0+2*A*B0*np.cos(23.*RAD))
        minimum=np.sqrt(A*A+B0*B0+2*A*B0*np.cos(141.*RAD))
        proposed=unit(proposed)*mix(d,np.clip(d,minimum,maximum),influence)[:,None]
        mid,end=bend_chain(np.zeros_like(a),proposed,hint,A,B0)
        da=align(a,mid)@adj
        db=align(b,end-mid)@adj
        r[j-1]=adj@r[j-1]
        r[j]=da@r[j];r[j+1]=db@r[j+1]
        for wj in ids:
            if j+2<=wj<=j+17:r[wj]=db@r[wj]
def arc_run(params,debug=False,*,model=None,arc=None,control=None):
    q=Redirect(**params)if isinstance(params,dict)else params
    x,a=rolling_bend(q,True,model=model)
    curve=arc if arc is not None else bend_model()
    t,rel,u,features=arc_input(x,a)
    h=q.hz;s=a.cut.land
    c=control or Transfer()
    go=predict_curve(curve,u*c.tempo,features)
    src=format_motion(x,s)
    p,r=fk(x)
    if c.width or c.toe or c.rebound:
        return_leg(p,r,69 if s<0 else 83,s,u,go,src,c,h)
    adj,face,alive=settle_chest(p,r,s,u,rel,go,src,c,h)
    swing_arms(p,r,s,t-q.before,go,src,c,h,adj,face,alive)
    y=from_world(x[:,:3],r)
    # Leave the gait outside the intervention exactly as supplied.
    gate=smoother(u,-1.482,-1.266)*(1.-smoother(u,1.716,1.83))
    q0=x[:,3:].reshape(len(x),-1,4);q1=y[:,3:].reshape(len(x),-1,4)
    q1[dot(q0,q1)<0]*=-1.
    out=x.copy()
    out[:,3:]=unit(mix(q0,q1,gate[:,None,None])).reshape(len(x),-1)
    a.arcInput=features
    return (out,a)if debug else out
