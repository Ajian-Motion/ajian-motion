"""Posture of an unencumbered walker. The original gait and planted
feet are immutable. Follows the lower body's anticipation and settling."""
from phase12 import *
from kin12 import EX,EY,EZ,expv,rotvec,cross,blend,pitch,atan_h,set_world_parent
from dataclasses import dataclass,asdict
from body12 import fingers,ray
from stairs12 import stairs,Stairs
from hike12 import hike,Hike
@dataclass
class FreeTerrain:
    params:dict
    surface:str='stairs'
    response:float=1.
    carry:float=.0
    focus:float=1.
    @property
    def hz(self):return self.params.get('hz',60)
    def closed(self):
        assert self.surface in ('stairs','trail')
        assert 0.<=self.response<=1.18 and .0<=self.carry<=1. and .0<=self.focus<=1.24
        return self
@lru_cache(1)
def model():
    with np.load(model_folder()/'M7/free-posture.npz',allow_pickle=False)as d:return dict(d)
def guide(a):
    fit=model();h=fit['coeff']
    if hasattr(a,'baseGrade'):
        sign=a.baseGrade
        high=ease(sign,.005,.181)
        low=ease(-sign,.005,.228)
        weights=np.column_stack([1.-high-low,high,low])
        cfg=weights@h[:3]
        intensity=.651+.349*np.clip(a.care,0.,1.)
    else:
        high=float(a.surface.sign>0.)
        which=(3 if high else 4)+2*int(a.schedule['run'])
        surround=smooth(a.surround,.167*a.p.hz)
        cfg=h[0]+surround[:,None]*(h[which]-h[0])
        intensity=.598+.402*surround
        if a.schedule['run']:intensity*=surround
    return dict(zip(fit['labels'],cfg.T)),intensity
def adjust(a,request):
    r=a.world;p=a.p;t=a.t;hz=p.hz;h=a.h;H=a.R
    s0=a.runs
    forecast,g=guide(a)
    load=g*request.response
    amp=load*(1.-request.carry)
    rng=np.random.default_rng(p.seed+5643)
    seed=lambda width:time_noise(t,rng,width,.83)*p.life
    q=lambda v,dt:smooth(v,dt*hz)
    ahead=lambda v,delta:a.shift(v,delta)
    local=lambda m:mv(tr(H),m)
    def incline(r0):
        v=local(mv(r0,EY))
        return np.arctan2(v[:,2],v[:,1])
    def extension(j,alpha,yaw0=0.,roll=0.):
        return ry(yaw0)@H@xyz(alpha,0.,roll)@tr(H)@r[j]
    # Separate curvature from overall forward lean. The neck can travel
    # forwards while the eyes remain fixed on the next foothold.
    raw=mv(r[1],L[2])+mv(r[2],L[3])
    a0=local(raw)
    waist=np.arctan2(a0[:,2],a0[:,1])-np.arctan2(T[3,2]-T[1,2],T[3,1]-T[1,1])
    c=incline(r[3]);n=incline(r[4]);head=incline(r[5])
    torso=q(waist,.164)
    # Gravity response is driven by the weight transfer and the velocity
    # of the pelvis after subtracting the changing elevation of the floor.
    bob=a.root[:,1]-q(a.root[:,1],.164)
    fall=-np.tanh(np.gradient(q(bob,.037),t)*3.17)
    breath=seed(1.146)*.011
    arc=ahead(q((waist-torso)*.389,.041),.028)+breath+.021*fall
    target=torso+np.clip(forecast['delta']*RAD,.052,.487)*(.815-.175*s0)
    target=limit(target+arc,-.056,.734,.041)
    lift=amp*.786*(target-q(c,.137))
    turn=atan_h(mv(tr(H)@r[3],EX))
    free=turn-q(turn,.314)
    chestTurn=amp*((.221-.114*s0)*free+.013*seed(.712))
    tilt=amp*(.113*(waist-torso)+.011*seed(.792))
    r[2]=extension(2,-.173*lift+.311*tilt,.264*chestTurn)
    r[3]=extension(3,lift,chestTurn,tilt)
    # Project the head separately, with an earlier scan at the first/last
    # step and a small recoil on load. Do not push gaze into the chest.
    targetNeck=ahead(torso,.087)+RAD*forecast['neckDiff']+.045-.056*s0
    targetNeck+=.48*arc+.031*fall+.012*seed(.827)
    targetNeck=limit(targetNeck,.106,.626,.049)
    moveNeck=amp*.916*(targetNeck-q(n,.099))
    r[4]=extension(4,moveNeck,chestTurn*.421,.48*tilt)
    scan=limit(head,-.009,.418,.033)
    if hasattr(a,'schedule'):
        aim=ahead(a.surround,.453)-ahead(a.surround,-.037)
        scan+=.121*aim+.046*(1. if a.surface.sign<0 else -.15)*a.surround
    else:
        look=ahead(a.baseGrade,.476)-q(a.baseGrade,.27)
        scan+=-.223*look+.039*a.care
    scan=limit(scan+.206*moveNeck-.27*arc+.014*seed(.971),-.078,.503,.037)
    r[5]=extension(5,request.focus*amp*(scan-head),.129*chestTurn,.119*tilt)
    dominant=1 if rng.uniform()<.47 else -1
    # Left / right differ over the whole passage. A forearm works behind
    # the upper arm on the way back and comes through after the shoulder.
    for s,j in [(-1,7),(1,33)]:
        old=unit(local(mv(r[j],L[j+1])))
        ext=unit(local(mv(r[j+1],L[j+2])))
        aa=pitch(old);bb=pitch(ext)
        current=angle(old,ext)
        joint=forecast['elbow']*RAD
        target=limit(joint,.37,1.559,.032)
        swing=.51*aa+.49*bb
        m=q(swing,.318)
        momentum=q((swing-m),.039)
        more=forecast['dominance']*(1.14 if s==dominant else -.882)+.043*seed(.872)
        extra=momentum*more+.026*seed(.813)
        wish=amp*(.886-.31*s0)*(target-q(current,.254))
        wish=limit(wish,-.434,.223,.032)
        rem=limit(wish,-current+.112,.247,.027)
        # The forearm is supported by the relaxed bending plane. Preserve
        # forward reach and leave space for a high knee on the loaded side.
        hor=amp*(.111*momentum-.052*(1.-s0)+extra+.357*ahead(arc,.034))
        upper=aa-.45*rem+hor
        forward=bb+.55*rem+hor+.211*amp*(ahead(momentum,-.063)-momentum)
        a1=amp*(.042+.237*forecast['lateral'])*(.89-.71*s0)
        oppose=.807*np.tanh(momentum*4.3)
        outer=old[:,0]*s+a1*(.056+.823*oppose-.243*np.tanh(3.14*momentum))+.008*amp*seed(.584)
        inner=ext[:,0]*s+a1*(.31-.813*oppose)-amp*.0195*np.tanh(5.4*momentum)+.012*amp*seed(.716)
        # Smooth separation in the pelvis frame. Include the knee that
        # is rising toward the passing palm, not only the standing hip.
        leg=69 if s<0 else 83
        sway=amp*(-.125*momentum+.021*seed(.644))
        r[j-1]=extension(j-1,lift,.93*chestTurn-s*sway,tilt+.042*s*amp)
        upper0=local(mv(r[1],L[2])+mv(r[2],L[3])+mv(r[3],L[j-1])+mv(r[j-1],L[j])-mv(r[1],L[leg]))
        thigh=local(mv(r[leg],L[leg+1]))
        path=upper0+ray(upper,s*outer)*length(L[j+1])+ray(forward,s*inner)*length(L[j+2])
        risk=[]
        for v in [0.,.05,.114]:
            mark=path+v*ray(forward,s*inner)
            proj=np.clip(dot(mark[:,1:],thigh[:,1:])/np.maximum(.025,dot(thigh[:,1:],thigh[:,1:])),.0,.82)
            diff=mark-thigh*proj[:,None]
            gate=(.126-.031*proj)*np.sqrt(np.maximum(.003,1.-(length(diff[:,1:])/.176)**2))
            risk.append(gate-diff[:,0]*s)
        spread=q(.009*np.logaddexp(0.,np.maximum.reduce(risk)/.009),.078)
        outer+=1.91*amp*ahead(spread,.049)
        inner+=2.98*amp*spread
        high=ray(upper,limit(outer,-.012,.633)*s);low=ray(forward,limit(inner,-.539,.55)*s)
        base=align(mv(H,old),mv(H,high));new=align(mv(H,ext),mv(H,low))
        r[j]=base@r[j];r[j+1]=new@r[j+1]
        # Maintain a modest lag and relax forearm rotation gradually.
        bend=amp*(.183*(ahead(forward,-.073)-forward)+.021*seed(.436))
        spin=amp*(.229*oppose+.062*seed(.98))*(1.-.54*s0)
        dif=expv(mv(H,low)*(-s*spin[:,None]))@H@xyz(-bend)@tr(H)@new
        set_world_parent(r,j+2,dif@r[j+2])
        if not a.runs.any():
            curl=limit(.321+.039*s+.037*np.sin(upper)+.026*seed(.492)+.013*fall,.21,.538,.024)
            fingers(r,j+2,s,curl)
    a.posture=forecast
    return a
def outdoors(spec,debug=False):
    if isinstance(spec,dict):spec=FreeTerrain(**spec)
    spec.closed()
    run=stairs if spec.surface=='stairs'else hike
    x,a=run(spec.params,True)
    if spec.response>0. and spec.carry<1.:
        adjust(a,spec)
        x=fixq(from_world(a.root,a.world)[a.window].copy())
    a.scene=a.surface.scene()
    assert np.isfinite(x).all()
    return (x,a)if debug else x

