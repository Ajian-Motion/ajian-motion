"""M9R3 execution. Align the generated approach and exit leg phases with
a conditioned full-body field. Adjust only the visible stance drift and
ground clearance. Gait and heading advance on one continuous clock.
"""
from turn_field13 import *
from cut13 import Redirect
from body12 import Walk,solve as gait
from phase12 import integrate
from scipy.sparse import diags
from scipy.sparse.linalg import spsolve
from types import SimpleNamespace as NS
@dataclass
class Shape:
    in0:float=-.952
    in1:float=-.502
    out0:float=.55
    out1:float=.965
    hold:float=.135
    floor:float=.951
    force:float=.0
    head:float=.0
    stride:float=1.
    inphase:float=.0
    outphase:float=.0
    height:float=.872
    brisk:float=1.
    lean:float=.0
    arm:float=.0
    cadence:float=1.
    track:float=1.
    load0:float=.0
    approach:float=-.787
    impact:float=.0
    clear:float=.0
    tailwait:float=.0
    inside:float=.0
    leadlock:float=.0

def flank(q,rate,heading=0.,extra=0.):
    seconds=q.before+q.after+1.23
    # Ordinary travel and sprint are separate gait generators.
    energy=float(ease(rate,3.36,4.17))
    task=Walk(hz=q.hz,seconds=seconds,seed=q.seed,speed=rate,life=q.life,
       tempo=q.tempo,version='D_multi',gait='run',burst=((.0,energy),(seconds,energy)),heading=heading,
       variation=.668*q.life,arm=.959)
    return gait(task)

def match_stride(x,y,u,target,h,gate,delta,landing=None):
    # Evaluate several neighbouring poses rather than matching a still.
    samples=(abs(u-target)<gate)
    keys=[index[i]for i in (69,70,83,84,71,85,7,33,8,34)]
    use=np.flatnonzero(samples)
    a=x[use][:,keys];idx=np.arange(round(.871*h))[:,None]+use
    b=y[idx][:,:,keys]
    w=np.array([1.,.863,1.,.863,.353,.353,.19,.19,.054,.054])
    cost=((1.5-.5*np.einsum('nrjab,rjab->nrj',b,a))*w).sum(2).mean(1)
    if landing is not None:
        raw,at,strength=landing
        k=int(np.argmin(abs(u-at)))
        feet,orient=fk(raw)
        candidates=np.arange(len(cost))+k
        z=feet[85][candidates]-feet[1][candidates]
        g=ground(feet,orient,85)
        bottom=g[candidates,:,1].min(1)
        speed=length(np.gradient(g,1./h,axis=0)[candidates]).min(1)
        cost+=strength*(2.7*np.minimum(1.,abs(bottom-.003)/.114)+
                         .87*np.minimum(1.,speed/2.84)+.58*abs(z[:,2]+.026)/.24)
    j=int(np.argmin(cost))
    return max(0,j+round(h*delta)),float(cost[j])

def carrier(q,m,style=None,c=None):
    c=c or Shape()
    w=profile(q)if style is None else style
    h=q.hz
    t=np.arange(round((q.before+q.after)*h)+1)/h
    u=t-q.before
    z=u*time_scale(q)*c.cadence
    root,field,extra=travel(q,u*c.cadence,m,w)
    n=len(t)
    base=np.broadcast_to(ID,(n,51,3,3)).copy()
    base[:,NIDX]=field
    incoming=flank(q,q.speed)
    outgoing=flank(q,q.exit,abs(q.degrees))
    left,right=local(incoming),local(outgoing)
    # The first stride is defined by contact similarity, not a constant
    # 0.5-cycle inversion. Preserve all distal finger motion continuously.
    i,cost0=match_stride(base,left,z,.48*c.in0+.52*c.in1,h,.157,c.inphase,landing=(incoming,c.approach,c.load0) if c.load0 else None)
    j,cost1=match_stride(base,right,z,.48*c.out0+.52*c.out1,h,.143,c.outphase)
    lead=incoming[i:i+n]
    away=outgoing[j:j+n]
    l=left[i:i+n];r=right[j:j+n]
    enter=smoother(z,c.in0,c.in1)
    leave=smoother(z,c.out0,c.out1)
    swap=smoother(z,-.442,.411)
    before=np.where((z<0)[:,None,None,None],l,r)
    b=enter*(1.-leave)
    joints=blend(l,r,swap[:,None])
    mixwave=np.tile(b[:,None],(1,len(NIDX)))
    if c.tailwait:
        step=smoother(z,c.in0+c.tailwait,c.in1+.24*c.tailwait)*(1.-leave)
        mixwave[:,13:]=step[:,None]
    if c.inside:
        mixwave[:,17:]=smoother(z,c.approach-.04,c.in1+c.inside)[:,None]*(1.-leave[:,None])
    joints[:,NIDX]=blend(before[:,NIDX],field,mixwave)
    v0=np.gradient(lead[:,:3],t,axis=0);v1=np.gradient(away[:,:3],t,axis=0)
    velocity=smooth(np.gradient(root,t,axis=0),h*.0235)
    velocity=mix(v0,velocity,enter[:,None])
    velocity=mix(velocity,v1,leave[:,None])
    pos=integrate(velocity,t)
    pos[:,1]=mix(mix(lead[:,1],root[:,1],enter),away[:,1],leave)
    return NS(locals=joints,t=t,u=u,phase=z,h=h,root=pos,field=b,sourceRoot=root,extra=extra,
        weights=w,params=q,entry=cost0,leave=cost1,shifts=(i,j),controls=c)

def planar_shift(f,ankle,tip):
    t=f.t;n=len(t);h=f.h;c=f.controls
    if not c.hold:return np.zeros((n,3))
    # Keep the point near the ball of the foot in place during weight
    # transfer. It is free to translate whenever the foot actually lifts.
    D=diags([-1.,1.],[0,1],shape=(n-1,n),format='csc')
    DD=diags([1.,-2.,1.],[0,1,2],shape=(n-2,n),format='csc')
    confidence=f.support[ankle]*f.field
    if ankle==85 and c.leadlock:
        confidence+=c.leadlock*np.exp(-.5*((f.phase-c.approach)/.046)**2)
    w=(.5*(confidence[:-1]+confidence[1:])*c.hold*h)**2
    C=D.T@diags(w,format='csc')
    M=diags(np.ones(n),format='csc')+C@D+(.026*h)**4*(DD.T@DD)
    delta=spsolve(M.tocsc(),-C@np.diff(tip,axis=0))
    delta[:,1]=.0
    # A foot can pivot or roll. Do not force an exact world lock
    # when the solved stride or target speed requires a large change.
    norm=length(delta)
    ratio=np.maximum(.0000001,norm)/.135
    return delta*(np.tanh(ratio)/ratio)[:,None]

def replant(f):
    x=skeleton(f.locals,f.root)
    p,r=fk(x)
    c=f.controls;h=f.h
    errors=[];loads=[];goals={};f.support={}
    for k,j in [(71,0),(85,7)]:
        g=ground(p,r,k)
        floor=g[:,:,1].min(1)
        confidence=lin(f.extra[:,j+3],.027,.92)
        measured=.002+.004*np.logaddexp(.0,(f.extra[:,j]-.006)/.004)
        measured=mix(measured,.002,confidence)
        # The same height function is used when the toe is the lowest point.
        trust=c.floor*f.field
        ideal=mix(floor,measured,trust)
        ideal=mix(ideal,.0009+.002*np.logaddexp(.0,(ideal-.0009)/.002),f.field)
        delta=ideal-floor
        errors.append(delta)
        score=np.clip((.574+.426*(1.-ease(floor,.023,.12)))*confidence,.0,1.)
        loads.append(score)
        if c.impact>0.:
            # A very brief adjusting step precedes the wide stance. Do not
            # blur its contact velocity with the earlier sprint cycle.
            at=-.526 if k==71 else -.32
            spread=.046 if k==71 else .067
            mark=c.impact*np.exp(-.5*((f.phase-at)/spread)**2)
            score=mix(score,1.,mark)
            delta=mix(delta,.002-floor,mark)
            errors[-1]=delta;loads[-1]=score
        if c.clear>0.:
            d=length(flat(np.gradient(smooth(g[:,2],h*.021),f.t,axis=0)))
            light=(1.-smoother(ideal,.018,.073))*smoother(d,1.2,4.36)
            level=(1.-smoother(f.phase,-.415,-.225))*smoother(f.phase,-.972,-.711)
            delta+=smooth(light*level*(1.-score)*c.clear,h*.032)
        if k==85 and c.leadlock:
            strong=np.exp(-.5*((f.phase-c.approach)/.062)**2)
            delta=mix(delta,.002-floor,strong)
            errors[-1]=delta
        f.support[k]=score
        tip=.748*g[:,2]+.252*g[:,0]
        adjust=planar_shift(f,k,tip)
        goals[k]=p[k]+delta[:,None]*EY+adjust
    mx=np.max(np.stack(errors),axis=0)
    mean=np.sum(np.stack(errors)*np.stack(loads),axis=0)/np.maximum(.229,sum(loads))
    whole=smooth(mix(mean,mx,.426),.043*h)
    bias=.041*np.tanh(whole/.041)*c.height*f.field
    y=f.root.copy()
    y[:,1]+=bias
    # Transfer the observed knee plane to the length-corrected leg.
    for k in (71,85):
        hip=p[k-2]+EY*bias[:,None];line=unit(goals[k]-hip)
        before=p[k]-p[k-2];old=unit(before);thigh=p[k-1]-p[k-2]
        axis=unit(thigh-dot(thigh,old)[:,None]*old)
        axis=mv(align(old,line),axis)
        A=length(L[k-1]);B0=length(L[k])
        length2=length(goals[k]-hip)
        ymax=A+B0-.00135
        clipped=ymax-.0047*np.logaddexp(0.,(ymax-length2)/.0047)
        # Keep the original legs exactly beyond either blending region.
        length2=mix(length(before),clipped,smoother(f.field,.0,.353))
        proj=(A*A+length2**2-B0*B0)/(2*np.maximum(.0001,length2))
        d=hip+proj[:,None]*line+np.sqrt(np.maximum(.0,A*A-proj**2))[:,None]*axis
        tip=hip+length2[:,None]*line
        r[k-2]=align(thigh,d-hip)@r[k-2]
        r[k-1]=align(p[k]-p[k-1],tip-d)@r[k-1]
    f.newroot=y
    return from_world(y,r)

def first_pattern():
    return Shape(load0=.9,impact=.94,tailwait=.081,clear=.055,hold=.159,inside=.057,leadlock=.94,approach=-.77)
def reverse_run(params,debug=False,*,model=None,style=None,tune=None):
    q=Redirect(**params)if isinstance(params,dict)else params
    q.checked()
    if q.pause or abs(q.degrees)<151. or not 2.75<=q.speed<=5.24 or not 2.16<=q.exit<=4.55:
        raise ValueError('Use a continuous high-speed reversal within the fitted range')
    f=carrier(q,coeffs()if model is None else model,style,tune or first_pattern())
    x=replant(f)
    if q.degrees<.0:x=mirror(x)
    if q.alignment:x=flatten_heading(x,q.alignment*RAD)
    if not np.isfinite(x).all():raise ValueError('Invalid reversal')
    events=[['减速转髋',-.262],['两脚换重',-.12],['重新发力',.116],['收腿迈出',.344],['接跑',.557]]
    f.events=[[k,float(np.interp(at,f.phase,f.t))]for k,at in events]
    return (x,f)if debug else x
