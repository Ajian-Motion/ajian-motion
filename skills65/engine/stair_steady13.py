"""Balance hand excursion against the cadence-conditioned envelope.

The direct mean arm pose is a poor default when the free gait already has
good shoulder-elbow rhythm. This controller uses the learned excursion and
preserves the individual wave of the incoming arms wherever possible.
"""
from stair_carry13 import *
from dataclasses import replace

def measure_span(x,t,plan):
    p,r=fk(x)
    f=ry(-plan.heading)
    hand=np.column_stack([mv(f,p[j]-p[1])[:,2] for j in [9,35]])
    parts=[]
    for i,j in zip(plan.ticks,plan.ticks[2:]):
        seg=(t>=i)&(t<j)
        if seg.sum()<3:continue
        parts.append(np.ptp(np.quantile(hand[seg],[.05,.95],axis=0),axis=0).mean())
    return float(np.median(parts))if parts else np.ptp(hand[(t>=plan.ticks[0])&(t<=plan.ticks[-1])],axis=0).mean()
def wavesize(x,t,p,c,net,spare):
    f=terms(np.median(p.step),np.median(p.rise),p.duration,p.run,c.source)
    co,width=coefficients(f,net)
    expected=LEG*width[len(TORSO)+KEYS.index('handz')]
    motion=measure_span(x,t,p)
    # Keep breathing room around the central tendency of the training data.
    # Very slow walkers have a natural arm pendulum; let it stay unforced.
    freedom=1.-.83*smoother(p.duration,.303,.439)
    target=np.clip(expected*spare,.101,.252)
    severity=(motion-target)/max(motion,.078)
    reduction=freedom*.581*np.tanh(max(.0,severity)/.563)
    guide=freedom*(.078+.196*ease(severity,-.019,.49))
    return NS(measured=motion,expected=expected,ratio=1.-reduction,amount=guide)
def supple(x,a,t,h,p,c,net,strength,trace=None):
    if strength==0.:return x
    pred=limb_weights(t,p,c,net)
    q=(t>=p.ticks[0]+.22*p.duration)&(t<=p.ticks[-1]-.22*p.duration)
    if q.sum()<4:return x
    P,R=fk(x);N=dict(R)
    slow=smoother(p.duration,.277,.391)
    gate=envelopes(t,p)
    for s,j in [(-1,7),(1,33)]:
        upper=P[j+1]-P[j];lower=P[j+2]-P[j+1]
        current=angle(upper,lower);goal=pred[s][:,len(TORSO)+4]
        def span(y):return np.ptp(np.quantile(y[q],[.05,.95]))
        ratio=span(current)/max(.068,span(goal))
        fade=1.-smoother(ratio,.517,1.126)
        if trace is not None:trace[str(j)]=float(fade)
        # Preserve the existing inclination of each arm. Where flexion has
        # nearly disappeared, let the learned phase animate only the elbow arc.
        deficit=goal-smooth(goal,h*p.duration*.82)
        cycle=current-smooth(current,h*p.duration*.82)
        relax=.29*(goal[q].mean()-current[q].mean())
        rad=(deficit-.27*cycle+relax)*fade*strength*(1.-.876*slow)
        step=smooth(gate*.235*np.tanh(rad/.235),h*.015)
        pole=unit(cross(upper,lower))
        u=expv(pole*(-.309*step)[:,None])
        v=expv(pole*(.691*step)[:,None])
        N[j]=u@R[j];N[j+1]=v@R[j+1];N[j+2]=v@R[j+2]
    return restrict(x,N,gate)

def regulate(x,a,strength=1.,margin=1.215,net=None,trace=None,flex=.81):
    if net is None:net=learned()
    if not 0.<=strength<=1. or not .85<=margin<=1.69:raise ValueError('arm_level or allowance out of range')
    if strength==0.:return x.copy()
    items=plans(a);p=items[-1]
    if not p.down:return x.copy()
    h=a.hz if hasattr(a,'absolute')else a.p.hz
    t=np.arange(len(x))/h
    c=CarryResponse()
    s=wavesize(x,t,p,c,net,margin)
    if trace is not None:trace.update(vars(s))
    amount=1.+strength*(s.ratio-1.)
    attenuation=replace(c,amplitude=amount)
    if amount<.999:
        y=apply_response(x,a,'static',settings=attenuation)
    else:y=x.copy()
    w=strength*s.amount
    link=replace(c,down=w,up=.0,strolling=1.,transfer=.664,trunk=.48,palm=.28,elbow=.172)
    y=apply_response(y,a,'model',net=net,settings=link)
    return supple(y,a,t,h,p,c,net,flex*strength,trace)
