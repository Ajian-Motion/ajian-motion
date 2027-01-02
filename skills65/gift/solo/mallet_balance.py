"""Bounded transfer of support between hammer strokes.
Five training-derived modes describe whole-body changes. Only timing and
body state vary; the pin remains fixed laterally, the base of support stays.
"""
from mallet import *
from scipy.interpolate import CubicSpline
def load_profile(u,linked=1.,swing=1.):
    if not hasattr(u,'workdrive'):
        array=field.weights('joint')['ground' if u.bench else u.c.task]
        u.workdrive=dict(zip(('side','depth','trunk','swing','spread','look'),array))
    cfg=u.workdrive
    linked=cfg.get('spread',linked)
    swing=cfg.get('swing',swing)
    if u.c.hits<=1:return
    weights=field.weights('weight')
    plane=0 if u.flat else 1 if u.kneel else 2
    rng=np.random.default_rng(u.c.seed+10743)
    durations=np.diff(u.hits)
    m=len(durations);ch=len(weights['persist'])
    # No autonomous integration between calls. Start each stroke set at
    # its own posture, centre the changes, and bound resulting rotations.
    assert int(weights['mode'])==6
    level=np.eye(3)[np.full(m,plane)]
    controls=np.column_stack([level,((durations-.426)/.154).clip(-1.5,1.666)])
    trend=controls@weights['beta']
    innovation=rng.normal(size=(m,ch))
    for i in range(1,m):
        innovation[i]+=weights['persist']*innovation[i-1]
    latent=np.tanh(innovation*.845)*weights['variation'][plane]
    change=trend+linked*(latent@weights['basis'])
    contact=np.vstack([np.zeros(20),np.cumsum(change,axis=0)])
    contact-=np.mean(contact,axis=0)
    lower=np.r_[.017,.007,.019,np.full(17,.053)]
    upper=np.r_[.048,.024,.051,np.full(17,.149)]
    scale=np.clip(weights['mag']*1.56,lower,upper)
    contact=scale*np.tanh(contact/scale)
    # Roll across strikes in one continuous time domain, with zero
    # endpoint velocity into the lead-in and exit.
    drift=CubicSpline(u.hits,contact,bc_type='clamped')(np.clip(u.t,u.hits[0],u.hits[-1]))
    activity=u.c.balance*u.brace[:,None]
    turn=drift*activity
    # The horizontal task is used for both floor and tabletop.
    # Knee anchors still belong to the base solver.
    u.change=turn
    strength=np.asarray([.34,.14,.38,.42,.086,.18,.26,.182,.164,.19,.133,.0,.0,.22,.082,.092,.166,.11,.087,.35])
    u.active_drift=drift
    u.prior=u.delta.copy()
    u.delta[:,12:32]+=turn+activity*swing*strength*u.delta[:,12:32]
    u.delta[:,15:25]*=(1.+activity*(cfg.get('trunk',1.)-1.))
def head(a,u):
    if not hasattr(u,'change'):return
    shift=u.change
    # Keep most gaze on the work point. The torso leads the smaller
    # head motion rather than forcing the neck to point directly at the pin.
    d=u.delta
    cfg=getattr(u,'workdrive',{})
    rot=xyz(.297*d[:,25],cfg.get('look',.298)*u.s*d[:,26],.156*u.s*d[:,18])
    a.r[5]=blend(a.r[5],a.r[5]@rot,u.c.balance*u.brace)
    r=xyz(.204*shift[:,9],.211*u.s*shift[:,14],.176*u.s*shift[:,4])
    a.r[4]=a.r[4]@r

def kneel_support(a,u):
    from am import feet12
    cfg=getattr(u,'workdrive',{})
    # The weight-bearing knee and both feet keep their original anchors.
    # The rear hip moves tangentially around the femur, with the front hip
    # following the same pelvis. Solve the leading knee without elbow-style flips.
    if not u.c.balance or not u.kneel or not hasattr(u,'change'):return
    rear,front=(83,69)if u.s==1 else (69,83)
    kg=a.at(rear+1);hi=a.at(rear)
    fa,kn,ank=(a.at(front+i)for i in range(3))
    signal=u.change[:,:3]+u.prior[:,12:15]*u.c.balance
    offset=signal*[u.s*cfg.get('side',1.),.0,cfg.get('depth',.83)]
    offset*=u.brace[:,None]
    offset=.046*np.tanh(offset/.046)
    link=hi-kg
    goal=kg+unit(link+smooth(offset,.038*HZ))*length(link)[:,None]
    shift=goal-hi
    a.root+=shift
    a.r[rear]=align(kg-hi,kg-goal)@a.r[rear]
    ray=unit(ank-fa)
    guide=unit(kn-fa-dot(kn-fa,ray)[:,None]*ray)
    nf=a.at(front)
    knee,leg=feet12.bend_chain(nf,ank,guide,length(L[front+1]),length(L[front+2]))
    a.r[front]=align(kn-fa,knee-nf)@a.r[front]
    a.r[front+1]=align(ank-kn,leg-knee)@a.r[front+1]
    u.anchors=np.stack([length(a.at(rear+1)-kg),length(a.at(front+2)-ank)],axis=1)
