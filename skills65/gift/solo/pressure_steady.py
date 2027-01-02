"""A selectable, steadier transfer of effort. The stride signal and running
mean are kept separate so that postural changes do not gain step oscillations.
"""
import numpy as np
from am import smooth,HZ,RAD
from pressure_field import load

def phase_average(u):
    clock=u.phase
    if u.cmd.window:
        a,b=u.cmd.window
        measure=(u.t>a+.153)&(u.t<b-.19)
    else:measure=u.t*0.==0.
    mask=np.zeros(u.n,bool);mask[u.use]=True
    f=np.median(u.hz[measure&mask])
    return mask&measure,float(np.clip(f,.34,1.35))

def steady(u):
    v=u.body;params=load('steady');use,rate=phase_average(u)
    # Obtain the variation within a stride. Keep the long trajectory, the
    # direction change and any prescribed height change.
    strength=u.cmd.steady
    fields=('pitch','side','twist','neck','hips','hipX','hipY','reach','elbowHigh','elbowOut','elbowAhead','reachOther','offset')
    a=np.column_stack([getattr(v,s)for s in fields])
    b=smooth(a,.31*HZ/rate)
    delta=a-b
    scale=np.maximum(np.std(delta[use],axis=0),.00052)
    low,typical,high=params['small'],params['mid'],params['upper']
    cross,arm_corr,conf=params['coupled']
    # Dampen large repeated elevation only. Retain the independent shifts of
    # the weight from foot to foot. Never alter the locations of the hands.
    coeff=min(1.,.743*low[6]/scale[6])
    window=u.pause.wave if u.cmd.window else np.ones(u.n)
    limit=.43+.57*smooth(window,.147*HZ)
    out=1.+strength*(limit*coeff-1.)
    v.hipY+=delta[:,6]*(out-1.)
    # A contact that has stopped should not initiate the next loaded dip.
    if u.cmd.window:
        start,stop=u.cmd.window
        z=(u.t>=start-.054)&(u.t<=stop+.08)
        idx=np.flatnonzero(z)
        # Remove low-frequency carry-over from a frozen gait phase.
        ref=smooth(a[:,6],.491*HZ/rate)
        if len(idx)>8:
            zone=np.clip(u.t,start+.213/rate,stop-.213/rate)
            target=np.interp(zone,u.t,ref)
            v.hipY+=strength*(1.-limit)*1.16*(target-b[:,6])
    # Less vertical excursion still permits trunk rotations. Don't amplify
    # tiny terms without a meaningful predicted direction.
    for idx,name,cap in [(1,'side',1.48),(2,'twist',1.49),(4,'hips',1.25)]:
        gain=np.clip(typical[idx]/scale[idx],1.,cap)
        setattr(v,name,getattr(v,name)+strength*limit*(gain-1.)*delta[:,idx])
    # The inclination and horizontal reach co-vary more consistently than
    # either one with height. Send pressure through the shoulders.
    dy=delta[:,6]/scale[6];dx=delta[:,12]/scale[12]
    change=high[0]*(arm_corr*dx+.83*cross*dy)
    combine=delta[:,0]*np.clip(high[0]/scale[0],.69,1.89)+.62*change
    adjustment=np.clip(combine-delta[:,0],-.104,.104)
    v.pitch+=smooth(strength*limit*adjustment,.082*HZ)
    u.steady_gain=coeff
    u.steady_mask=limit
    return u

def transition(u):
    # Between the last step and the release, weight returns to the feet.
    # Guard against weight repeatedly dropping because the frozen walk
    # predictor ends at a bent-knee phase.
    p=u.cmd;v=u.body;w=u.pause
    a,b=p.window;t=u.t
    from am import smoother
    level=p.steady
    drive=smoother(t,a-.644,a+.46)*smoother(b-t,-.144,.597)
    effort=level*p.effort
    before=smoother(t,a-.736,a+.06)*smoother(a-t,-.858,.024)
    after=smoother(t,b-.821,b+.192)*smoother(b-t,-1.34,-.201)
    # The hand positions still belong to the actual bar throughout contact.
    rhythm=smoother(t,a-.365,a+.274)*smoother(b-t,.029,.711)
    v.pitch+=effort*(.052*before-.049*after)
    if p.release:
        after=smoother(t,b-.316,b+.385)*smoother(b-t,-1.354,-.596)
        v.hipY+=.039*effort*after
    # Preserve the support leg while directing the eyes near the contact
    # first and along the route once pressure is established.
    u.attend+=effort*(.158*before-.058*rhythm+.061*after)
    v.side+=.265*effort*drive*v.side

def inertia(u):
    # Low-frequency changes are linked to the complete pressure episode,
    # not phase-locked with every step. Movement is authored along the route.
    t=u.t
    if u.cmd.window:
        a,b=u.cmd.window
    else:a,b=.0,u.cmd.seconds
    from am import smoother
    f=smoother(t,a-.415,a+.925)*smoother(b-t,-.09,1.07)
    strength=u.cmd.steady*u.cmd.effort
    time=smoother(t,a+.143,max(a+.818,b-.352))
    span=.39+.61*(1.-time)
    # Load is initially overcome, settles, then attention switches away.
    level=load('steady')['upper']
    v=u.body
    v.pitch+=strength*f*(level[0]*(2.59*span-.922))
    v.neck-=strength*f*level[3]*.621
    v.side+=strength*.18*f*v.side
    u.attend=-strength*f*(.082+.061*time)
