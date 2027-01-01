"""Prepare a low, fast swing for contact without a last-instant leg reach.
The requested travel clock and root path never change. Only a free foot and
its own next support can share a placement adjustment, in world coordinates.
"""
from swing13 import *
from dataclasses import dataclass
def taper(v,m):
    x=length(v)
    return v*(np.tanh(x/np.maximum(1e-6,m))*m/np.maximum(1.e-7,x))[:,None]
def patch_swing(a,f,mode='place',gain=1.):
    t=a.t;hz=a.p.hz;n=len(t)
    f['advance13']=np.zeros((n,3))
    f['plant13']=np.zeros((n,3))
    pitch=f['p'];toe=f['toe'];yaw0=f['yaw']
    h,z=rocker(pitch,toe)
    goal=f['ank']-mv(ry(yaw0),V(0.,h,z))
    floor=goal[:,1].copy()
    ground=goal*[1.,0.,1.]
    delta=np.gradient(smooth(ground,.017*hz),t,axis=0)
    lock=f['lock']
    on=(lock>.935)
    starts=np.where(np.diff(np.r_[False,on].astype(int))>0)[0]
    ends=np.where(np.diff(np.r_[on,False].astype(int))<0)[0]
    assert len(starts)==len(ends)
    for ix,last in zip(starts,ends):
        if ix<.232*hz or last-ix<.031*hz:continue
        speed=a.v[ix]
        if speed<.59:continue
        cross=(t[ix-1]+(t[ix]-t[ix-1])*(.935-lock[ix-1])/max(1.e-7,lock[ix]-lock[ix-1]))
        v0=ground[min(last,ix+int(.025*hz))]
        tau=t-cross
        active=np.flatnonzero((tau<-.011)&(tau>-.136))
        if len(active)<2:continue
        near=np.exp(-.5*((tau[active]+.05)/.036)**2)
        clearance=1.-smoother(floor[active],.003,.027)
        vel=length(delta[active])
        slip=clearance*smoother(vel,.55,2.09)
        strength=float(np.sum(near*slip)/np.sum(near))
        strength*=1.-.65*ease(speed,2.91,4.2)
        strength=float(smoother(strength,.043,.457))*gain
        if strength<.001:continue
        # A short backwards adjustment in a slowing step avoids asking an
        # almost extended knee to cover all of the remaining gap.
        back=ground[active]-v0+delta[active]*np.maximum(.0,-tau[active,None])*.59
        weights=(.11+slip)*near
        avoid=np.sum(back*weights[:,None],axis=0)/np.sum(weights)
        base=np.array([.042,.0,.056])
        local=tr(a.R[ix])@avoid
        shift=a.R[ix]@((.84*local).clip(-base,base))
        if mode=='brake':shift*=.0
        elif mode=='short':pass
        elif mode=='adaptive':
            # A low, gentle step already has a set-down and a heel rocker.
            # Only intervene for a fast foot travelling under the shin.
            dist=length(ground[active]-v0)
            risk=(1.-smoother(floor[active],.006,.020))*smoother(dist,.017,.103)*smoother(vel,.914,2.41)
            strength*=smoother(speed,1.19,2.03)*smoother(float(np.max(risk)),.123,.714)
            shift*=.879
            if strength<.002:continue
        elif mode!='place':raise ValueError('Unknown foot placement option')
        shift*=strength
        # Complete the adjustment before the anchor is loaded. Fade out after
        # the next push-off, not while the ankle is carrying the actor.
        hold=smoother(tau,-.093,.006)
        leave=1.-smoother(t,t[last]+.016,t[last]+.151)
        load=hold*leave
        d=shift[None,:]*load[:,None]
        f['plant13']+=d
        if mode!='short':
            ref=v0+shift
            miss=(ref-(ground+d))
            early=smoother(tau,-.163,-.009)*(1.-smoother(tau,-.012,.046))
            # Preserve the attack: the free knee can bend, the planted knee
            # cannot suddenly rush or a flat shoe will appear to jump.
            proposal=miss*early[:,None]*strength
            pull=taper(proposal,.043+speed*.0026)
            f['advance13']+=pull
    d=smooth(f['advance13']+f['plant13'],hz*.022)
    f['ank']+=d
    f['anchor']+=f['plant13']
def solve_approach(a,lift,mode='place',gain=1.,guard='mix',trace=False):
    feet=[foot_plan(a,s)for s in (-1,1)]
    hip={0:np.broadcast_to(ID,(len(a.t),3,3)),1:straight_hip(a)}
    plan(a,feet,lift,guard)
    if mode!='plain':
        for f in feet:patch_swing(a,f,mode,gain)
    vertical(a,feet,hip[1])
    joint_solve(a,feet,hip[1])
    return result(a,hip,feet)
