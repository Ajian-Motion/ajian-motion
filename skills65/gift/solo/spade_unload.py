"""Contact prior aligned at trailing-foot peak speed. The other leg provides
the origin until the next step. A single learned shift is shared by tools.
"""
import numpy as np
from spade import *
def basis(dt,count):
    centres=np.linspace(-.56,.51,count)
    w=np.exp(-.5*((np.asarray(dt)[...,None]-centres)/(1.029/(count-1)))**2)
    return w/np.maximum(w.sum(-1,keepdims=True),1.e-12)
def predict(inputs,dt,model):
    x=field.factors(np.atleast_2d(inputs),int(model['form']))
    y=np.einsum('nk,kio->nio',x,model['params'])
    return np.einsum('ni,nio->no',basis(np.clip(dt,-.56,.51),y.shape[1]),y)

from am import feet12
def prepare(u,width,front):
    u.exchange=[]
    c=u.c
    if not c.advance>.005 or c.cycles<2:return width,front
    t=field.load('unload')
    t2=u.timing[:,7:13];mid=np.clip(.7*t2[:,3]+.3*t2[:,1],.48,.659)
    for k in range(c.cycles-1):
        at=np.interp(k,u.u-mid,u.t)
        delta=u.t-at
        v=predict(u.inputs,delta,t)
        u.exchange.append((at,delta,v))
    ff=u.fit
    scale=smoother(c.advance,.0,.34)
    u.amount=scale
    v=u.exchange[0][2]
    span=ff.get('uspan',.82)*scale
    z=np.clip(v[0,7]*LEG,.327,.452)
    d=front+span*(z-front)
    x=width if c.width else width+span*(np.clip(v[0,8]*LEG,.192,.254)-width)
    return x,d
def release(u,h,roll,air,r):
    c=u.c;ff=u.fit
    scale=u.amount
    delta=np.zeros_like(r)
    for k,(at,dt,y)in enumerate(u.exchange):
        # Close heel-to-ground contact before rear swing. Pitch and
        # vertical motion start ahead of peak horizontal speed.
        a=smoother(dt,-.578,-.322)*smoother(-dt,-.354,-.194)
        a*=scale*ff.get('toe',1.)
        pref=RAD*18.*np.tanh(y[:,0]/(RAD*18.))
        roll=roll+a*(pref-roll)
        pad,offset=feet12.rocker(roll,.521*roll)
        clearance=np.maximum(.0,LEG*y[:,1]+.077-pad)
        factor=ff.get('air',.771)
        air+=a*factor*(clearance-air)
        # A slightly longer push before the fastest part. Preserve
        # the total progression and the exact anchoring at each end.
        d=np.clip((dt+.394)/.687,.0,1.)
        adj=smoother(d,.0,1.)
        b=smoother(dt,-.45,-.37)*smoother(-dt,-.382,-.306)*scale
        delta+=(adj-(r-k))*b*ff.get('uswing',.633)
    return roll,air,r+delta
def transfer(u,a):
    if not u.exchange:return
    b=u.fit;L0=u.feet[0]['flat'].copy()
    for at,dt,y in u.exchange:
        gate=smoother(dt,-.786,-.311)*smoother(-dt,-.518,-.146)*u.amount
        locked=L0[np.argmin(abs(dt+.18))]
        # Horizontal origin stays at the planted forefoot. Anchoring
        # the turn here reduces horizontal overreach of the trailing leg.
        xz=locked+y[:,[3,2,4]]*LEG
        xz[:,1]+=float(np.average(a.root[:,1],weights=np.exp(-.5*(dt/.163)**2)))
        xz[:,1]+=b.get('urise',.0)
        g=xz-a.root
        g[:,0]=capped(g[:,0],.071)
        g[:,2]=capped(g[:,2],.077)
        target=g*gate[:,None]*[b.get('utrans',.591),b.get('ubob',.841),b.get('ushift',.671)]
        a.root+=smooth(target,.06*HZ)

def clearance(c,progress,air,weight):
    # Prevent an apparent glide in the final centimetres of each step.
    # Horizontal travel itself and contact anchors do not change.
    velocity=c.advance*HZ*np.abs(np.gradient(progress))
    transit=np.maximum(.0,velocity-.016)
    reserve=.0091*transit**2/(transit**2+.214**2)
    diff=reserve-air
    gain=np.clip((diff+.0032)/.0064,.0,1.)
    support=np.maximum(.0,diff)*gain
    return air+weight*smooth(support,.032*HZ)
