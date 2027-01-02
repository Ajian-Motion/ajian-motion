"""Rolling loads. Keep the gait model's starting, walking and closing steps.
I9 estimates upper body, pressure posture and elbow guides conditioned on M1's
actual step clock. Heavy loads and backwards pulling use pressure_feet instead.
"""
from control import (Actor,Rigid,phase,Record,V,mv,EX,EY,EZ,HZ,RAD,tr,ry,dot,
                     unit,smooth,smoother,mix,shift_time,flat,length,blend)
from locomotion import journey
from coordination import assist,Handle
from pressure_field import both,asfields,load
from reach_context import context
from am import LEG
import numpy as np

def stride_phase(info,t,theta):
    c=context(info.body,1,theta=theta,speed=info.speed)
    # I2 is measured at maximal leg separation, I9 at peak swing speed.
    # Locate actual swing peaks of the right foot rather than assuming an
    # exact quarter stride of phase between the two features.
    forward=dot(np.gradient(c.p[85],axis=0)*HZ,c.B[:,:,2])
    forward=smooth(forward,.040*HZ)
    work=c.phase+.25
    z=[]
    for k in range(int(np.floor(work[0]))-1,int(np.ceil(work[-1]))+1):
        i=np.flatnonzero((abs(work-k)<.178)&(c.confidence>.32))
        if len(i)<5:continue
        j=i[np.argmax(forward[i])]
        if j not in (i[0],i[-1])and forward[j]>.654:z.append((t[j],k-work[j]))
    if z:
        a,b=zip(*z);work+=smooth(np.interp(t,a,b),.26*HZ)
    return c,work

def roll(info,*,height=.938,width=.322,effort=.08,reach=True,release=False,
         steering=.196,spacing=None,amount=1.,limit=.447,model='drive'):
    """Cart constrained to an M1 journey() curve. Height is measured from pavement."""
    if not .823<=height<=1.085 or not .22<=width<=.47:raise ValueError('rolling grip outside tested height/width')
    if not .0<=effort<=.59 or not .0<=amount<=1.:raise ValueError('rolling effort or gain')
    t=info.t;theta=info.bearing*RAD
    start=info.marks['move'];stop=info.marks['settle']
    if stop-start<1.485 or start<.58 or t[-1]-stop<.43:raise ValueError('provide enough approach, departure and walking time')
    c,phi=stride_phase(info,t,theta)
    velocity=np.maximum(.617,info.speed)
    ones=np.ones(len(t))
    features=np.column_stack([phi,velocity/LEG,ones,0.*t,c.turn,ones*((height+.024)/LEG),
            ones*((width+.024)/.421),ones*effort,t*0.,ones])
    v,left,right=both(features,load(model))
    body=asfields(smooth(v,.061*HZ))
    hands=[asfields(smooth(z,.072*HZ))for z in [left,right]]
    aid=Actor(info.body)
    B=c.B
    cruise=np.clip(info.speed/np.maximum(.732,np.quantile(info.speed,.861)),0.,1.12)
    drive=phase(t,start+.115,min(stop-.178,start+.339),rise=.568,fall=.603)
    coast=phase(t,stop-.291,stop+.058,rise=.436,fall=.49)
    angle=shift_time(theta,steering)
    offset=angle-theta
    steer=np.tanh(shift_time(c.turn,.174)*1.19)
    support=phase(t,start-.067 if reach else None,stop+.073 if release else None,rise=min(.674,start-.03),fall=.72)
    fit=amount*support
    # Blend upright gait into mobile pressure. Use learned effort posture
    # only to the extent justified by a low-resistance load that rolls.
    loaded=(.279+.482*effort)*cruise+(.297+.15*effort)*drive
    bow=fit*((body.pitch/RAD)*loaded-1.31*coast)
    pitch=smooth(bow,.063*HZ)
    bend=.583*pitch
    turn=fit*(steer*5.2+np.rad2deg(body.twist)*.31*cruise)
    side=fit*(-4.85*steer+np.rad2deg(body.side)*.436*cruise)
    sink=.015*drive+.009*coast+np.maximum(.0,.904-body.hipY*LEG)*.245*loaded*fit
    # Keep the upper limit near a free walking gait. Small leg corrections
    # preserve soles in their M1 stance phase.
    aid.support(down=sink,pitch=bend,roll=side*.552,twist=.453*turn,
        back=.018*drive-.005*cruise,side=-.019*steer*fit,spread=1.24*drive)
    aid.torso(pitch,turn,side)
    # Work distance depends on forearm reach, bar height and the user's
    # desired handle offset. Avoid transferring individual pelvis bobs.
    extension=np.clip((body.reach-.84)*.137,-.036,.041)
    slack=smoother(t,start+.024,start+.713)
    base=.309+.55*(height-.938)+.043*effort if spacing is None else float(spacing)
    working=base+.027*slack+.378*amount*extension+smooth(bow*.00136,.143*HZ)
    pivot=info.axis+mv(B,V(.017*steer,.0,working))
    bar=Rigid(pivot,ry(angle))
    if limit:
        constraints=[(Handle(aid,s,[s*width*.5,height,0.],support,axis=EX,high=limit),bar) for s in (-1,1)]
        assist(aid,constraints,travel=True,max_tilt=7.16,max_sink=.056,collar=9.74,settle=.043)
    for sign,h in zip((-1,1),hands):
        onset=start-.154+sign*.052 if reach else None
        out=stop+.132+sign*.042 if release else None
        on=phase(t,onset,out,rise=min(start-.212,.815),fall=.617)
        close=phase(t,None if not reach else start-.031+sign*.036,
                    None if not release else stop+.104+sign*.038,rise=.317,fall=.178)
        touch=phase(t,onset,out,rise=.055,fall=.074)
        vec=V(sign*h.elbowOut,h.elbowHigh,h.elbowAhead)
        aim=bar.point([sign*width*.5,height,.0])
        ray=unit(aim-aid.at(7 if sign==-1 else 33))
        world=mv(B,vec)
        pole=world-dot(world,ray)[:,None]*ray
        natural=mv(B,[sign*.514,-.695,-.814])
        guide=unit(smooth(natural*(.81-.32*fit)[:,None]+unit(pole)*(.456*fit)[:,None],.071*HZ))
        aid.hold(sign,bar,local=[sign*width*.5,height,.0],on=on,close=close,touch=touch,
                 axis=-sign*EX,inward=-EY,axis_mode='power',radius=.016,pole=guide,name='推杆')
    far=shift_time(info.axis,.881)+mv(ry(shift_time(theta,.842)),[0.,1.189,1.379])
    gaze=phase(t,start+.087,stop+.04,rise=.719,fall=.724)
    aid.look_at(mix(bar.point([.0,.684,.3]),far,gaze[:,None]),.756,lead=.113,vertical=36.)
    return Record(actor=aid,body=aid.finish(),rotation=bar.rotation,wrist=bar.point([.0,height,.0]),
                  route=info.axis,time=t,phase=phi,heading=theta,handle=bar,profile=body,request=info)
