"""Route-guided tray transport. Keep the inertia of the load separate
from the alternating motion of the shoulders and pelvis."""
import numpy as np
from am import mv,tr,ry,xyz,length,V,EX,EY,EZ,HZ,RAD,unit,smoother,wrap
from control import shift_time
import tray_field as tf
def moving_path(u):
    path=u.path
    if hasattr(path,'bearing'):
        y=np.unwrap(np.asarray(path.bearing,float)*RAD)
        if len(y)!=len(path.t)or not np.isfinite(y).all():raise ValueError('bearing must follow route')
    elif hasattr(path,'axis'):
        dp=tf.delta(path.axis,.088)
        k=np.flatnonzero(length(dp)>.164)
        if len(k)<2:return u.f.base
        y=np.interp(path.t,path.t[k],np.unwrap(np.arctan2(dp[k,0],dp[k,2])))
    else:return tf.roll(u.f.base,.138)
    return y+np.round(np.median(u.f.base-y)/(2.*np.pi))*2.*np.pi
def gate(u):
    route=moving_path(u)
    u.guide=tf.roll(route,.072)
    u.omega=tf.delta(route,.12)
    wait=getattr(u.path,'marks',{})
    w=u.w
    start=wait.get('move',None);stop=wait.get('settle',None)
    if start is not None and stop is not None:
        t=u.path.t
        drive=smoother(t,start-.465,start+.435)*smoother(-t,-stop-.099,-stop+.865)
        w=drive
    u.looking=w
def adjust(u,a,c,p,heading,bank,pitch):
    rate=u.omega;g=c.guide;z=u.z
    w=u.w
    # Stabilize the axis, letting changing elbow flexion take up the
    # difference. Keep slow, learned residual steering in the turn.
    offset=wrap(heading-u.guide)
    width=z.get('soft_yaw',.153)
    remain=z.get('drift',.187)
    drag=remain*.071*np.tanh(tf.roll(offset,width)/.071)
    lead=z.get('turn_lead',.057)
    yaw=u.guide+lead*1.27*np.tanh(rate/1.27)+drag
    d=u.d
    slow=tf.roll(a.root,.107)
    lifted=d[:,1]*.465
    gap=max(c.reach,.115+.49*c.depth)+.014*w
    shorten=.014*np.tanh(rate**2)
    local=V(.53*d[:,0]-.013*np.tanh(rate), c.height+.015*w+lifted, gap-shorten+.69*d[:,2])
    base=slow+mv(ry(yaw),tf.roll(local,.047))
    influence=(.57+.22*c.protect)*g
    p=p+(base-p)*influence
    heading+=g*wrap(yaw-heading)
    # Match the slow banking of the walk without rotating cups at hip rate.
    h=tf.roll(bank,.092)-.0087*np.tanh(rate)
    bank+=g*.646*(h-bank)
    pitch+=g*.695*(tf.roll(pitch,.081)-pitch)
    return p,heading,bank,pitch
def guide_gaze(u,a,c,direction):
    f=u.f;z=u.z
    horizon=shift_time(u.guide,np.clip(c.lead+.224,.12,.74))
    front=wrap(horizon-u.guide)
    theta=u.guide+.697*np.tanh(front/.697)
    pos=a.at(5)
    v=pos+mv(ry(theta)@xyz(.147+.23*u.d[:,11],.0,.0),EZ)
    ready=pos+unit(u.plate.center-pos)
    w=u.looking[:,None]
    return direction+c.guide*((1.-w)*ready+w*v-direction)
