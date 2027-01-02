"""Two-hand carried tray. Motion is conditioned on a generated walk path.
All geometry is in metres. The two handles are vertical, symmetric in X.
The profile models deviations about the chosen working height. It cannot
infer the contents, a safe fill level, or a load's real physical weight.
"""
from dataclasses import dataclass,replace
from types import SimpleNamespace as Record
import numpy as np
import tray_field as tf
from am import Rigid,EY,EX,EZ,ID,LEG,angle,V,flat,length,unit,dot,cross,mv,tr,ry,xyz,HZ,RAD,smoother,wrap
from control import Actor,shift_time
from coordination import Handle,assist
from locomotion import journey,pass_path
@dataclass(frozen=True)
class Tray:
    span:float=.452
    depth:float=.255
    height:float=.109
    reach:float=.266
    style:str='net'
    response:float=1.
    protect:float=.63
    lead:float=.354
    steady:float=.0
    offset:float=.0
    guide:float=.0
    def check(self):
        if not .0<=self.guide<=1.:raise ValueError('route authority')
        if not .0<=self.steady<=1. or not .0<=self.offset<=self.depth*.391:raise ValueError('steering stabilization, grip offset')
        if not .314<=self.span<=.562 or not .178<=self.depth<=.337:raise ValueError('handle separation or tray depth')
        if not .035<=self.height<=.194 or not .211<=self.reach<=.326:raise ValueError('height or reach')
        if not .0<=self.response<=1.35 or not .0<=self.protect<=1.:raise ValueError('motion and stabilization')
        if self.style not in ('rigid','basic','upper','net','wide','blend'):raise ValueError('tray response')
        if not .0<=self.lead<=.674:raise ValueError('turn anticipation')
        return self
def response(c,f):
    if c.style=='rigid':return np.zeros((len(f.base),len(tf.NAMES)))
    raw=.56*tf.predict(f,'net')+.44*tf.predict(f,'upper')if c.style=='blend'else tf.predict(f,c.style)
    # Training covers standing, turns, and walking. Fade learned fine
    # deviations as we leave the tested band. No fast run is assumed.
    live=np.maximum(smoother(f.speed,.019,.347),smoother(abs(f.dt),.038,.69))
    domain=1.-smoother(f.speed,1.524,2.157)
    return raw*(c.response*domain*(.096+.904*live))[:,None]
def cap(x,limit):
    return limit*np.tanh(x/limit)
def ray_state(a,f):
    ln=f.project(unit(a.at(33)-a.at(7)))
    col=f.project(unit(.5*(a.at(33)+a.at(7))-a.at(1)))
    return np.column_stack([np.arctan2(col[:,2],col[:,1]),np.arcsin(col[:,0].clip(-1.,1.)),
        np.arctan2(-ln[:,2],ln[:,0]),np.arcsin(ln[:,1].clip(-1.,1.))])
def shoulder(a,c,u):
    f=u.f;d=u.d;z=u.z;w=u.w
    a.effort(.33+.23*w,sink=.017,back=.007,lean=1.38,hip=.49)
    initial=ray_state(a,f)
    retained=z.get('retain',.364)
    # Preserve the low-frequency lean and the mean forward orientation.
    # Only the stride component of the torso is replaced.
    slow=tf.roll(initial,.182)
    active=initial-slow
    side=cap(f.ax[:,0]*.029,.092)
    bend=z.get('lean',.795)*cap(d[:,5],.056)-(1.-retained)*active[:,0]
    spin=z.get('twist',.698)*cap(d[:,7],.235)-(1.-retained)*active[:,2]
    dip=z.get('roll',.597)*cap(.57*d[:,8]-.43*d[:,6],.085)-(1.-retained)*(.56*active[:,3]-.44*active[:,1])
    turn=cap(f.dt*.038,.061)
    a.torso(bend/RAD,(spin+turn)/RAD,(dip-side)/RAD)
    u.pre=initial
def service(a,c,u):
    f=u.f;d=u.d;z=u.z;w=u.w;t=u.path.t
    guard=c.protect
    steady=z.get('soft',.331)*guard
    v=z.get('lateral',.834)*cap(d[:,0],.053)
    h=z.get('up',.951)*cap(d[:,1],.025)
    b=z.get('out',.886)*cap(d[:,2],.045)
    sway=cap(f.dt,.996)
    extra=cap(f.velocity[:,2],1.42)
    # A deeper tray needs a gap to the abdomen, including at the
    # side of the tray closest to the body in a turn.
    extension=.0+np.maximum(c.reach,.114+.49*c.depth)
    reach=extension+.012*w-.014*sway*sway
    center=V(v-.007*sway,c.height+.011*w+h,reach+b)
    p=a.root+mv(f.B,center)
    filtered=tf.roll(p,.094)
    p+=(filtered-p)*np.array([steady*.72,steady*1.095,steady*.72])[None]
    lag=cap(tf.roll(d[:,3],.031),.165)*z.get('steer',.858)
    shift=lag+cap(f.dt*.036,.041)
    if c.steady>0.:
        from tray_correction import soften
        shift=soften(f,shift,min(c.steady,.93),tf.params('roll'))
    heading=f.base+shift
    bank=(1.-.467*guard)*cap(d[:,4]*z.get('bank',1.02),.046)
    pitch=cap(.019*f.ax[:,2]+.44*h,.028)*(1.-.51*guard)
    if c.guide>0.:
        from tray_route import adjust
        p,heading,bank,pitch=adjust(u,a,c,p,heading,bank,pitch)
    u.lift=h
    u.steering=heading;u.bank=bank;u.pitch=pitch
    rotation=ry(heading)@xyz(pitch,.0,bank)
    return Rigid(p+mv(rotation,EZ)*c.offset,rotation)
def grasp(a,c,u):
    z=u.z;f=u.f;d=u.d
    contacts=[(Handle(a,s,[s*.5*c.span,.014,-c.offset],axis=EY,high=.451),u.plate)for s in (-1,1)]
    u.adjust=assist(a,contacts,travel=True,max_tilt=3.,max_sink=.011,collar=7.5)
    for j,(touch,plate)in enumerate(contacts):
        side=touch.sign
        local=d[:,14+3*j:17+3*j]
        hint=V(side*z.get('wide',.213),-1.,-z.get('behind',.531))
        elbow=z.get('arm',.621)*cap(local,.141)
        arm=hint+elbow
        a.hold(side,plate,local=touch.local,axis=EY,inward=-side*EX,on=1.,axis_mode='power',pole=arm,local_pole=True,name='托盘握耳')
def guide(a,c,u):
    f=u.f;d=u.d;w=u.w;z=u.z
    looking=shift_time(f.base,c.lead)-f.base
    look=cap(.67*looking+z.get('eye',.349)*d[:,10],.55)
    pitch=.115+.174*(1.-w)+.472*cap(d[:,11],.196)
    # Look down the route in advance of the shoulders, then back
    # towards the tray as the route ends.
    gaze=a.at(5)+mv(ry(f.base+look)@xyz(pitch,.0,.0),EZ)
    if c.guide>0.:
        from tray_route import guide_gaze
        gaze=guide_gaze(u,a,c,gaze)
    a.look_at(gaze,.846,lead=.017,vertical=27.+c.guide*6.,horizontal=46.,response=.078)
def carry_on(path,c=None,*,tuning=None):
    c=(Tray()if c is None else c).check()
    if not np.isfinite(path.body).all()or len(path.body)<26:raise ValueError('base walk')
    if tuning is None:tuning={k:float(v)for k,v in tf.params('hold').items()}
    a=Actor(path.body);f=tf.low(path.body)
    w=smoother(f.speed,.031,.826)
    u=Record(path=path,c=c,f=f,w=w,d=response(c,f),z=tuning or {})
    if c.guide>0.:
        from tray_route import gate
        gate(u)
    shoulder(a,c,u);u.plate=service(a,c,u)
    grasp(a,c,u);guide(a,c,u)
    u.actor=a;u.body=a.finish();u.t=path.t
    return u
def carry_tray(points,speed=1.073,*,tray=None,seed=153,initial=None,final=None,wait=.514,settle=.614,stance=.171,**kw):
    if not .637<=speed<=1.661:raise ValueError('use a walking speed')
    p=journey(points,speed=speed,seed=seed,initial=initial,final=final,wait=wait,settle=settle,stance=stance,**kw)
    return carry_on(p,tray)
