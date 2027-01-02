"""Offset two-hand transport in motion, over a prescribed path.
Launch from speed and lateral bearing in degrees, +90 is actor's right.
The higher hand is specified by high=1 right or -1 left. All learning heads
are evaluated without example poses. Continuous gait, no pickup or drop.
"""
from dataclasses import dataclass
from types import SimpleNamespace as Record
import numpy as np
from am import RAD,PI,HZ,LEG,EX,EY,EZ,L,ID,ids,V,mv,tr,unit,length,align,cross,dot,smooth,blend,xyz,ry,from_world
from control import Actor
from pressure_drive import curve,integrate
from pressure_posture import capped
import portage_field as field
import portage_beat as beat
@dataclass(frozen=True)
class Transport:
    seconds:float=5.27
    speed:float=1.615
    direction:float=.0
    speeds:tuple=()
    directions:tuple=()
    turns:tuple=()
    high:int=1
    phase:float=.344
    tempo:float=1.
    model:str='joint'
    contact:str='body'
    length:float=1.671
    rise:float=.36
    offset:float=.319
    guide:float=1.
    step:float=1.
    order:bool=True
    crossing:bool=True
    bound:float=1.
    rounding:float=.857
    soften:float=.796
    response:float=.831
    variation:float=0.
    seed:int=307
    recovery:float=0.
    def check(self):
        if self.high not in (-1,1):raise ValueError('choose high hand: -1 left or 1 right')
        if not 1.42<=self.seconds<=120.:raise ValueError('1.42 to 120 seconds')
        if not .813<=self.speed<=1.955 or not .88<=self.tempo<=1.176:raise ValueError('check speed and tempo')
        if not np.isfinite([self.direction,self.phase]).all():raise ValueError('invalid direction or phase')
        if self.contact not in ('body','frame'):raise ValueError('unsupported prop')
        if not .92<=self.length<=2.56 or not .236<=self.rise<=.417 or not .205<=self.offset<=.385:raise ValueError('check grip intervals')
        if not 0.<=self.recovery<=1.:raise ValueError('recovery requires [0,1]')
        if not 0.<=self.variation<=1. or (self.variation and self.response<=0.):raise ValueError('variation expects a positive response')
        if not .0<=self.response<=1.:raise ValueError('response range')
        if not .0<=self.bound<=1.:raise ValueError('bound range')
        if not .0<=self.rounding<=1. or not .0<=self.soften<=1.:raise ValueError('rounding or softness outside unit interval')
        if not 0.<=self.guide<=1. or not 0.<=self.step<=1.:raise ValueError('require weights in [0,1]')
        return self
def timeline(command):
    c=command.check()
    pad=int(2.7*HZ);n=int(np.rint(c.seconds*HZ))+1
    t=np.arange(-pad,n+pad)/HZ
    speed=curve(c.speeds,t,c.speed,.122)
    if speed.min()<.81 or speed.max()>1.96:raise ValueError('speed keys outside supported domain')
    direction=curve(c.directions,t,c.direction,.126)*RAD
    heading=curve(c.turns,t,0.,.129)*RAD
    B=ry(heading)
    a=V(np.sin(direction),.0,np.cos(direction))
    velocity=mv(B,a)*speed[:,None]
    lane=integrate(velocity)
    lane-=lane[pad].copy()
    canonical=velocity*0.
    # Keep learned directional carry posture at slower walking speeds.
    mag=speed+.29*np.maximum(.0,1.61-speed)
    canonical[:,0]=c.high*mag*a[:,0]
    canonical[:,2]=mag*a[:,2]
    request=canonical[:,[0,2]]
    raw=beat.pace(request)
    hz=smooth(np.clip(raw*np.sqrt(speed/np.maximum(1.486,speed)),.793,1.294)*c.tempo,.159*HZ)
    if c.bound:
        angles=direction[:,None]*c.high*np.arange(1,4)
        basis=np.column_stack([np.ones(len(t)),np.cos(angles),np.sin(angles)])
        cap=np.clip(basis@field.weights('route')['stride'],.679,.854)
        floor=.5*speed/cap
        hz+=c.bound*smooth(.027*np.logaddexp(.0,(floor-hz)/.027),.091*HZ)
    phase=integrate(hz);phase+=c.phase-phase[pad]
    x=field.context(t,phase,*request.T,hz)
    use=slice(pad,pad+n)
    return Record(t=t,use=use,c=c,n=len(t),h=heading,B=B,dir=direction,speed=speed,lane=lane,
                v=velocity,p=phase,hz=hz,x=x)
def infer(u):
    c=u.c;s=c.high
    y=field.predict(u.x,c.model)
    if c.response:
        from portage_response import apply
        y=apply(u,y)
    data={}
    for key,(i,j)in field.units.items():
        value=y[:,i:j].copy()
        # Orientations are measured in a facing frame, not along the path.
        if key in ('front','sternum','neck'):value[:,1]*=s
        elif key in ('waist','yoke'):value*=s
        elif j-i==3:value[:,0]*=s
        else:
            value=value.reshape(-1,2,3)
            if s==-1:value=value[:,::-1]*[-1.,1.,1.]
        window=.028 if key in ('ankle','thigh','calf','toe')else .031 if key=='pelvis'else .042
        data[key]=smooth(value,window*HZ)
    u.state=Record(**data)
    return u.state
def front(pitch,tip):
    return V(np.sin(tip),np.cos(pitch)*np.cos(tip),np.sin(pitch)*np.cos(tip))
def trunk(u):
    d=u.state;s=u.c.high;B=u.B
    hip=capped(d.waist[:,0],1.013);yaw=capped(d.yoke[:,0],.752)
    lean=capped(d.front[:,0],.47);bank=capped(d.front[:,1],.386)
    line=capped(d.yoke[:,1],.436)
    origin=u.lane+mv(B,d.pelvis*LEG)
    # Account for the shorter ankle and the fitted floor of the the public skeleton rig.
    origin[:,1]=.873+.752*(origin[:,1]-.887)
    origin[:,1]-=.013*np.logaddexp(0.,(origin[:,1]-.893)/.013)
    r={i:B.copy()for i in ids};r[0]=np.broadcast_to(ID,B.shape)
    # Hip twist moves the pelvis independently of the two hands.
    weight=line+bank
    r[1]=align(EY,front(.712*lean,.432*bank))@ry(hip)
    r[2]=align(EY,front(.89*lean-.046,.788*bank))@ry(.313*hip+.687*yaw)
    r[3]=align(EY,front(1.184*lean+.109,1.37*bank))@ry(yaw)
    for j,k in ((6,-1),(32,1)):
        high=(k==s)
        reach=.271 if high else .038
        lift=.057 if high else -.052
        r[j]=r[3]@xyz(0.,-k*reach,capped(weight*1.24,.28)+k*lift)
    midpoint=mv(r[1],L[2])+mv(r[2],L[3])+.5*(mv(r[3],L[6]+L[32])+mv(r[6],L[7])+mv(r[32],L[33]))
    sh=align(midpoint,front(lean,bank))
    for j in (1,2,3,6,32):r[j]=B@sh@r[j]
    neck=capped(smooth(d.neck[:,0],.073*HZ),.556)
    away=capped(smooth(d.neck[:,1],.069*HZ),.426)
    spin=smooth(np.gradient(u.h)*HZ,.137*HZ)
    # Eye direction was not measured; look in the commanded direction up
    # to a limit, with a small anticipation of the turn.
    anticipate=np.interp(u.t+.173,u.t,u.dir)
    look=.18*hip+.228*yaw+.149*spin+.582*np.sin(anticipate)
    nod=.071+.34*lean+.235*(neck-lean)
    r[4]=B@align(EY,front(.677*neck+.081,.731*away))@ry(.618*yaw+.363*look)
    bank=-.271*away
    if u.c.response:
        # Estimate the direction of the skull under this load. Future travel
        # is still a higher-level input, so retain part of the look target.
        g=u.c.response
        ey,upright,tilt=u.eyes.T
        look=look+g*(.754*ey-.594*look)
        nod=nod+.816*g*(upright-nod)
        bank=bank+g*(.696*tilt-.726*bank)
    r[5]=B@ry(capped(look,1.01))@xyz(nod,.0,bank)
    a=Actor(from_world(origin,r));a.heading=u.h.copy();a.travel_yaw=u.h.copy()
    return a
def body_grip(a,u):
    from moving_reach import _follow_upper
    from brace12 import flat_palm
    from grip12 import wrist_cap,shaped_fingers,shape_at
    from am import set_world_parent
    for j,s,i in [(7,-1,0),(33,1,1)]:
        def ray(v):return unit(mv(u.B,v[:,i]))
        d=u.state;up=ray(d.upper);fore=ray(d.fore)
        _follow_upper(a.r,s,up,fore,u.B)
        target=flat_palm(s,ray(d.along),ray(d.normal))
        hand=wrist_cap(s,fore,target,.413,.704,.317)
        set_world_parent(a.r,j+2,hand)
        curve=np.ones(u.n)*.846
        shape=shape_at(s,'shaft',.021,np.zeros(u.n))
        shaped_fingers(a.r,s,shape,curve,np.ones(u.n)*.857)
def transport(cmd=None,**kwargs):
    from portage_feet import place
    if cmd is not None and kwargs:raise ValueError('give a request or named arguments')
    u=timeline(cmd if cmd is not None else Transport(**kwargs))
    infer(u)
    a=trunk(u)
    place(a,u)
    prop=None
    if u.c.contact=='frame':
        from portage_contact import grasp
        prop=grasp(a,u)
    else:body_grip(a,u)
    y=a.finish()
    return Record(body=y[u.use].copy(),actor=a,control=u,prop=prop,cmd=u.c,t=u.t[u.use],phase=u.p[u.use],bearing=u.h[u.use])
