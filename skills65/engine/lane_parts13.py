"""12.6 build single, independently controlled tasks. The route editor deals
with ranges and support choices. It may not supply poses or force joint values.
"""
from types import SimpleNamespace as NS
from dataclasses import dataclass,asdict,replace
from kin12 import *
from flight_program13 import take as airborne
from rail_exit13 import Fly
from leap_route13 import Leap
from edge_down13 import StepOff
from ladder12 import Ladder,climb
from shelter7 import Shelter,shelter
from overlap13 import contacts
from body12 import Walk,solve
from blocks12 import ledges

@dataclass
class Line:
    parts:list
    spacing:list
    seed:int=612789
    hz:int=60
    pace:float=1.
    strategy:str='coupled'
    width:float=3.61
    def check(self):
        if self.strategy not in ['fixed','nearest','overlap','phase','coupled','learned','legacy','plain']:
            raise ValueError('unknown joining strategy')
        if not 2<=len(self.parts)<=20 or len(self.spacing)!=len(self.parts)-1:
            raise ValueError('supply one fewer spacing than tasks')
        if not 2.41<=self.width<=6.82 or not 30<=self.hz<=120:raise ValueError('width or sampling rate')
        if not .79<=self.pace<=1.19:raise ValueError('pace outside range')
        for d in self.spacing:
            if not 1.27<=float(d)<=24.13:raise ValueError('runway too short or too long')
        return self

LABELS={'Rail':'撑越','Leap':'跨越','StepOff':'下落','Ladder':'攀梯','Shelter':'进入掩体','Stride':'跑动'}
CLASSES=dict(Rail=Fly,Leap=Leap,StepOff=StepOff,Ladder=Ladder,Shelter=Shelter)
def padded(y,n):
    z=np.asarray(y,dtype=float)
    return np.pad(z[:n],(0,max(0,n-len(z))),mode='edge')
def record(index,kind,x,q,a,on,off,events,h_in,h_out,level,inbound,outbound,side,margin):
    h=q.hz;n=len(x);t=np.arange(n)/h
    markers=contacts(x)
    # Derivatives are taken after normalising the actor to uncompensated
    # world space. Their *time* scale is retained, including deceleration.
    v=np.gradient(smooth(x[:,:3],h*.078),t,axis=0)
    heading=np.unwrap(yaw(v))
    root_speed=length(flat(v))
    pos=np.r_[.0,np.cumsum(length(flat(np.diff(smooth(x[:,:3],h*.047),axis=0))))]
    rel=markers-markers[:,:1]
    local=rel.copy()
    local[:,:,1]+=x[:,1,None]
    vel=np.gradient(smooth(rel,h*.017),t,axis=0)
    dx=np.gradient(smooth(markers,h*.021),t,axis=0)
    foot=padded(inbound,n) if inbound is not None else None
    upper=padded(outbound,n) if outbound is not None else None
    if not np.isfinite(x).all():raise ValueError('invalid actor output')
    return NS(index=index,kind=kind,x=x,hz=h,t=t,params=q,n=n,v=v,heading=heading,speed=root_speed,dist=pos,
        marks=markers,relative=rel,depth=local,dv=vel,dw=dx,entry=foot,exit=upper,level=float(level),begin=on,end=off,
        left=bool(side),arrive=h_in,leave=h_out,scene=a.scene,events=events,margin=margin)
def single(index,kind,q):
    if kind=='Ladder':
        x,a=climb(q,True);side=q.first_right
        t0=a.onset;tn=a.crest
        notes=[['第一脚上梯',t0],['双手接力',t0+.47*a.d],['登上平台',tn],['离梯转向',tn+.684]]
        entry=a.e.phase+.5*side;leave=a.l.phase+.5*side
        return record(index,kind,x,q,a,t0,tn,notes,q.approach*RAD,q.departure*RAD,a.H,entry,leave,side,(.68,1.02))
    if kind=='Shelter':
        x,a=shelter(q,True);side=q.left
        return record(index,kind,x,q,a,a.cut,a.t[-1],a.events,q.angle*RAD,.0,.0,a.phi+.5*side,None,side,(.83,.0))
    x,a,notes=airborne(kind,asdict(q))
    side=.5*int(q.left)
    if kind=='Rail':
        entry=a.e.phi+side;leave=a.l.phi+side
        angle=.0;reserve=(.553,.612)
    else:
        entry=a.early.phi+side;leave=a.late.phi+side
        angle=q.angle;reserve=(.528,.586)
    return record(index,kind,x,q,a,a.onset,a.landing,notes,(angle+q.approach)*RAD,(angle+q.departure)*RAD,-q.drop,
             entry,leave,q.left,reserve)

def block(q,k):
    settings=q.parts[k].copy()
    kind=settings.pop('kind')
    if kind not in CLASSES:raise ValueError('unknown task '+str(kind))
    if kind=='Shelter' and k+1!=len(q.parts):raise ValueError('observation must end a line')
    skin=CLASSES[kind]
    if kind=='Leap':settings['kind']=settings.pop('surface','gap')
    flip='first_right' if kind=='Ladder'else 'left'
    # Unspecified sides are free. Specifying either side makes a firm
    # instruction, useful when an object belongs to one hand.
    if kind=='Shelter' and flip not in settings:settings[flip]=False
    side_options=[settings.pop(flip)]if flip in settings else [False,True]
    if not all(isinstance(v,bool)for v in side_options):raise ValueError('side must be true or false')
    settings['seed']=int(q.seed+1061*k+settings.get('seed',0))
    settings['hz']=q.hz
    for key in ['speed','exit_speed']:
        if key in settings and settings[key]:settings[key]=float(settings[key])*q.pace
    if kind=='Shelter':
        if not settings.get('speed',1.):raise ValueError('a moving finish is required')
        settings.setdefault('run_in',2.48)
    else:
        settings.setdefault('before',1.796 if not k else 2.267)
        settings.setdefault('after',1.867 if k+1==len(q.parts)else 2.416)
    return [single(k,kind,skin(**settings,**{flip:v}))for v in side_options]

def variants(q):
    q.check()
    return [block(q,k)for k in range(len(q.parts))]
