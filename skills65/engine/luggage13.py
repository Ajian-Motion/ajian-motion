"""Cabin case geometry and the existing 13.1.2 controller adapter."""
from entry_pail13 import *
from support_load13 import settle,hinge
from dataclasses import asdict
import copy
@dataclass
class Luggage:
 lateral:float=.34
 front:float=.18
 weight:float=.115
 side:int=1
 turn:float=18.
 speed:float=1.10
 cruise:float=2.1
 width:float=.154
 depth:float=.409
 height:float=.346
 handle:float=.090
 stance:float=.212
 seed:int=135041
 hz:int=60
 def proxy(self):
  if not(.23<=self.lateral<=.54 and .07<=self.front<=.425 and .01<=self.weight<=.24 and .13<=self.width<=.185 and .32<=self.depth<=.48 and .32<=self.height<=.38 and .073<=self.handle<=.105):raise ValueError('case reach or dimensions')
  e=np.clip((self.weight-.023)/.177,0,1)
  return Pail(fill=e,side=self.side,turn=self.turn,speed=self.speed,cruise=self.cruise,
    reach=np.clip(self.front,.106,.257),stance=self.stance,height=self.height+self.handle-.155,
    radius=max(.109,self.width*.5+.025),handle=.155,seed=self.seed,hz=self.hz).check()
def prepare_case(c,model):
 p=c.proxy()
 a=layout(p)
 # Use actual requested location and real handle height at both stops.
 for i,j in enumerate((0,-1)):
  center=.5*(a.base[71][j]+a.base[85][j])*V(1,0,1)
  a.grips[i]=center+a.R[j]@V(c.lateral*c.side,c.height+c.handle,c.front)
 d=predict(p,model)
 one_side(a,d,1.)
 return a,d
def luggage_mesh(c):
 w=c.width;h=c.height;d=c.depth;g=c.handle
 ink=[.068,.151,.166];teal=[.07,.409,.392];edge=[.115,.52,.487];leather=[.552,.295,.144];brass=[.906,.656,.317];cream=[.96,.833,.597]
 parts=[box([0,.509*h,0],[w-.005,h-.022,d-.016],teal),box([0,.51*h,0],[w*.28,h-.014,d-.007],ink)]
 for j in (-1,1):
  parts.append(box([0,h-.003,j*.058],[.055,.023,.045],brass))
  parts.append(tube([0,h,j*.058],[0,h+g,j*.058],.0113,leather))
  parts.append(box([j*(w*.5-.002),h*.51,0],[.005,h-.048,d-.05],edge))
  for sign in (-1,1):
   parts.append(box([0.,h*.51,sign*d*.29],[w+.004,h-.011,.024],leather)) if j>0 else None
   parts.append(box([j*w*.50,.654*h,sign*.29*d],[.012,.039,.032],brass))
   parts.append(box([j*w*.366,.011,sign*d*.399],[.022,.022,.045],ink))
  for t in (-1,1):
   parts.append(box([0.,h*.509+t*(h*.5-.028),j*(d*.5-.019)],[w+.002,.042,.037],ink))
  parts.append(box([j*w*.509,h*.56,0],[.007,.049,.082],brass))
  parts.append(box([j*w*.544,h*.56,0],[.006,.034,.069],cream))
 parts.append(tube([0,h+g,-.067],[0,h+g,.067],.015,leather))
 return parts
def dress_case(a,grip,c):
 t=a.t;n=len(t)
 # Mild pendulum lag while suspended. No adjustment to skeletal controls.
 c0=grip[:,1]-c.height-c.handle
 free=smoother(c0,.018,.154)
 acc=mv(tr(a.R),np.gradient(np.gradient(smooth(grip,.104*a.hz),t,axis=0),t,axis=0))
 u=(.14-.075*a.e)*np.tanh(acc[:,2]/4.)*free
 turn=a.R@xyz(u)
 pos=grip-mv(turn,EY)*(c.height+c.handle)
 pos[:,1]=np.maximum(0.,pos[:,1])
 a.scene=flat_room('手提行李箱',lo=-3,hi=max(3.,a.root[:,2].max()+3.),width=10.)
 a.scene['objects']=[object_motion('行李箱',t,pos,turn,luggage_mesh(c))]
 a.handle=grip
 a.events=[[k,round(float(v),4)]for k,v in [('准备',.28),('提手',a.t0),('起身',a.t0+.24),('起步',a.clock.ramps[0].t0),('转向',.5*(a.t0+a.t1)),('收步',a.clock.ramps[-1].t0),('放稳',a.t1),('松手',a.t1+.19)]]
 return fixq(from_world(a.root,a.r)),a
def original_adapter(c,model):
 a,d=prepare_case(c,model);p=a.p
 hinge(a,p.side,(a.t0,a.t1),a.grips,p.fill,p.radius)
 y=desired(a,d,1.)
 draft=copy.copy(a);draft.root=a.root.copy();draft.r=a.r.copy();draft.feet=[f.copy()for f in a.feet]
 g=contact19(draft,y)
 error=settle(draft,p.side,(a.t0,a.t1),g,.023+.177*p.fill)
 a.root+=mv(a.R,error)
 return dress_case(a,contact19(a,y),c)
