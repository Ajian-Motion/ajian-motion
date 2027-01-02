"""Ajian the public skeleton low-level offline toolkit and an offline motion interchange writer."""
from pathlib import Path
import os,sys,json
from kin12 import *
import grip12,reach12,rest12,course12,stations12,seat12,body12,objects12
from objects12 import object_tracks,object_motion,flat_room,place_parts,stand_object,box,cylinder,turn_part,round_shape
# General generators only. This file has no task sequences.
import importlib, dataclasses, inspect
import side12,lower12,action12 as act,brace12,feet12
from types import SimpleNamespace
from scipy.interpolate import PchipInterpolator
HZ=60
REGISTRY={
 'stand':'rest12 Idle standing','walk':'body12 Walk solve','run':'body12 Walk solve','sprint':'body12 Walk solve',
 'course':'course12 Course course','travel':'route12 Travel travel','turn':'pivot12 Pivot pivot',
 'side':'side12 Side lateral','squat':'lower12 Lower lower','kneel':'lower12 Lower lower',
 'crouch':'crouch_move12 CrouchMove duck','rise':'rise_go12 RiseGo rise_go','seat':'seat12 Seat seat',
 'balance':'balance12 Recover recover','trip':'misstep12 Misstep misstep',
 'jump':'jump12 Jump jump','cross':'cross12 Crossing crossing','vault':'vault12 Vault vault','ladder':'ladder12 Ladder climb',
 'stairs':'stairs12 Stairs stairs','hill':'hike12 Hike hike','terrain':'free_terrain12 FreeTerrain outdoors',
 'cover':'shelter7 Shelter shelter','return_stairs':'through_stairs12 ThroughReturn through'}
DEFAULTS={'terrain':dict(params={}), 'run':dict(gait='run',speed=2.95),'sprint':dict(gait='sprint',speed=5.35),
 'squat':dict(mode='squat',level=.57,hands='free'),'kneel':dict(mode='knee')}
def spec(key):
 module,cfg,gen=REGISTRY[key].split()
 mod=importlib.import_module(module)
 return getattr(mod,cfg),getattr(mod,gen)
def options(key):
 cls,_=spec(key)
 return {k:v.default for k,v in cls.__dataclass_fields__.items()}|DEFAULTS.get(key,{})
def generate(key,context=False,**kw):
 cls,fn=spec(key)
 if kw.get('hz',60)!=60: raise ValueError('Body uses 60 fps')
 if key=='return_stairs' and 'stride' not in kw and kw.get('highest',10)%2==1:
  kw['stride']=1
 cfg=cls(**(DEFAULTS.get(key,{})|kw))
 if key=='return_stairs':
  if not 1.97<=cfg.runout<=4.79:raise ValueError('runout after the stairs must be 1.97..4.79 m/s')
  if cfg.stride not in (1,2) or cfg.highest%cfg.stride:raise ValueError('highest must be divisible by stride. Set stride=1 for an odd number of steps.')
  if not .123<=cfg.rise<=.183 or not .285<=cfg.tread<=.34:raise ValueError('return_stairs requires rise 0.123..0.183 m and tread 0.285..0.340 m')
 if key=='jump' and cfg.action=='spring' and (abs(cfg.stagger)>.058 or not .16<=cfg.stance<=.287):
  raise ValueError('spring requires |stagger| <= 0.058 m and stance 0.160..0.287 m')
 return fn(cfg,debug=context)
def clock(seconds):return np.arange(round(seconds*60)+1)/60.
def alpha(t,a,b,c,d):
 if not a<b<=c<d:raise ValueError('require a < b <= c < d')
 return smoother(t,a,b)*(1-smoother(t,c,d))
def curve(t,*knots):
 # C1, shape preserving, seconds. Scalars or vectors.
 a,b=zip(*knots)
 return PchipInterpolator(a,np.asarray(b),axis=0)(np.clip(t,a[0],a[-1]))
def arr(x,n):return np.broadcast_to(np.asarray(x,dtype=float),(n,))
def vec(x,n):return np.broadcast_to(np.asarray(x,dtype=float),(n,3))
def retime(x,time,grid=None):
 if grid is None:grid=np.arange(len(x))/60
 y=sample(x,time,np.asarray(grid))
 return fixq(y)
def remap(t,x,events):
 t1,t0=map(np.array,zip(*events))
 if np.any(np.diff(t1)<=0) or np.any(np.diff(t0)<=0):raise ValueError('non-monotone time')
 return retime(x,curve(t,*events))
def sidestep(t,distance,start,end,count=0,**kw):
 """Signed local right. Retime the support changes of the learned step, not a concatenation."""
 if not 0<start<end<t[-1]:raise ValueError('leave time before and after stepping')
 dur=t[-1]-end
 cfg=dict(stance=.236,look=9,life=.77)|kw
 x,s=generate('side',True,**cfg,distance=distance,count=count,wait=max(start,.59),settle=max(dur,.78))
 orig=(len(x)-1)/60
 keys=[(0.,0.)]+list(zip(np.linspace(start,end,len(s.edges)),s.edges))+[(t[-1],orig)]
 y=remap(t,x,keys)
 return y
def dip(t,a,b,c,d,level=.56,seed=21):
 """S6 lowering and rising phases with a user-timed hold. Returns 0..1."""
 if not 0<=a<b<=c<d<=t[-1]:raise ValueError('bad time interval')
 ctx=lower12.lower_time(lower12.Lower(mode='squat',level=level,seed=seed,hands='free'))
 u=np.where(t<=b,ctx.start+(t-a)/(b-a)*(ctx.stop-ctx.start),ctx.rise+(t-c)/(d-c)*(ctx.top-ctx.rise))
 u=np.where((t>b)&(t<c),ctx.stop,u)
 return np.clip(np.interp(u,ctx.t,ctx.load),0,1)
def placed(x,xyz0=(0,0,0),heading=0):
 y=act.orient_world(x.copy(),heading)
 y[:,:3]+=xyz0
 return y
def swivel(s,shape,axis,inward,shoulder,target,pole,on):
 """A vertical pull or a freely rotating handle may turn under the palm.
 Use the hand's approach to orient the grasp, with a continuous finger
 direction as the panel or implement swings around the actor.
 """
 upper,fore,_,_=reach12.aim_joint(shoulder,target,pole,s,straight=.245,fold=2.325)
 fore=smooth(fore,2.31)
 lateral=s*cross(fore,axis)
 n=length(lateral)
 active=(n>.26)&(on>.01)
 if not active.any():return inward
 ix=np.arange(len(n))
 # Bridge singular instants without inheriting an angular branch from
 # the moving object. Project the interpolated result onto the current axis.
 v=np.stack([np.interp(ix,ix[active],col[active])for col in lateral.T],axis=1)
 v=smooth(v,2.72)
 v=unit(v-axis*dot(v,axis)[:,None])
 return np.where((length(v)>.9)[:,None],v,inward)

def shaft_sign(s,shape,axis,inward,shoulder,target,pole,on):
 """A round handle is a line. Select its handed direction once per contact,
 using the wrist that each choice would require. Keep the palm normal.
 No choice is made frame-by-frame while a hand is closed.
 """
 rotations=[grip12.align_shape(s,shape,d*axis,inward)for d in (1,-1)]
 penalties=[]
 for r in rotations:
  direction,normal=reach12.palm_directions(s,r)
  wrist=target-mv(r,shape.origin)
  upper,fore,elbow,tip=reach12.aim_joint(shoulder,wrist,pole,s,straight=.218,fold=2.385,fade=.013)
  along=np.clip(dot(direction,fore),-1.,1.)
  off=length(tip-wrist)
  # Strong preference for a front-facing hand, with a small reach term.
  penalties.append(1.-along+3.*np.maximum(-along,0.)**2+off*3.)
 mask=np.flatnonzero(on>.00001)
 direction=np.ones(len(on))
 if len(mask):
  for q in np.split(mask,np.flatnonzero(np.diff(mask)>1)+1):
   costs=[np.average(v[q],weights=on[q]**3)+.17*np.quantile(v[q],.97) for v in penalties]
   if costs[1]+.06<costs[0]:direction[q]=-1.
  # Pad the unconstrained sides so a smoothing pass cannot see a sign flip.
  prev=mask[np.maximum(0,np.searchsorted(mask,np.arange(len(on)),side='right')-1)]
  nxt=mask[np.minimum(len(mask)-1,np.searchsorted(mask,np.arange(len(on))))]
  t=np.arange(len(on))
  direction=direction[np.where(t-prev<nxt-t,prev,nxt)]
 return direction

class Body:
 """One mutable actor. Apply locomotion, then support and torso, finally look and hands."""
 def __init__(self,x,pos=(0,0,0),heading=0):
  y=placed(x,pos,heading)
  self.n=n=len(y);self.t=np.arange(n)/60;self.z=np.zeros(n)
  p,self.r=fk(y);self.root=p[1];self.contacts={}
  self.heading=yaw(mv(self.r[1],EZ))
 @property
 def p(self):return fk(self.finish())[0]
 def at(self,j):return act.estimate(self.root,self.r,j) if j!=1 else self.root.copy()
 def finish(self):return fixq(from_world(self.root,self.r))
 def shift(self,right=0,forward=0,down=0,spread=0,heading=None):
  # Keep the two current ankle trajectories, including swing height, yaw and toe roll.
  n=self.n;h=self.heading if heading is None else arr(heading,n)*RAD
  offset=mv(ry(h),V(arr(right,n),-arr(down,n),arr(forward,n)))
  before={j:self.at(j) for j in (69,70,71,83,84,85)}
  rr=self.r
  cost=[]
  for j in (69,83):
   goal=before[j+2]
   a,b=length(L[j+1]),length(L[j+2])
   v=before[j]+offset-goal
   cost.append(v[:,1]-np.sqrt(np.maximum(.002,(a+b-.0004)**2-length(flat(v))**2)))
  offset[:,1]-=np.maximum(0,np.maximum(*cost))
  self.root+=offset
  for j,s in ((69,-1),(83,1)):
   goal=before[j+2];hip=before[j]+offset
   d=unit(goal-before[j])
   v=before[j+1]-before[j]
   pole=v-dot(v,d)[:,None]*d
   hint=unit(pole+mv(ry(h+s*.12),EZ)*.0015)
   hint=mv(ry(s*arr(spread,n)*RAD),hint)
   knee,ank=feet12.bend_chain(hip,goal,hint,length(L[j+1]),length(L[j+2]))
   for k,a,b in [(j,hip,knee),(j+1,knee,ank)]:
    rr[k]=align(before[k+1]-before[k],b-a)@rr[k]
  return self
 def torso(self,bend=0,twist=0,roll=0,head_retain=.45):
  n=self.n;r=self.r
  p,y,z=(arr(u,n)*RAD for u in (bend,twist,roll))
  axis=ry(self.heading);old=r[5]
  for j,w in [(2,.62),(3,.38)]:
   d=axis@xyz(p*w,y*w,z*w)@tr(axis)
   set_world_parent(r,j,d@r[j])
  r[5]=blend(r[5],old,head_retain)
  return self
 def load(self,depth,back=None,lean=None,side=0,spread=0):
  # depth in metres. User controls the trajectory and optional lateral load.
  u=arr(depth,self.n)
  self.shift(right=side,down=u,forward=-(.35*u if back is None else back),spread=spread)
  return self.torso(u*94 if lean is None else lean)
 def look(self,target,on=1,limit=62,tilt=40):
  r=self.r;g=vec(target,self.n);w=arr(on,self.n)
  for j,f in [(4,.37),(5,1.)]:
   v=mv(tr(r[5]),unit(g-self.at(5)))
   a=np.clip(np.unwrap(yaw(v)),-limit*RAD,limit*RAD)
   p=-np.clip(np.arcsin(np.clip(v[:,1],-1,1)),-tilt*RAD,tilt*RAD)
   delta=r[5]@xyz(f*w*p,f*w*a,0)@tr(r[5])
   set_world_parent(r,j,delta@r[j])
  return self
 def grip(self,sign,goal,on,close,kind='vessel',*,axis=EY,inward=None,radius=.034,tilt=0,pole=None,hand=None,refine=2,axis_mode="auto",solver="auto"):
  # Contact is the profile origin. axis = long direction or fingertip direction for a flat palm.
  if sign not in (-1,1):raise ValueError('use -1/+1')
  s=sign;n=self.n;r=self.r;before=r.copy()
  target=vec(goal,n);a=np.clip(arr(on,n),0,1);c=np.clip(arr(close,n),0,1)
  axis=unit(vec(axis,n))
  pole=mv(ry(self.heading),V(.45*s,-.78,-.79)) if pole is None else vec(pole,n)
  inward=mv(ry(self.heading),-s*EX) if inward is None else vec(inward,n)
  norm=unit(inward-axis*dot(inward,axis)[:,None])
  if hand is None and np.min(length(norm))<.99:raise ValueError('inward parallel to axis')
  if kind=='flat':
   table=brace12.support_plane(s)
   def many(f):return np.broadcast_to(f,(n,)+f.shape)
   sh=SimpleNamespace(origin=many(table.origin),digits=many(table.digits),spread=many(table.spread),axis=vec(EX,n))
   rot=brace12.flat_palm(s,axis,norm) if hand is None else hand
  else:
   if axis_mode not in ('auto','directed','swivel','power'):raise ValueError('expected auto, swivel, power or directed shaft axis')
   if axis_mode=='power':
    if kind not in ('shaft','vessel') or hand is not None:raise ValueError('power grip needs a round handle with no hand orientation override')
    from bar_grasp import power
    plan=power(s,self.at(7 if s<0 else 33),target,axis,norm,pole,a,self.heading,kind,radius)
    sh=plan.profile;pole=plan.pole;hand=plan.ideal
   else:sh=grip12.shape_at(s,kind,radius,arr(tilt,n))
   if hand is None and kind=='shaft' and axis_mode=='swivel':
    norm=swivel(s,sh,axis,norm,self.at(7 if s<0 else 33),target,pole,a)
   if hand is None and kind=='shaft' and axis_mode=='auto':
    sign_choice=shaft_sign(s,sh,axis,norm,self.at(7 if s<0 else 33),target,pole,a)
    axis=axis*sign_choice[:,None]
   rot=grip12.align_shape(s,sh,axis,norm) if hand is None else hand
  from stable_arm import close_reach,qualities
  if solver not in ('auto','classic','offset','plane'):raise ValueError('expected auto, classic, offset or plane reach')
  if solver=='plane' and kind!='flat':raise ValueError('plane expects a flat hand')
  rot=np.broadcast_to(rot,(n,3,3))
  def solve(fn):
   guess=target.copy()
   for k in range(refine+1):
    cur=before.copy()
    hit=fn(cur,self.root,s,guess,rot,pole,sh,a,HZ)
    err=target-hit.point
    guess+=err*(np.minimum(.024/np.maximum(hit.delta,1e-7),1)*a**4)[:,None]
   return cur,hit,err
  which='offset' if solver=='offset' else 'classic'
  if solver=='plane':
   from surface import pad_pose
   which='plane'
   cur,hit,err=solve(pad_pose)
  else:cur,hit,err=solve(close_reach if which=='offset' else grip12.bend_pose)
  if solver=='auto':
   first=qualities(cur,s,length(err),a)
   # Near the shoulder the elbow plane can be unstable even with a
   # bounded wrist. Compare complete solutions, never switch per-frame.
   if first[0]>17. or first[1]>14. or first[2]>.044:
    alt=solve(close_reach)
    other=qualities(alt[0],s,length(alt[2]),a)
    def cost(q):
     peak,change,miss=q
     return max(0.,peak-13.)+.58*max(0.,change-8.)+42.*miss
    if cost(other)+.1<cost(first):cur,hit,err=alt;which='offset'
  grip12.shape_transition(cur,s,sh,before,a,c)
  self.r=cur
  self.contacts[s]=SimpleNamespace(goal=target,point=hit.point,error=length(err),active=a,profile=sh,solver=which)
  return self.contacts[s]
class Rigid:
 def __init__(self,center,rotation=None):
  self.center=np.asarray(center,float)
  if self.center.ndim!=2 or self.center.shape[1]!=3:raise ValueError('center [n,3]')
  n=len(self.center)
  self.rotation=np.broadcast_to(ID if rotation is None else rotation,(n,3,3))
 def direction(self,v):return mv(self.rotation,np.asarray(v))
 def point(self,local):return self.center+self.direction(local)
 def attach(self,actor,sign,local,on,close,kind='vessel',*,axis=EY,inward=None,**kw):
  return actor.grip(sign,self.point(local),on,close,kind,axis=self.direction(axis),
              inward=None if inward is None else self.direction(inward),**kw)
 def prop(self,name,parts):
  return object_motion(name,np.arange(len(self.center))/60,self.center,self.rotation,parts)
