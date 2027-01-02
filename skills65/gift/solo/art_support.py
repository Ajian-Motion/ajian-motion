"""Task-space authoring on the neutral 51-joint actor.
Specify what the actor touches in metres. Pelvis, gaze and fingers share one
clock with the tool. Scene geometry is procedural, with no mesh dependency.
"""
import numpy as np
from scipy.interpolate import PchipInterpolator, CubicSpline
from am import (EX,EY,EZ,ID,HZ,V,length,unit,dot,cross,flat,mv,tr,ry,xyz,degrees,
                smooth,smoother,arr,vec,align,blend,Rigid,fk,generate,grip12,RAD,PI)
from control import Actor
from assembly import (Stage,box,block,rod,bead,line,loop,cylinder,canvas_ball,
                      turn_part,INK,IRON,STEEL,BLUE,JADE,PINE,LEAF,GOLD,SUN,
                      MILK,CLAY,LIME,SAND,OAK,BARK,PLUM,SKY,PEACH,COAL,MOSS)
from furniture import table
from kin12 import qtime,quat,frame,fixq,mat,rotvec,expv,ids,par,L,T,set_world_parent
TAU=2.*PI
sin,cos=np.sin,np.cos
LEFT,RIGHT=-1,1
PAIR=(-1,1)
RED=[.827,.254,.174]
CREAM=[.947,.867,.654]
GLASS=[.44,.748,.86]
PURPLE=[.444,.375,.721]
ICE=[.751,.852,.827]
DARK=[.126,.222,.265]


def aim(direction,hint=EY):
    """Build +Z along an instrument. The side axis has a stable roll cue."""
    z=unit(direction)
    x=unit(cross(hint,z))
    return np.stack((x,cross(z,x),z),-1)


def along(direction,hint=EZ):
    """Build +Y along the implement, retaining the forward-facing side."""
    y=unit(direction)
    x=unit(cross(y,hint))
    return np.stack((x,y,cross(x,y)),axis=-1)


def add(v,x=0.,y=0.,z=0.):
    return v+V(x,y,z)


def wave(t,start,stop):
    return smoother(t,start,stop)


def pulse(t,at,span):
    return np.exp(-((t-at)/span)**2)


def hold(t,a,b,c,d):
    return wave(t,a,b)*(1.-wave(t,c,d))


def follow(v,seconds=.08):
    return smooth(v,seconds*HZ)


def draw_curve(t,*keys):
    knots=np.array([p[0] for p in keys],float)
    if len(keys)<2 or min(np.diff(knots))<=0:
        raise ValueError('Need ordered time/value pairs')
    values=np.array([p[1] if len(p)==2 else p[1:] for p in keys],float)
    return PchipInterpolator(knots,values,axis=0)(t.clip(knots[0],knots[-1]))


def contact_time(u,start=.06,end=.94):
    return hold(u,0.,start,end,1.)


def band(u,a=.12,b=.86,edge=.14):
    return wave(u,max(.0,a-edge),a)*(1.-wave(u,b,min(1.,b+edge)))


def vessel(r=.043,h=.15,tone=JADE):
    return [cylinder([0,0,0],r,h,tone),loop([0,.48*h,0],EY,r+.003,.006,.012,MILK)]


def plank(a,b,w,d,tone):
    p,q=np.array(a,float),np.array(b,float)
    axis=unit(q-p)
    ref=EY if abs(axis[1])<.9 else EZ
    return block(.5*(p+q),[w,d,length(q-p)],tone,aim(axis,ref))


def disk(c,axis,r,d,tone,n=26):
    return cylinder(c,r,d,tone,align(EY,unit(np.array(axis,float))),n)


def clamp_norm(v,mx=1.):
    return v*np.minimum(1.,mx/np.maximum(1.e-9,length(v)))[...,None]


class Shot:
    """A compact layer over the shared support, wrist and foot solvers."""
    def __init__(self,seconds,seed=1517,stance=.246,stagger=-.106,travel=None,seat=False,base=None,env=None):
        seconds=float(seconds)
        if not 1.1<=seconds<=24:raise ValueError('Use a shot from 1.1 to 24 seconds')
        if base is not None:x=base
        elif seat:
            x,q=generate('seat',True,start='sit',end='stand',before=seconds+.48,
                         height=.448,width=.217,hands='loose',style='bench',seed=seed)
            x=x[8:8+int(round(seconds*HZ))+1]
            if env is None:env=q.scene
        elif travel:
            options=dict(seconds=seconds,seed=seed,version='D_multi',life=.939,stance=stance)
            options.pop('stance')
            options.update(travel)
            x=generate('walk',**options)
        else:
            x=generate('stand',seconds=seconds,seed=seed,stance=stance,stagger=stagger,life=.738)
        self.a=Actor(x)
        self.t=self.a.t
        self.u=self.t/self.t[-1]
        self.n=len(self.t)
        self.d=self.t[-1]
        self.zeros=self.t*0.
        self.stage=Stage('Ajian',self.a,scene=env if env is not None else dict(blocks=[],objects=[]))
        self.rest=self.a.root.copy()
        self.face=ry(self.a.travel_yaw)
        self.sitting=seat

    def v(self,p):
        return vec(np.asarray(p,float),self.n)

    def local(self,p,delay=.029):
        return follow(self.a.root,delay)+mv(self.face,p)

    def C(self,*v):
        return draw_curve(self.u,*v)

    def mix(self,a,b,t):
        return self.v(a)+(self.v(b)-self.v(a))*t[:,None]

    def mark(self,**event):
        self.stage.labels(*[(k.replace('_',' '),min(self.d,max(0.,val*self.d)))for k,val in event.items()])

    def body(self,dip=0.,side=0.,back=0.,lean=0.,twist=0.,roll=0.,hips=.36):
        if not self.sitting:
            self.a.support(down=dip,back=back,side=side,pitch=lean*.17,twist=twist*hips,
                           roll=roll*.22,spread=np.maximum(0,np.asarray(dip))*39.)
        self.a.torso(lean,twist,roll,head_retain=.46)
        return self

    def eyes(self,target,amount=.77,lead=.071):
        self.a.look_at(target,amount,lead=lead,horizontal=58.,vertical=43.,rate=211.,response=.073)
        return self

    def static(self,parts):
        self.stage.put(parts)

    def prop(self,name,parts,c,rotation=ID,show=None,hide=None):
        obj=Rigid(self.v(c),rotation)
        self.stage.add(name,obj,parts,show=show,hide=hide)
        return obj

    def rope(self,name,start,end,r=.005,tone=BARK,seg=9):
        # A unit shaft scaled along local Y. The two endpoints can move
        # independently, e.g. a rope over a sheave or a bowstring.
        lo,hi=self.v(start),self.v(end)
        d=hi-lo
        basis=along(d,EX if np.mean(abs(unit(d)[:,0]))<.75 else EZ)
        obj=self.prop(name,[cylinder([0,0,0],r,1.,tone,n=seg)],(hi+lo)*.5,basis)
        self.stage.scene['objects'][-1]['stretch']=length(d).round(6).tolist()
        return obj

    def hand(self,s,target,axis=EY,inward=None,*,form='shaft',on=1.,close=None,r=.032,pole=None,
             mode='auto',solver='auto',name='grip',refine=2):
        # Give the pole a little room to move with the task.
        target=self.v(target)
        axis=unit(self.v(axis))
        base=-s*EX if inward is None else inward
        palm=self.v(base).copy()
        bad=length(cross(palm,axis))<.028
        if np.any(bad):
            # Select a continuous fallback projected into the grip plane.
            other=EY if np.median(abs(axis[bad,1]))<.77 else EZ
            palm+=np.exp(-(length(cross(palm,axis))/.17)**2)[:,None]*other
        if pole is None:
            lift=wave(target[:,1],1.13,1.67)
            pole=V(s*(.43+.36*lift),-.898+.76*lift,-.62)
        self.a.hold(s,target,axis=axis,inward=palm,kind=form,on=on,close=close,radius=r,pole=pole,
                    axis_mode=mode,solver=solver,name=name,refine=refine)
        where=self.a.contacts.get(s)
        if where is None:return target
        w=9 if s<0 else 35
        return self.a.at(w)+mv(self.a.r[w],where.origin)

    def palm(self,s,target,forward=EZ,normal=-EY,on=1.,**options):
        return self.hand(s,target,forward,normal,form='flat',on=on,**options)

    def tool(self,s,name,parts,c,rotation=ID,axis=EY,normal=None,grip=(0.,0.,0.),*,follow_hand=1.,**opts):
        obj=Rigid(self.v(c),rotation)
        goal=obj.point(grip)
        point=self.hand(s,goal,obj.direction(axis),normal,name=name,**opts)
        obj.center=obj.center+follow_hand*(point-goal)
        self.stage.add(name,obj,parts)
        return obj

    def two(self,name,parts,c,rotation,spots,axis=EX,normal=-EY,*,style='shaft',solver='auto',strength=1.,mode='auto'):
        ob=Rigid(self.v(c),rotation)
        error=0.
        for side,offset in zip(PAIR,spots):
            p=ob.point(offset)
            n=-side*EX if normal is None else normal
            hit=self.hand(side,p,ob.direction(axis),n,on=strength,form=style,solver=solver,mode=mode,name=name)
            error+=.5*(hit-p)
        ob.center=ob.center+error
        self.stage.add(name,ob,parts)
        return ob

    def table(self,h=.80,z=.552,w=1.04,d=.558,x=0.):
        self.stage.put(table(w,d,h),[x,0.,z])

    def done(self):
        return self.stage
