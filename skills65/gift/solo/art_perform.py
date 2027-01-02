"""Open-hand cues, travel and response on the neutral actor.
All positions use metres in a moving body frame with the ground at zero.
"""
from art_support import *
from am import clock, sidestep


def _sequence(t,keys):
    x=np.array(keys,float)
    if len(x)<2 or min(np.diff(x[:,0]))<=0:raise ValueError('Order the hand keys in time')
    a=x[:,0]
    c=PchipInterpolator(a,x[:,1:],axis=0)
    return c(t.clip(a[0],a[-1]))


def make_gesture(sign,actor,pose,active):
    """Add individual finger articulation without changing the wrist path."""
    if pose is None:return
    bank={'point':(.68,.018,.84,.886,.918),'thumb':(.02,.89,.93,.96,.96),
        'two':(.80,.04,.06,.923,.93),'fist':(.90,.957,.975,.976,.976),
        'loose':(.21,.31,.38,.435,.52),'bend':(.33,.14,.24,.33,.43),
        'pinch':(.74,.658,.28,.31,.39),'four':(.84,.05,.06,.08,.13),
        'three':(.803,.03,.06,.08,.918),'spread':(.0,.0,.0,.0,.0)}
    fingers=bank[pose][1:]+bank[pose][:1] if isinstance(pose,str) else pose
    f=np.broadcast_to(np.array(fingers,float),(actor.n,5))
    grip12.shaped_fingers(actor.r,sign,grip12.shape_at(sign,'shaft',.029,actor.t*0.),
                          np.clip(arr(active,actor.n),0.,1.),np.clip(f,0,1))


class Cue(Shot):
    def __init__(self,seconds,seed,tempo=1.,*,stance=.264,stagger=-.108,walk=0.,step=0.,seat=False,reverse=False,base=None):
        duration=seconds/tempo
        if step:
            t=clock(duration)
            base=sidestep(t,step,.176*t[-1],.714*t[-1],seed=seed)
        tr=None if not walk else dict(gait='walk' if walk<1.98 else 'run',speed=walk,arm=.88)
        super().__init__(duration,seed,stance,stagger,travel=tr,seat=seat,base=base)
        self.walking=bool(tr)
        self.travel=bool(tr or step)
        self.swing=band(self.u,.205,.784,.196)
        self.delay=.021 if self.travel else .011
        self.drift=self.a.root[0,1] if seat else .911

    def at(self,p,vertical=1.,delay=None):
        delta=follow(self.a.root,self.delay if delay is None else delay)
        delta[:,1]=(delta[:,1]-self.drift)*vertical
        return delta+mv(self.face,self.v(p))

    def tilt(self,dy=0.,x=0.,z=0.,pitch=0.,turn=0.,roll=0.,hips=.32):
        if self.walking:
            self.a.torso(pitch,turn,roll,head_retain=.58)
            self.a.root[:,1]-=arr(dy,self.n)*.06
        else:
            self.body(dy,x,z,pitch,turn,roll,hips)
        return self

    def path(self,*keys,lag=.029):
        return follow(_sequence(self.u,keys),lag)

    def look(self,p,amount=.88,lead=.094):
        return self.eyes(self.at(p),amount,lead=lead)

    def play(self,k,p,forward=EZ,normal=None,*,shape='bend',on=None,pole=None,solver='auto',delay=None,vertical=1.):
        weight=self.swing if on is None else on
        n=-k*EX if normal is None else normal
        center=self.at(p,vertical,delay)
        f=mv(self.face,self.v(forward))
        palm=mv(self.face,self.v(n))
        cue_pole=None if pole is None else mv(self.face,self.v(pole))
        hit=self.palm(k,center,f,palm,on=weight,pole=cue_pole,solver=solver)
        make_gesture(k,self.a,shape,weight)
        return hit

    def grip_tool(self,k,name,parts,p,orientation,axis=EY,normal=None,grip=(0.,0.,0.),mode='power',**options):
        n=-k*EX if normal is None else normal
        return self.tool(k,name,parts,self.at(p),self.face@orientation,axis,
                         mv(self.face,self.v(n)),grip,mode=mode,**options)

    def attention(self,point,at=.277,peak=.526,off=.823):
        self.look(point,.27+.65*band(self.u,at,off,.175))
        self.mark(Anticipate=at*.52,Gesture=at,Emphasis=peak,Release=off)
        return self.done()
