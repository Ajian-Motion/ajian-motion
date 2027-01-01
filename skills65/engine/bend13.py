"""One new bend specified by motion intent. No animation file here."""
from dataclasses import dataclass,asdict,replace
from kin12 import *
from phase12 import Walk,Timeline
from body12 import solve,render

@dataclass
class Bend:
    enter:float=1.24
    exit:float=1.53
    apex:float=1.17
    turn:float=81.
    width:float=1.36
    before:float=1.446
    after:float=1.712
    start:float=.0
    clock:float=.0
    tempo:float=1.0
    arm:float=1.0
    life:float=.92
    seed:int=31491
    hz:int=60
    def checked(self):
        if not (all(.57<=z<=5.52 for z in (self.enter,self.exit,self.apex)) and 9.<=abs(self.turn)<=148. and
                .593<=self.width<=3.68 and .78<=self.before<=8 and .78<=self.after<=8 and abs(self.start)<=360. and
                .886<=self.tempo<=1.166 and .56<=self.arm<=1.4 and 0.<=self.life<=1.44 and 30<=self.hz<=100):
            raise ValueError('Unsupported corner request')
        return self
    @property
    def centre(self):return self.before+.5*self.width
    @property
    def length(self):return self.before+self.width+self.after
def command(q):
    q.checked()
    # Control the shape in time. Hips, eyes, toe angles and contact
    # are outputs of the current walk/run model.
    t=q.centre;w=q.width
    h=q.start;g=q.turn
    turns=((t-.5*w,h),(t-.31*w,h+.106*g),(t,h+g*.5),(t+.31*w,h+.894*g),(t+.5*w,h+g))
    before=t-.70*w;after=t+.65*w
    velocities=((before,q.enter),(t-.048*w,q.apex),(after,q.exit))
    burst=()
    if max(q.enter,q.apex,q.exit)>3.76:
        burst=tuple((a,float(np.interp(b,[2.81,3.74,4.69,5.32],[.0,.096,.84,1.])))for a,b in velocities)
    return Walk(seconds=q.length,gait='mix',hz=q.hz,angles=turns,speeds=velocities,
        version='D_multi',seed=q.seed,heading=h,speed=q.enter,burst=burst,phase=q.clock,arm=q.arm,
        life=q.life,tempo=q.tempo)
def baseline(args=None,debug=False):
    q=Bend(**args) if isinstance(args,dict)else args or Bend()
    y,a=solve(command(q),True)
    a.bend=q
    return (y,a)if debug else y
