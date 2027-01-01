"""Independent staircase action with two small recovery steps on the
lower landing. Straight flight, optional left or right leading foot.
"""
from lane_parts13 import record
from compact_recovery12 import CompactRecovery,Stairs,fast_frame
from dataclasses import dataclass
from blocks12 import box
import numpy as np
@dataclass
class Treads:
    count:int=8
    rise:float=.153
    tread:float=.31
    skip:int=1
    speed:float=3.763
    exit_speed:float=3.62
    short:int=2
    beat:float=.0
    left:bool=False
    before:int=9
    after:int=10
    seed:int=32823
    hz:int=60
    def check(self):
        if not 2.435<=self.speed<=5.184 or not 2.407<=self.exit_speed<=4.78:
            raise ValueError('use a supported entry and exit speed on a stair flight')
        if self.count!=int(self.count) or not 4<=self.count<=27 or self.skip not in (1,2) or self.count%self.skip:
            raise ValueError('the number of rises must be divisible by the stair stride')
        if not .123<=abs(self.rise)<=.183 or not .285<=self.tread<=.34 or self.short not in (2,3):
            raise ValueError('stair dimensions or recovery step count outside domain')
        if self.before!=int(self.before) or self.after!=int(self.after) or not 6<=self.before<=16 or not 8<=self.after<=16:
            raise ValueError('reserve complete steps on both landings')
        if self.rise<0 and self.skip!=1:raise ValueError('take adjacent treads on the way down')
        if self.beat and not .204<=self.beat<=.331:raise ValueError('invalid stair period')
        if not 30<=self.hz<=120:raise ValueError('invalid sampling rate')
        return self

def treads(i,q):
    q.check()
    up=q.rise>.0
    period=q.beat or (.254 if up and q.skip>1 else .238 if up else .221)
    spec=Stairs(count=int(q.count),rise=q.rise,tread=q.tread,skip=q.skip,period=max(.224,period),
             tempo=max(.224,period)/period,speed=2.876 if up else 2.643,before=int(q.before),after=int(q.after),
             left_lead=q.left,gait='run',assertive=.932,effort=.732 if up else .561,seed=q.seed,hz=q.hz)
    cmd=CompactRecovery(small_steps=q.short,approach=q.speed,runout=q.exit_speed,
               period=period if up else .254,descend=.222 if up else period,
               before=q.before,after=q.after,hz=q.hz,seed=q.seed)
    x,a=fast_frame(spec,q.exit_speed if up else q.speed,1.,1.,cmd)
    sc=a.schedule
    at=lambda r:float(sc['times'][np.flatnonzero(sc['k']==r)[0]])
    n=sc['n']
    a.scene=dict(tread=q.tread,count=int(q.count),blocks=[],z=a.surface.steps.tolist())
    notes=[['最后平地支撑',at(0)],['迈上首阶' if up else'收步下阶',at(1)],
           ['登上平台' if up else'踏上平地',at(n)]]
    if not up:
        notes.extend([['第一个短步',at(n+1)],['恢复步幅',at(n+q.short)]])
    notes.append(['重新加速',at(n+(2 if up else q.short+1))])
    # This native clock is already stored with physical foot sign.
    phase=a.phi[a.window]
    return record(i,'Treads',x,q,a,at(0),at(n),notes,.0,.0,q.count*q.rise,
                  phase,phase,q.left,(.736,.822 if up else .892+.094*q.short))

def geometry(r,width):
    q=r.actor.params
    out=[];area=width
    bottom=min(.0,q.rise*q.count)-.715
    dz=q.tread
    for i in range(int(q.count)-1):
        y=(i+1)*q.rise
        z=(i+.5)*dz
        face=z+(-1. if q.rise>0 else 1.)*(dz*.5-.037)
        out.append(box([.0,(y+bottom)*.5-.03,z],[area-.019,y-bottom-.061,dz-.0004],[.555,.679,.646]))
        out.append(box([.0,y-.031,z],[area,.062,dz],[.866,.866,.796]if i%2 else[.834,.849,.775]))
        out.append(box([.0,y+.00095,face],[area-.012,.002,.026],[.744,.616,.456]))
    return .0,(q.count-1)*q.tread,out,'flights'
