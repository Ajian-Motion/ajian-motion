"""Reproduce the five original specialist controls using the shared swimmer."""
from swimmer import *
from tide import Request
import tide, rhythm
from geometry import water

def detailed(request,phase,seed=4923,variation=.62,interval=3,lead=1):
    y=request.at(phase)
    if request.mirror:y=tide.reflection(y)
    settings,beats,h,v=request.settings()
    bias=tide.ease((.605+.11*np.asarray(request.pace)-.24)/.42) if request.breath is None else tide.ease((np.asarray(request.breath)-.24)/.42)
    y=rhythm.animate_detail(request.kind,y,phase,h,seed,variation,interval,lead,bias)
    return tide.reflection(y) if request.mirror else y

def generate(request:Request,seconds:float,phase=.0,origin=(0.,0.),water=SEA,depth=None,heading=0.,seed=4923,variation=.62,interval=3,lead=1):
    """Return 60 Hz local-quaternion animation, tracked trajectory and phase.
    pace and turn may be arrays sampled at 60 Hz over the requested duration.
    """
    if not np.isfinite(seconds) or seconds<.15 or seconds>240:raise ValueError('0.15–240 seconds')
    n=round(seconds*HZ)+1;t=np.arange(n)/HZ
    feat,beats,freq,vel=request.settings()
    h=series(freq,n);v=series(vel,n);yaw_rate=series(request.turn,n)
    phase=phase+integrate(h)
    angle=(heading+integrate(yaw_rate))*RAD
    Q=ry(angle)
    path=integrate(mv(Q,EZ)*v[:,None])
    path[:,0]+=origin[0];path[:,2]+=origin[1]
    path[:,1]=water-(sink(request.kind,series(request.pace,n)) if depth is None else series(depth,n))
    dirs=detailed(request,phase,seed,variation,interval,lead)
    x=animate(dirs,path,Q)
    return Swim(x,t,phase,path,Q,dirs,water)

def cases():
    # Interactions are authored as cadence and steering. The trained fields
    # decide the relative timing of arms, legs, spine and head.
    return [
     (Request('crawl',pace=.53,rate=.646,speed=1.66,beats=3),6.4,.02,'自由泳 · 交替换气',
       '每轮完整划臂包含三轮交替打腿。每三次单臂回臂安排一次转脸，左右交替。',69.,17.,.791),
     (Request('breast',pace=.48,rate=.71,speed=1.24),5.7,.015,'水面蛙泳 · 收腿蹬夹',
       '游戏式抬头游进。观察收臂、收腿、前伸和蹬夹的先后。',61.,26.,.791),
     (Request('tread',pace=.31,rate=.737,speed=0.),5.4,.10,'原地踩水 · 维持浮姿',
       '双手横向拨水，腿向外蹬开，观察肩线、浮沉和左右差异。',26.,11.,.878),
     (Request('submerge',pace=.42,rate=.637,speed=1.24),6.,.023,'潜泳 · 水下长划',
       '全程在水面下，两臂后拉再前送，连续收腿与蹬伸。',72.,27.,.794),
     (Request('side',pace=.728,rate=.832,speed=1.375,beats=1),5.4,.055,'侧身游 · 单臂划行',
       '身体偏向一侧，单臂主划，另一臂贴近身体，腿以错位动作维持平衡。',21.,24.,.776)]

def cue(kind,phase,duration):
    if kind=='crawl':
        p=[(.616,'第一次转脸'),(1.14,'低头划水'),(2.13,'另一侧转脸'),(3.62,'再次转脸')]
    elif kind=='breast':
        p=[(.12,'向外划水'),(.46,'后收'),(.678,'收腿'),(1.02,'前送'),(1.21,'蹬夹')]
    elif kind=='tread':
        p=[(.432,'手向内收'),(.831,'向外蹬水'),(1.17,'拨水'),(2.45,'再收腿')]
    elif kind=='submerge':
        p=[(.14,'向外分手'),(.45,'长划至身侧'),(.686,'回收'),(1.151,'向前伸展')]
    else:
        p=[(.22,'侧身'),(.505,'划臂'),(.827,'回臂'),(1.06,'下一轮')]
    return [(lab,float(np.interp(v,phase,np.linspace(0,duration,len(phase)))))for v,lab in p if v<phase[-1]]

def take(index):
    r,sec,phase,name,note,az,el,z=cases()[index-1]
    s=generate(r,sec,phase=phase,seed=1572+43*index,variation=.732 if r.kind=='tread' else .54)
    events=cue(r.kind,s.phase,s.time[-1])
    return s,name,note,az,el,z,events

def make_swim(task,options):
    key=task.removeprefix('stroke.')
    if key not in tide.KINDS or options:
        raise ValueError('Expected an original single stroke')
    index=next(i for i,(req,*_) in enumerate(cases(),1) if req.kind==key)
    sw,_,_,_,_,_,events=take(index)
    return dict(duration=float(sw.time[-1]),poses=sw.x.round(6).tolist(),
                props=water(sw),events=events)
