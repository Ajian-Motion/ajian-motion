"""RakeEase17, the archived work-cycle revision from the 60 Hz yard study."""
import numpy as np
from kin12 import V, EY, PI, fk, from_world, fixq, unit, mix, smooth, smoother
from course12 import course, Course
from objects12 import box, DEEP
from implement_scene12 import yardroom
from route_mix13 import crossfade
from yard12 import Yardwork, plan, implement, posture, balance, build_spine, both_hands

H=60


def _chore():
    flow=True
    cfg={'kind': 'rake',
         'cycles': 3,
         'front': 'left',
         'turn': -19,
         'move': 0.156,
         'change': 2,
         'range': 1.0,
         'tempo': 0.951,
         'width': 0.0,
         'stagger': 0.0,
         'spacing': 0.0,
         'handle': 0.0,
         'fan': 9.0,
         'life': 0.947,
         'mode': 'trained',
         'seed': 145207,
         'hz': 60}
    walk=Course(levels=((1.21,1.42),(0.,.44)),seed=9426,left_lead=True,hz=H)
    x=course(walk)
    feet,_=fk(x)
    p=Yardwork(**cfg);a=plan(p.closed());implement(a);posture(a)
    x[:,:3]+=a.feet[1]['ank'][0]-feet[85][-1]
    feet,_=fk(x)
    if flow:
        # Leave the working cycle on the final pull instead of waiting in the rest pose.
        crop=int(round((a.at[-1]+.058)*H))+1
        a.t=a.t[:crop]
    hold=round(1.98*H);end=round(1.79*H)
    n=len(a.t);h=a.hz;N=n+hold+end
    times=np.arange(N)/h
    idx=np.clip(np.arange(N)-hold,0,n-1)
    # Outside the work interval, the same leg and arm solve follows the
    # grounded tool. The head and both grip targets stay on a rigid shaft.
    full_n=len(a.h)
    for key,arr in vars(a).copy().items():
        if isinstance(arr,np.ndarray)and arr.shape and arr.shape[0]==full_n:setattr(a,key,arr[idx].copy())
    a.t=times
    for group in [*a.feet,*a.requests.values()]:
        for k,v in group.copy().items():
            if isinstance(v,np.ndarray)and v.shape and v.shape[0]==full_n:group[k]=v[idx].copy()
    w=times-hold/h;after=w-(n-1)/h
    foot=smoother(w,-1.72,-1.198)
    a.feet[0]['ank']=mix(feet[71][-1],a.feet[0]['ank'],foot[:,None])+(.071*4.*foot*(1.-foot))[:,None]*EY
    target=V(.282,.062,.526)
    axis=unit(V(.065,1.,-.178))
    to_work=smoother(w,-.769,.01)
    to_rest=smoother(after,-.01,.847)
    free=to_work-to_rest
    a.base=mix(target,a.base,free[:,None])
    a.base+=.087*np.sin(free*PI)[:,None]*EY
    a.axis=unit(mix(axis,a.axis,free[:,None]))
    a.grip=a.base+(a.handle-a.spacing)*a.axis
    a.top=a.base+a.handle*a.axis
    a.face=a.face*free
    for sign,c in a.requests.items():
        upper=sign==1
        c.update(center=a.top if upper else a.grip,axis=a.axis)
        wt=(smoother(w,-1.60,-.956)-smoother(after,.894,1.61) if upper else
            smoother(w,-1.303,-.788)-smoother(after,.446,1.128))
        c['hold']=wt;c['grip']=smoother(w,-1.04 if upper else -.909,-.81)-smoother(after,.873 if upper else .471,1.018 if upper else .61)
    engaged=smoother(w,-1.774,-.866)-smoother(after,.93,1.706)
    reach=engaged-free
    foot_root=smoother(w,-1.865,-1.028)
    ready=mix(x[-1,:3],V(.052,.863,.012),foot_root[:,None])
    ready=mix(ready,V(.028,.872,.086),smoother(after,.01,.709)[:,None])
    ready-=.043*(4.*foot*(1.-foot))[:,None]*EY
    a.nominal=mix(ready,a.nominal,free[:,None])
    a.nominal+=V(.009*reach,-.023*reach,.043*reach)
    a.pitch=a.pitch*free+.021*(1.-free)+.244*reach
    a.hipPitch=a.hipPitch*free+.085*reach
    a.turn=a.turn*free+.169*reach
    a.twist=a.twist*free+.54*reach
    a.side=a.side*free-.064*reach
    a.roll=a.roll*free+.044*reach
    a.rollHip*=free
    a.target=mix(a.top,a.target,free[:,None])
    a.target=mix(a.target,V(.0,1.11,2.93),smoother(after,1.12,1.78)[:,None])
    if flow:
        # Look toward the panel as the tool finishes its last pull. Avoid
        # pointing at the top grip when it passes close to the face.
        goal=V(.373,.918,.59)
        a.target=mix(a.target,goal,(smoother(after,-.75,.63)*(1.-smoother(after,1.04,1.68)))[:,None])
        a.target=smooth(a.target,.105*h)
    a.chest*=free
    balance(a)
    # Once the tool is parked the released hand cannot pull the pelvis towards it.
    carry=smoother(w,-1.655,-.951)*(1.-smoother(after,.948,1.60))
    a.nominal=mix(x[-1,:3],a.nominal,smoother(w,-1.822,-1.186)[:,None])
    upright=np.mean([f['ank'][-1] for f in a.feet],axis=0)*V(1,0,1)+V(.009,.893,.016)
    off=smoother(after,.953,1.72)
    a.nominal=mix(a.nominal,upright,off[:,None])
    a.correction*=carry[:,None];a.twistAdj*=carry;a.bendAdj*=carry
    a.turn+=off*.114
    build_spine(a,True)
    both_hands(a)
    a.scene=yardroom(a)
    # Solid vertical support. Top of the handle rests against the panel.
    wallx=target[0]+(a.handle+.064)*axis[0]+.016
    for y in (.204,.629,1.05):
        a.scene['blocks'].append(box([wallx+.034,y,.24],[.068,.414,.638],[.65,.766,.713]))
    a.scene['blocks'].append(box([wallx+.035,1.277,.24],[.09,.04,.657],DEEP))
    a.scene['blocks'].append(box([.0,-.021,1.17],[1.55,.045,1.437],[.672,.545,.392]))
    for ii in range(10):
        a.scene['blocks'].append(box([-.703+.155*ii,.004,1.17],[.028,.004,1.426],[.582,.462,.317]))
    a.scene['blocks'].append(box([.0,-.032,-1.966],[5.676,.06,3.598],[.853,.855,.795]))
    act=fixq(from_world(a.root,a.r))
    # Blend only the two compatible standing intervals. First foot step is
    # outside the blend, so the change to a split stance is visible.
    overlap=26
    u=np.arange(overlap)
    d=crossfade(x[-overlap:],act[:overlap],(u-12.5)/H,short=True)
    body=fixq(np.vstack([x[:-overlap],d,act[overlap:]]))
    add=len(x)-overlap
    for o in a.scene['objects']:o['frames']=[o['frames'][0]]*add+o['frames']
    start=(add+hold)/h
    last=start+(n-1)/h
    ev=[['走近工具',.4],['左脚上步',start-1.72],['握住耙柄',start-.84],['提耙',start-.586],
        ['第一次回拉',start+a.at[2]],['第二次回拉',start+a.at[4]],['换好站位',start+a.step_at[-1]],['再拉一次',start+a.at[6]],['把耙子靠回墙边',last+.847],['松开右手',last+1.021]]
    a.scene['name']='田边取耙与归置'
    return body,a,[[name,round(float(t),4)] for name,t in ev]


def make_yard(task,options):
    from assembly import Stage
    from control import Actor
    if task!='rake_ease' or options:
        raise ValueError('Expected the archived rake sequence without overrides')
    body,a,events=_chore()
    st=Stage(a.scene['name'],Actor(body),scene=a.scene)
    st.labels(*events)
    return st
