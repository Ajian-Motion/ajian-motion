"""Upper body accompaniment while holding a two-hand tray. Inputs are
pelvis and lower-body measurements from an existing locomotion generator.
No authored clip, source torso or future hand trajectory is an input.
"""
from pathlib import Path
from functools import lru_cache
from types import SimpleNamespace as Record
import numpy as np
from am import HZ,RAD,LEG,angle,length,unit,flat,mv,ry,cross,dot,align,tr,EX,EY,EZ,smooth,fk,wrap
from scipy.ndimage import gaussian_filter1d as gf
NAMES=['cx','cy','cz','steer','bank','lean','leanSide','yaw','shoulder','neck','head','nod',
       'elbow','asym','armLx','armLy','armLz','armRx','armRy','armRz','leadL','leadR']
def roll(x,d):return gf(x,d*HZ,axis=0,mode='nearest')
def delta(x,d):return np.gradient(roll(x,d),axis=0)*HZ
def normalized(x):
    x=np.unwrap(x)
    return x-2*np.pi*np.round(np.median(x)/(2*np.pi))
def low(x,p=None,r=None):
    if p is None:p,r=fk(x)
    coords=p[1]
    heading=np.unwrap(np.arctan2(r[1][:,0,2],r[1][:,2,2]))
    base=roll(heading,.203)
    B=ry(base)
    project=lambda a:mv(tr(B),a)
    speed=project(delta(coords,.156))
    a=project(delta(delta(coords,.169),.058))
    fast=project(coords-roll(coords,.125))
    vertical=coords[:,1]-roll(coords[:,1],.254)
    med=project(coords-roll(coords,.263))
    dv=project(delta(coords,.062))-speed
    dp=project(delta(delta(coords,.069),.045))
    dtheta=delta(base,.127)
    omega=delta(heading,.068)-dtheta
    alpha=delta(dtheta,.129)
    phi=heading-base
    heel=project(p[71]-p[85])
    knee=project(p[70]-p[84])
    linkL=angle(p[70]-p[69],p[71]-p[70])
    linkR=angle(p[84]-p[83],p[85]-p[84])
    leg=np.column_stack([linkL+linkR,linkR-linkL])
    dfoot=delta(heel,.051)
    dr=delta(fast,.051)
    def hf(d):return d- roll(d,.224)
    rate=length(speed[:,[0,2]])
    foot=np.column_stack([heel[:,2],heel[:,1],knee[:,2],dfoot[:,2],leg[:,1],hf(leg[:,0])])
    loose=np.column_stack([np.abs(heel[:,2]),heel[:,2]*heel[:,1],np.abs(dfoot[:,2])])
    info=np.column_stack([speed[:,0],speed[:,2],rate,np.sin(phi),dtheta,alpha,a[:,0],a[:,2],speed[:,1]])
    body=np.column_stack([fast,dr,phi,omega,vertical])
    recent=np.column_stack([med,dv,dp,delta(phi,.039)])
    return Record(base=base,B=B,theta=heading,dt=dtheta,ax=a,speed=rate,velocity=speed,project=project,fast=fast,coords=coords,
           groups=[info,body,foot,loose,recent])
def raw(c,shape,detail=.114):
    keep={0:[],1:[0],2:[1],3:[2],4:[0,1],5:[0,2],6:[1,2],7:[0,1,2],8:[0,1,2,3],9:[0,1,2,3,4],10:[0,1,4],11:[1,2,3,4]}
    raw=np.column_stack([c.groups[i]for i in keep[int(shape)]]) if shape else np.zeros((len(c.theta),1))
    if detail:
        drift=raw-roll(raw,detail*1.65)
        # A short past/future window is available to the offline generator.
        rate=delta(raw,detail)
        raw=np.column_stack([raw,rate*detail,drift])
    return raw
def centered(x):
    return x-np.mean(x,axis=0,keepdims=True)
def predict(x,model='upper'):
    m=params(model)if isinstance(model,str)else model
    cfg=centered(raw(x,int(m['shape']),float(m['lag'])))
    a=((cfg-m['mu'])/m['std']).clip(-3.375,3.375)
    if 'layers' in m:
        for i in range(int(m['layers'])):
            a=a@m['w'+str(i)]+m['b'+str(i)]
            if i+1<int(m['layers']):a=np.tanh(a)
        val=a*m['scale']+m['bias']
    else:val=a@m['matrix']+m['bias']
    val=roll(val,float(m['smooth']))if float(m['smooth'])>.0 else val
    return centered(val)
@lru_cache(14)
def params(name):
    if name not in ('basic','upper','net','wide','quiet','steady','active','marker','wrist','roll','hold','lift','choreo','overshoot','ref'):raise ValueError('tray profile')
    with np.load(Path(__file__).parent/'weights'/('tray_'+name+'.npz'),allow_pickle=False)as d:return dict(d)
