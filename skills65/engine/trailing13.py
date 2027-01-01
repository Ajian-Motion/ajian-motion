"""S10 | Carry the accepted 12.3 re-plant from regather13.support_step
into the general edge-observation controller. Pure runtime subset. Mirrored
tasks return their generated positions to the wall coordinate system first.
"""
from kin12 import *
from action12 import combine,mirror
from shelter7 import shelter,arms7,rocker,legs_from_anchors
from dataclasses import dataclass,asdict
from types import SimpleNamespace
@dataclass
class Support:
    gather:float=1.
    # Fraction of the sideward load followed by the pelvis after contact.
    turn:float=1.
    timing:float=1.
    def check(self):
        if not (.68<=self.gather<=1.23 and .48<=self.turn<=1.37 and .81<=self.timing<=1.18):
            raise ValueError('Support adjustment outside the calibrated range')
        return self

def support_step(a,b):
    # Solve on the already generated approach. Positive X is character right,
    # Z points through the wall. Use the turn signal of this particular run.
    c=a.c; t=c.t; n=c.hz; p=c.p
    assert p.look=='edge' and c.view.start==0 and p.speed>0.
    b.check()
    h=c.root
    j,k=[{key:val.copy() if isinstance(val,np.ndarray) else val for key,val in f.items()} for f in c.feet]
    assert j['j']==69 and k['j']==83
    # Determine footfall times from the hip excursion. This accommodates
    # the event model's non-uniform release and a variable interval of rest.
    u=(t-c.watch)/(c.out-c.watch);v=(t-c.hide)/(c.done-c.hide)
    def crossing(progress,field,floor):
        q=np.where((progress>.0)&(progress<1.)&(field>floor))[0]
        if not len(q):raise ValueError('No load capture')
        return float(progress[q[0]])
    f=.748+.252*b.timing
    w=c.out-c.watch
    centre=c.watch+np.clip(crossing(u,c.hips,.62)+.088,.431,.635)*w
    recover=c.hide+np.clip(crossing(v,1.-c.hips,.238)-.001,.209,.415)*w
    span=np.clip(.421*w,.281,.389)*f
    off=centre-.51*span; down=centre+.49*span
    back=recover-.523*span; home=recover+.477*span
    A=lin(t,off,down);B=lin(t,back,home)
    step=smoother(A);ret=smoother(B)
    # Heel peels, toes push off, the foot passes low, then the toes meet
    # the floor before the heel. Keep a shorter resting stance on withdrawal.
    contact0=smoother(t,off-.147,off+.042)
    contact1=smoother(t,down-.131,down+.123)
    contact2=smoother(t,back-.134,back+.018)
    contact3=smoother(t,home-.109,home+.128)
    b0=np.sin(np.pi*A)**2;b1=np.sin(np.pi*B)**2
    hold=step-.725*ret
    gap=j['base'][-1]-k['base'][-1]
    stride=np.clip(.345*gap[0]+.035,.146,.241)*b.gather
    depth=np.clip(.196*gap[2],.045,.093)*b.gather
    delta=np.array([stride,0.,depth])
    ground=k['base']+hold[:,None]*delta
    ground+=V(.006*b0-.003*b1,.033*b0+.026*b1,-.017*b0-.011*b1)
    # Rotate toward the new facing only while the sole is light.
    orient=(np.clip(k['yaw'][-1]-j['yaw'][-1],.158,.755)*.489+.031)*b.turn
    k['yaw']=k['yaw']-orient*hold
    k['pole']=k['pole']-orient*(.82*hold+.18*(smoother(t,off-.084,down-.047)-.725*smoother(t,back-.033,home-.066)))+.079*b0+.058*b1
    k['p']=mix(k['p'],.465,contact0)
    k['p']=mix(k['p'],.321+.014*c.sway[:,4],contact1)
    k['p']=mix(k['p'],.428,contact2)
    k['p']=mix(k['p'],.247,contact3)
    k['toe']=mix(k['toe'],.187*k['p'],contact0)
    k['toe']+=.022*b0+.042*b1
    y,z=rocker(k['p'],k['toe'])
    k['ank']=ground+V(z*np.sin(k['yaw']),y,z*np.cos(k['yaw']))
    k['base']=ground
    # The leading hip carries the foot change. Shift it before lifting
    # the rear toes and release it after the new contact, with no hard stop.
    def pulse(centre,width):return np.exp(-np.square((t-centre)/width))
    env=smoother(t,off-.319,off-.101)
    take=pulse(off+.031,.181)*env
    send=pulse(back+.052,.174)*env
    land=pulse(down+.058,.111)*env
    settle=pulse(home+.061,.119)*env
    bias=smoother(t,off-.157,down-.023)-.78*smoother(t,back-.083,home+.076)
    # Shift through the hips, not the planted front shoe. Use a distinct
    # yaw for the pelvis, the chest and the leg's bend plane.
    h+=V(.019*take+.013*send-.012*land-.010*settle-.022*bias,
         .008*take-.014*land+.006*send-.013*settle+.034*bias,
         .019*take+.017*send-.005*land-.007*settle-.003*bias)
    h[:,1]+=(.007*smoother(t,down-.05,down+.28)*(1.-smoother(t,back-.13,back+.23)))
    turn=(-.225*bias+.016*land+.026*settle)*b.turn
    lean=.024*take+.024*send-.017*land-.009*settle
    j['pole']=j['pole']+.193*turn
    c.r[1]=ry(turn)@xyz(.0,0.,-lean)@c.r[1]
    for i,alpha in ((2,.49),(3,.22),(4,.08),(6,.12),(32,.12)):
        c.r[i]=ry(alpha*turn)@xyz(.0,0.,-alpha*lean)@c.r[i]
    # Avoid touching any part of the run-in. Solve both legs from the same
    # pelvis and use the original wall contact solver for the support hand.
    pre=h.copy()
    legs_from_anchors(h,c.r,[j,k],n,min_angle=.163,soft=.072)
    h[t<off-.292]=pre[t<off-.292]
    arms7(c)
    adapted=fixq(from_world(h,c.r))
    begin=int(round((off-.298)*n)); dur=int(round(.088*n))
    pos=len(a.x)-len(t)
    assert abs(pos/n-a.delta)<1e-7 and begin>0 and t[begin]>c.at
    before=a.x[pos:].copy()
    # The two legs have identical contact before this instant. Blend only
    # sub-pixel numerical differences at the entry of the local solve.
    wind=smoother(np.arange(len(t)),begin,begin+dur)
    window=slice(pos+begin,len(a.x))
    roots=combine(before[:,:3],adapted[:,:3],wind)
    rotations=blend(mat(before[:,3:].reshape(-1,51,4)),mat(adapted[:,3:].reshape(-1,51,4)),wind[:,None])
    localised=fixq(np.column_stack((roots,quat(rotations).reshape(len(t),-1))))
    a.x[window]=localised[begin:]
    # Sign-continuity without re-normalising the earlier steps.
    a.x[window]=fixq(a.x[window].copy())
    q=a.x[:,3:].reshape(-1,51,4)
    q[pos+begin:]*=np.where(dot(q[pos+begin-1],q[pos+begin])<0,-1.,1.)[None,:,None]
    a.support=asdict(b)
    a.support_marks=[['右脚离地',off+a.delta],['右脚跟进',down+a.delta],['撤步',back+a.delta],['重新承重',home+a.delta]]
    a.events=sorted(a.events+a.support_marks,key=lambda x:x[1])
    a.step_delta=delta
    return a
def approach_edge(q):
    x,c=shelter(q,True)
    if q.look!='edge':return x,c
    y=mirror(x)if q.left else x
    v=SimpleNamespace(x=y,c=c,delta=0.,events=c.events)
    u=support_step(v,Support())
    r=mirror(u.x)if q.left else u.x
    c.events=[[k.replace('右脚','左脚')if q.left else k,ts]for k,ts in u.events]
    c.follow=u.step_delta
    return r,c
