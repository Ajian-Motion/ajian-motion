"""Independent local stance estimator. Inference stores aggregated tree leaves, no clips."""
import numpy as np
def feats(X):
 x=np.atleast_2d(np.asarray(X,float))
 if x.shape[1]!=8 or not np.isfinite(x).all():raise ValueError('expected target and initial stance')
 a,b,c,p,q,u,v,w=x.T
 return np.column_stack([x,a-p,c-q,a+p,c+q,b-w,a-u,c-v,np.hypot(a-u,c-v),np.hypot(a-p,c-q),np.hypot(a+p,c+q),
        np.maximum(.9-b,0),np.hypot(np.hypot(a-u,c-v),b-w),np.arctan2(a-u,.035+np.maximum(c-v,.0))])
def estimate22(X,model):
 x=feats(X)
 tables=model['split'];pred=model['leaves']
 tree=np.arange(len(tables))[:,None]
 pos=np.zeros((len(tables),len(x)),int)
 k=np.arange(len(x))[None,:]
 for _ in range(int(model['levels'].item())):
  node=tables[tree,pos];f=node[:,:,0].astype(int)
  pos=np.where(f<0,pos,2*pos+1+(x[k,np.maximum(f,0)]>node[:,:,1]).astype(int))
 z=pred[tree,pos].mean(0)
 e=z[:,:9].copy()
 for j,start in enumerate([0,2]):
  p=z[:,9+j];dist=z[:,11+j*2:13+j*2]
  mask=p<.5
  e[mask,start:start+2]=(e[mask,start:start+2]-dist[mask])/np.maximum(1-p[mask,None],1e-8)
  e[~mask,start:start+2]=dist[~mask]/np.maximum(p[~mask,None],1e-8)
 return e,z[:,9:11]

from kin12 import *
from action12 import combine_rot
from support_load13 import settle,bias
from types import SimpleNamespace
def choose_slot(a,idx,foot,other,goal,s,heading,width,load):
    # Query the same estimator for starting and destination stances, after
    # reflecting the dominant side and rotating into the current path frame.
    C=.5*(foot+other); R=ry(heading)
    pos=R.T@(goal-C); near=R.T@(foot-C); signed=s*pos[0]
    hip=R.T@(a.base[1][idx]-C)
    query=np.array([signed+.015,goal[1]+.051,pos[2]-.014,s*near[0],near[2],s*hip[0],hip[2],hip[1]+.077])
    y,v=estimate22(query,a.stance_net)
    y=y[0];moveProb=v[0,0]
    # Cost for the set of feasible plant locations. Zero is always considered.
    sx,sz=np.meshgrid(np.arange(-.02,.167,.01),np.arange(-.04,.257,.01))
    step=np.column_stack([sx.ravel(),sz.ravel()])
    r=length(step);start=np.array([s*near[0],near[2]])
    feet=start[None]+step
    dist=signed-feet[:,0]
    rest=pos[2]-feet[:,1]
    reach=np.array([signed-.30,pos[2]-.12])
    # Ask the predictor primarily for step length. Heading comes from the
    # object, so a forward reach in training can also serve a side lift.
    unitdir=unit(np.maximum(.0,reach)+[.028,.008])
    aim=unitdir*min(.235,length(y[:2]))
    lateral=.189-.030*load
    forward=.106-.028*load
    cost=1.4*(dist-lateral)**2+1.15*(rest-forward)**2
    cost+=.48*length(step-aim)**2+.12*r**2
    cost+=np.where(r>.01,.0068*(1-moveProb)+.0021*(1-load),.003*moveProb)
    cost+=60*np.maximum(.0,width+.046+.156*np.sin(station_yaw(pos,s))-dist)**2
    cost+=(12+16*load)*np.maximum(.0,(signed-.33)*.77+.093+.062*load-feet[:,0])**2
    cost+=13*np.maximum(.0,(pos[2]-.18)*.68+.015*load-feet[:,1])**2
    cost+=6*np.maximum(.0,np.hypot(feet[:,0]+start[0],feet[:,1]+start[1])-.39)**2
    cost[(r>.001)&(r<.042)]=np.inf
    cost[r>.254]=np.inf
    choice=int(np.argmin(cost))
    dx,dz=step[choice] if r[choice]>.01 else (0.,0.)
    diff=R@V(s*dx,0.,dz)
    return SimpleNamespace(step=diff,angle=s*station_yaw(pos,s),centre=C,goal=pos,modeled=y,prob=moveProb,
        spread=length(flat(foot+diff-other)),distance=length(flat(goal-foot-diff)))
def station_yaw(pos,s):
    return np.clip(.177*np.arctan2(s*pos[0],max(.081,pos[2])),.10,.246)
def support_steps(a,hand,events,targets,radius,load):
    # Move the near foot while the outside foot is still on the floor.
    # On arrival use the last available swing; no slide across a planted phase.
    t=a.t;hz=a.hz;s=hand
    inside=a.feet[int(s>0)];other=a.feet[int(s<0)]
    anchor=inside['ank'];lift=anchor[:,1]-.077
    mid=np.where(lift>.013)[0]
    if not len(mid):raise ValueError('station needs a stride')
    first,last=mid[0],mid[-1]
    beg=min(t[first]+.085,t[first]+.4*(t[last]-t[first]))
    tail=t[last]-.107
    approach=events[0]
    dt=approach
    stepStart=max(.045,dt-.977);stepEnd=stepStart+.38+.05*load
    select=[]
    for idx,at in enumerate((0,-1)):
        slot=choose_slot(a,at,anchor[at],other['ank'][at],targets[idx],s,a.h[at],radius,load)
        select.append(slot)
        if idx==0:
            if not np.any(slot.step):continue
            land=smoother(t,stepStart,stepEnd)
            w=land*smoother(t,beg+.138,beg-.098)
            landing=4*land*(1.-land)*np.clip(length(slot.step)/.082,0.,1.)
            anchor[:,1]+=(.033+.010*load)*landing
            inside['p']+=.067*landing
        else:w=smoother(t,tail-.215,tail+.108)
        anchor+=slot.step*w[:,None]
        inside['yaw']+=w*(slot.angle-(inside['yaw'][at]-a.h[at]))
        inside['pole']+=w*(slot.angle-inside['pole'][at])
    a.support=select
    return select
def plan_case(a,hand,events,targets,load,radius):
    # Follow target bearing through the hips first, allow the ribcage
    # to finish the reach. Keep the free shoulder mobile and the spine coupled.
    s=hand;t=a.t;hz=a.hz;e=load
    slots=support_steps(a,s,events,targets,radius,e)
    g,m=bias(a,s,e)
    a.hinge=np.zeros_like(t)
    for i,(event,pos,slot)in enumerate(zip(events,targets,slots)):
        u=(t-event)*(1 if i==0 else -1)
        facing=a.h[0 if i==0 else -1]
        F=ry(facing)
        orient=np.arctan2(abs(slot.goal[0]),max(.071,slot.goal[2]))
        yaw=np.clip(.491*orient,.331,.706)
        ht=pos[1]
        reach=np.clip((.413-ht)*1.4,-.115,.115)
        b=slot.modeled
        # Regularise measured hip drop and knee response by the available
        # arm reach. The load ratio is supplied independently of this fit.
        bendHint=np.clip((b[7]+b[8])*.5-47.,-24.,31.)
        extra=np.clip(.42*(b[6]-.064)+.00063*bendHint,-.028,.037)
        pelvisY=.859-.085*e-.32*(.413-ht)-extra
        reach-=extra*2.52
        reach-=.030*e
        roll=np.clip(.333+.036*e+.0034*(b[7]-b[8]),.286,.41)
        peak=smoother(u,-.923,-.028)*smoother(u,.817+.085*e,.023)
        bend=smoother(u,-.795,-.021)*smoother(u,.832+.118*e,.045)
        aim=smoother(u,-.979,-.093)*smoother(u,.922+.063*e,.042)
        keep=smoother(u,-1.145,-.832)*smoother(u,1.12,.734)
        # Hip hinge with a small amount of lateral displacement. Let the
        # pelvis move backwards so the torso and payload have room.
        lateral=.76*(abs(slot.goal[0])-.334)+.012*e+np.clip(.16*(b[4]-.035),-.012,.012)
        back=-.025-.007*e+.58*(slot.goal[2]-.176)+np.clip(.131*(b[5]+.088),-.018,.018)
        root=slot.centre+F@V(s*lateral,0.,back)
        origin=a.base[1]
        b0=origin[0 if i==0 else -1].copy()
        b0[1]=.903
        rest=b0+mv(a.R,V(s*(-.092*g+(.051+.01*e)*m),-.013*g-.009*m,.012*m))
        final=origin+mv(a.R,V(s*(.051+.01*e)*m,-.009*m-.007*e,.012*m))
        rest=mix(rest,final,smoother(u,.327,.899)[:,None])
        root[1]=pelvisY
        path=mix(rest,root,peak[:,None])
        # Ascent through planted foot; keep the horizontal component flowing.
        path+=mv(a.R,V(s*.018*peak*np.sin(4.*u),-.005*peak*(1-peak),.01*peak*np.sin(3.2*u)))
        a.root=mix(a.root,path,keep[:,None])
        # Roll before pitch, so lateral pelvic height is independent of hinge depth.
        phi=(1.315-.232*e+reach)*peak
        def body(pitch,lat,turn):
            return ry(facing+s*turn)@xyz(0.,0.,-s*lat)@xyz(pitch)
        poses={1:body(phi,roll*peak,yaw*aim),
               2:body((1.477-.22*e+reach)*bend,.275*peak,(yaw+.074)*aim),
               3:body((1.501-.205*e+reach)*bend,.262*peak,(yaw+.13)*aim),
               4:body((.99-.16*e)*bend,.155*peak,(yaw+.178)*aim),
               5:body((.791-.138*e)*bend,.117*peak,(yaw+.195)*aim)}
        for j,T0 in poses.items():a.r[j]=combine_rot(a.r[j],T0,keep)
        # Collarbones follow the thorax. Do not force the head to align with the back.
        for j in (6,32):
            a.r[j]=combine_rot(a.r[j],body((1.395-.202*e+reach)*bend,(.24+.027*((s>0)==(j==32)))*peak,(yaw+.138)*aim),keep)
        # Keep the free arm clear of the support knee as the chest folds.
        w=7 if s>0 else 33
        pend=body(.14*bend,.012*peak,.4*yaw*aim)
        for j,angle0 in [(w,.19),(w+1,.11),(w+2,.08)]:
            T0=pend@xyz((.265 if j==w else -.143)*bend,0.,-s*(angle0+.146)*bend)
            a.r[j]=combine_rot(a.r[j],T0,bend)
        inside=a.feet[int(s>0)];opposite=a.feet[int(s<0)]
        inside['pole']+=s*.164*peak
        opposite['pole']+=s*.018*peak
        a.hinge+=bend
    return slots

