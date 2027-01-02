"""Maintain distinct support lanes on angled push/pull requests.
Corrections belong to footsteps. They never shift an already planted foot every frame.
"""
import numpy as np
from am import EY,EX,flat,V,cross,length,dot,unit,smooth,smoother,RAD,HZ
def basis(f):
    event=f['event']
    i=(event-event.min()).astype(int)
    k=int(i.max())+2
    w=smoother(f['q'])
    t=np.arange(len(w))
    basis=np.zeros((len(i),k));basis[t,i]=1.-w;basis[t,i+1]=w
    return basis
def recenter(u,a,feet):
    # A forward push and a backward pull have opposite leading legs under a side load.
    axis=unit(cross(EY,u.vel))*(-1. if u.cmd.pull else 1.)
    L,R=feet
    # At large steering angles the hips turn into the line of effort. Measure
    # the space lateral to travel, where a crossing is easy to overlook.
    gap=R['ank']-L['ank']
    side=dot(gap,axis)
    along=dot(gap,unit(u.vel))
    effort=u.cmd.effort
    min_width=.113+.022*effort+.019*abs(u.forward[:,0])
    gate=smoother((.398+.248*np.abs(u.forward[:,0])**2-np.abs(along))/.218)
    base=np.maximum(.0,min_width-side)*gate
    if np.max(base)<.001:return
    # The swing can bow out, particularly in reverse. A short displacement
    # around mid-swing avoids widening every step.
    bend=[np.sin(f['q']*np.pi)**2 for f in feet]
    for f,z,s in zip(feet,bend,(-1.,1.)):
        dx=z*np.clip(smooth(base,.061*HZ)*1.22,.0,.048)
        v=axis*(s*dx)[:,None]
        f['ank']+=v;f['center']+=v
    pl=dot(R['ank']-L['ank'],axis)
    if (min_width-pl).max()<=.0:return
    mats=[basis(f) for f in (L,R)]
    # A correction is shared between adjacent supports and each foot retains
    # the same position for all its planted frames.
    changes=[np.zeros((v.shape[1],3))for v in mats]
    for _ in range(6):
        current=pl+dot(axis,mats[1]@changes[1]-mats[0]@changes[0])
        risk=np.clip(min_width-current,.0,.18)*gate
        if not np.any(risk>.0005):break
        w=np.minimum(.19,risk)**1.85
        for v,x,s in zip(mats,changes,(-1.,1.)):
            bias=np.maximum(1.e-5,v.T@w)
            delta=(v.T@(axis*(w*risk)[:,None]))/bias[:,None]
            x+=delta*(s*.42)
            x*=np.minimum(1.,.088/np.maximum(.001,length(x)))[:,None]
    for f,m,x in zip(feet,mats,changes):
        v=m@x
        f['center']+=v;f['ank']+=v
def knee_space(u,a,feet):
    # Guide symmetrical knee separation along the common outward axis.
    # Rotating about ankle-hip preserves the selected feet and lengths.
    from am import feet12,L,mv
    from scipy.ndimage import maximum_filter1d
    axis=unit(cross(EY,u.vel))*(-1. if u.cmd.pull else 1.)
    current=[]
    for j,f in zip((69,83),feet):
        hip=a.root+mv(a.r[1],L[j])
        knee=hip+mv(a.r[j],L[j+1])
        v=f['achieved']-hip
        hinge=hip+dot(v,knee-hip)[:,None]*v/np.maximum(dot(v,v)[:,None],.001)
        current.append((hinge,knee-hinge))
    lo=.128
    gap=(current[1][0]+current[1][1])-(current[0][0]+current[0][1])
    miss=np.clip(lo-length(gap),.0,lo)
    if miss.max()<.0001:return
    norm=unit(mv(a.r[1],EX)*.43+.57*axis)
    available=length(current[0][1])+length(current[1][1])
    deficit=np.sqrt(np.maximum(.0,lo**2-(length(gap)**2-dot(gap,norm)**2)))-dot(gap,norm)
    scale=np.where(miss>.00001,np.clip(deficit/np.maximum(.045,available),0.,.41),.0)
    urge=smooth(maximum_filter1d(scale,11,mode='nearest'),3.76)
    for (hinge,v),f in zip(current,feet):
        f['custom_pole']=unit(v)+norm*(f['s']*urge*1.34)[:,None]
