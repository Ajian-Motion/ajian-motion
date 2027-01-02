"""Adjust the magnitude of the response, without changing the support clock.
Learned on multichannel excursion statistics. No signal from another
performance is read when evaluating an authored action.
"""
from spade import *
def energize(u):
    cfg=field.load('support')
    center=field.attributes(u.supplied,field.load(u.c.model))[:,0,:]
    mult=[]
    for i,mode in enumerate(cfg['mode']):
        x=field.factors(u.supplied,int(mode))
        mult.append(np.exp(np.clip(x@cfg['gain'][:x.shape[1],i],-.21,.61)))
    w=u.fit.get('recover',1.)
    amp=np.stack(mult,axis=1)-1.
    u.intensity=amp
    def rel(name,loc):
        y=u.get(name)
        axis=field.D[name] if name in field.D else field.C[name]
        return center[:,axis],y-center[:,axis]
    # Excursion correction is bounded because the feet and shaft can
    # restrict the usable range on the new character proportions.
    f,x=rel('root',0)
    u.y[:,field.D['root']]=f+x*(1.+w*amp[:,:3]*[.684,.946,.577])
    for key,n,local in [('hip',3,.731),('clav',4,.854)]:
        k=field.D[key];v=unit(u.y[:,k]);mid=center[:,k]
        diff=wrap(np.arctan2(-v[:,2],v[:,0])-np.arctan2(-mid[:,2],mid[:,0]))
        r=mv(ry(diff*(w*amp[:,n])*local),v)
        u.y[:,k]=r
    for label,n in [('foldLead',6),('foldRear',7)]:
        m,d=rel(label,n)
        u.y[:,field.C[label]]=np.clip(m+d*(1.+amp[:,n]*w*.778),.274,2.184)
    for label,n in [('rear',8),('lead',9)]:
        k=field.D[label].start+1
        u.y[:,k]+=(u.y[:,k]-center[:,k])*amp[:,n]*.726*w
    u.hip=unit(u.get('hip'));u.clav=unit(u.get('clav'))
    u.hip_yaw=np.unwrap(np.arctan2(-u.hip[:,2],u.hip[:,0]))
    u.yaw=np.unwrap(np.arctan2(-u.clav[:,2],u.clav[:,0]))
def desirable(u,j):
    bend=u.get('foldLead' if j==7 else 'foldRear')
    a=length(L[j+1]);b=length(L[j+2])+.052
    return np.sqrt(a*a+b*b+2.*a*b*np.cos(bend)).clip(.259,u.fit.get('slack',.464))
