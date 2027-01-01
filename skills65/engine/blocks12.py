"""Simple local practice stage. Metres, Y-up. No external geometry."""
import numpy as np
def box(center,size,color,turn=0.,**extras):
    rec=dict(c=np.round(center,6).tolist(),size=np.round(size,6).tolist(),rgb=list(color))
    if turn:rec['turn']=round(float(turn),6)
    return dict(rec,**extras)
def ledges(zs,ys,lo,hi,width=1.6,last=None,first=None,edges=True,name='台阶'):
    """At z>=zs[i], walk on ys[i+1]. A near-edge tread strip clarifies direction."""
    assert len(zs)+1==len(ys)
    ends=[lo]+list(zs)+[hi];base=min(ys)-.15
    blocks=[]
    for i,(a,b,h)in enumerate(zip(ends,ends[1:],ys)):
        h0=ys[i-1]if i>0 else h
        h1=ys[i+1]if i<len(ys)-1 else h
        top=h-.05;bottom=min(top-.09,min(h0,h1)-.061)
        mid,w=last if i==len(zs)and last else first if i==0 and first else (0.,width)
        cap=[.826,.838,.776]if i%2 else[.853,.855,.795]
        blocks.append(box([mid,(h+top)*.5,(a+b)*.5],[w,.05,b-a],cap))
        blocks.append(box([mid,(top+bottom)*.5,(a+b)*.5],[w-.003,top-bottom,(b-a)-.002],[.633,.699,.668]))
        if edges:
            front=-1 if h>h0+.016 else 1 if h>h1+.016 else 0
            if front:
                pos=a+.023 if front<0 else b-.023
                blocks.append(box([mid,h+.00036,pos],[w-.036,.001,.020],[.655,.729,.678]))
            if (b-a)>1.1:
                for j in range(1,int((b-a)/.69)+1):
                    if (a+j*.69)<b-.17:
                        blocks.append(box([mid,h+.00023,a+j*.69],[w-.003,.0007,.005],[.746,.791,.726]))
    return dict(kind='ledges',name=name,z=np.round(zs,6).tolist(),levels=np.round(ys,6).tolist(),blocks=blocks)
def level(scene,x,z):
    return np.take(scene['levels'],np.searchsorted(scene['z'],z,side='right'))
