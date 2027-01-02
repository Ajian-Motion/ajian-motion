"""Choose a supporting point on a long cylinder or soft bundle.
The hand contributes a secondary constraint. The shoulder is primary, so
an imperfect grip never pulls the load across the face or changes the route.
"""
from types import SimpleNamespace as Record
import numpy as np
from am import HZ,L,RAD,EX,EY,EZ,ID,unit,tr,mv,dot,length,ry,xyz,angle,align,cross,V,smooth
from control import Rigid,shift_time
from assembly import rod,loop,SAND,OAK,PINE,turn_part,BARK,JADE,CLAY,MILK
def timber(c):
    w=c.radius;v=c.length*.5
    parts=[rod([0.,0.,-v],[.0,.0,v],w,OAK,26)]
    for s in (-1.,1.):
        parts.extend([rod([0.,0.,v*s],[0.,0.,(v+.006)*s],.93*w,SAND,26),
          loop([0.,0.,(v+.007)*s],EZ,.59*w,.003,.003,OAK),loop([0.,0.,(v+.007)*s],EZ,.39*w,.002,.003,OAK),
          loop([0.,0.,.687*v*s],EZ,w+.002,.008,.045,PINE)])
    return parts
def package():
    u=np.array([[-.332,0.],[-.312,.018],[-.281,.037],[-.267,.059],[-.238,.085],[-.206,.103],
       [-.131,.116],[-.047,.123],[.022,.119],[.111,.119],[.159,.111],[.212,.099],[.249,.073],[.262,.032],[.259,0.]])
    R=align(EY,EZ)
    def seam(lo,hi,col):
        vals=np.linspace(lo,hi,7)
        r=np.interp(vals,u[:-1,0],u[:-1,1])+.0012
        return turn_part([.0,.0,.0],np.column_stack([vals,r]).tolist(),col,R,26)
    return [turn_part([.0,.0,.0],u.tolist(),SAND,R,26),seam(-.221,-.194,BARK),
            seam(-.181,-.166,CLAY),seam(.089,.12,JADE),seam(.131,.139,JADE),
            rod([.0,.0,-.31],[.0,.0,-.289],.038,CLAY)]
def contact(a,f):
    c=f.cmd;s=c.side;B=f.ctx.B
    j=33 if s>0 else 7
    # Slowly anticipate the curve with the object. Short perturbations stay
    # in the body. A longer beam has less angular response at walking cadence.
    raw=mv(tr(B),a.at(33)-a.at(7))
    twist=np.arctan2(-raw[:,2],raw[:,0])
    k=c.length if c.kind=='beam' else .746
    theta=shift_time(f.heading,c.advance)+s*.024+.39*c.turn*smooth(twist,(.116+.024*k)*HZ)
    guide=mv(B,f.y[:,20:23]*f.sgn)
    ray=mv(tr(ry(theta)),guide)
    sag=ray[:,1]-smooth(ray[:,1],.441*HZ)
    tilt=c.pitch*RAD-.54*smooth(sag,.055*HZ)
    # Absolute bar pitch in the frame of the curve.
    R=ry(theta)@xyz(tilt,f.t*.0,f.t*.0)
    sh=a.at(j)
    radius=c.radius if c.kind=='beam' else .116
    front=R[:,:,2];up=R[:,:,1];right=R[:,:,0]*s
    lift=np.clip(.045+.19*(f.y[:,32]-.075),.033,.052)
    left=.027 if c.kind=='beam' else .071
    gap=radius+lift
    # Keep the long item outside the jaw when the head looks ahead.
    head=a.at(5)-sh
    fac=np.clip((radius-.053)/.058,.0,1.)**2
    need=dot(head,right)+.074+.033*fac+radius
    outside=left+.008*np.logaddexp(.0,(need-left)/.008)
    drop=.008+.438*(outside-.044)-.021*fac
    center=sh+up*(gap-drop)[:,None]+right*outside[:,None]
    center=smooth(center,.031*HZ)
    if c.seat:
        from shoulder_seat import seat
        center=seat(a,f,R,center)
    obj=Rigid(center,R)
    origin=mv(tr(R),sh-center)
    unit_length=length(L[j+1])+length(L[j+2])
    wish=ray*unit_length+origin
    if c.kind=='beam':
        dist=c.offset if c.offset is not None else np.clip(.198+.134*(wish[:,2]-.16),.178,.253)
        # A thick beam rests on the shoulder, cupped from below at its outer edge.
        phi=.723+.14*np.tanh((wish[:,1]+.045)/.05)
        if c.seat:
            phi=.383+.118*np.tanh(-(wish[:,1]+.062)/.076)
            if c.offset is None:dist=np.clip(.212+.165*(wish[:,2]-.16),.198,.249)
        if c.grasp_angle is not None:phi=phi*0.+c.grasp_angle
        normal=V(-s*np.cos(phi),np.sin(phi),.0)
        point=V(.0,.0,dist+f.t*.0)-radius*normal
        turn=c.hand_turn if c.hand_turn is not None else (.397 if c.seat else -.073)
        direction=unit(V(s*np.sin(phi),np.cos(phi),np.tan(turn)))
    else:
        # Palm against the outer curve of the bundle, fingers pointing ahead.
        dist=c.offset if c.offset is not None else .164
        dist=np.clip(dist,.128,.201)+.018*np.tanh((wish[:,2]-.173)*7.)
        rad=np.interp(dist,[.106,.159,.212],[.119,.111,.099])
        phi=.397+.144*np.tanh(-(wish[:,1]+.064)/.044)
        point=V(s*rad*np.cos(phi),-rad*np.sin(phi),dist)
        normal=unit(V(-s*np.cos(phi),np.sin(phi),-.214))
        direction=unit(V(-s*.245,.133,1.))
    cue=unit(mv(B,f.y[:,14:17]*f.sgn))
    modest=mv(B,[s*.531,-.703,.0])
    pole=unit(smooth(c.assist*cue+(1.-c.assist)*modest,.049*HZ))
    a.hold(s,obj,local=point,on=1.,close=.903,kind='flat',axis=direction,inward=normal,pole=pole,
           solver='plane',name='稳住肩上物品')
    if c.curve:
        from grip12 import shaped_fingers,shape_at
        # The beam is wider than a closed grip. Bring the fingertips around
        # it without shifting the stable palm frame. The thumb is shallower.
        shape=shape_at(s,'vessel',.046,np.zeros(len(f.t)))
        wide=np.array([.512,.891,.87,.83,.812])
        bow=np.clip(.293*(.063/radius),.102,.427)
        shaped_fingers(a.r,s,shape,np.full(len(f.t),c.curve*bow),np.broadcast_to(wide,(len(f.t),5)))
    return obj,Record(anchor=obj.point(point),pole=pole,normal=obj.direction(normal),finger=obj.direction(direction),
                     tilt=tilt,outside=outside,origin=origin)
