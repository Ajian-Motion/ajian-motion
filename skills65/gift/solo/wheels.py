"""Wheel directions and a passenger-free rolling frame for driven props."""
import numpy as np
from am import HZ,RAD,PI,ID,EX,EY,EZ,arr,vec,smooth,tr,yaw,length,flat,ry,mv,dot,Rigid
from dynamics import axle

def rolling_wheel(t,frame,offset,radius,*,swivel=True,lag=.054,stopped=.062):
    """Attach a wheel to a frame.
    The rolling direction follows the *wheel hub* trajectory, including
    motion about the centre of a cart. With swivel=False, use the chassis
    heading and account for signed travel (a fixed axle).
    """
    pivot=frame.point(offset)
    forward=frame.direction(EZ)
    h=np.unwrap(yaw(forward))
    aim=h
    if swivel:
        v=np.gradient(pivot,t,axis=0)
        local=mv(ry(-h),v)
        # A wheel may roll backwards. Choose the nearest orientation of
        # its axle around a reversal. Fill rest periods from nearby movement.
        moving=length(flat(v))>stopped
        if moving.any():
            da=.5*np.unwrap(2.*yaw(local[moving]))
            da-=np.pi*round(float(da[0])/np.pi)
            aim=h+smooth(np.interp(t,t[moving],da),HZ*lag)
    wheel=axle(t,pivot,radius=radius,heading=aim/RAD)
    steer=Rigid(pivot,ry(aim))
    return wheel,steer

def draw_wheels(stage,frame,mounts,radius,*,swivel=True,width=.043,prefix='轮',fork=True):
    from assembly import wheel,rod,INK,STEEL
    for j,offset in enumerate(mounts):
        w,facing=rolling_wheel(stage.t,frame,offset,radius,swivel=swivel if isinstance(swivel,bool)else swivel[j])
        stage.add(prefix+str(j+1),w,wheel(radius,width))
        if fork:
            x=.65*width;d=radius*1.38
            fork_parts=[rod([0.,d,0.],[0.,d+.043,0.],.012,STEEL),
               rod([-x,d,0.],[x,d,0.],.009,STEEL)]
            for s in (-1,1):fork_parts.append(rod([s*x,0,0],[s*x,d,0],.0075,STEEL))
            stage.add(prefix+'架'+str(j+1),facing,fork_parts)
