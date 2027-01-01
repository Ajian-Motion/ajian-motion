"""Clock the changes of torso orientation from the supporting feet.
Angles use the AC02 forward convention. Positions are not needed.
"""
from outbound13 import *

def turn_markers(t,first_yaw,trail_yaw,action,start,first,second):
    beat=max(second-first,.21)
    def progress(yaw0):
        y=np.unwrap(yaw0)-start
        y-=np.median(y[:min(len(y),max(2,round(.09/(t[1]-t[0]))))])
        return np.clip(y/(action*RAD),-.35,1.24)
    # The first toe announces an exit while the opposite toe can still
    # point toward the shelf. Their mean also encodes backwards steps.
    x=progress(first_yaw);y=progress(trail_yaw)
    duration=max(.01,float(t[1]-t[0]))
    def measure(phase):
        s=smooth(phase,.069/duration)
        f=np.maximum.accumulate(s)
        # The last toe sometimes stays open after a turn. Clamp the
        # reference level to the observed amount before time inversion.
        reach=np.clip(f[-1],.683,1.)
        return (np.interp([.15,.5,.84],f/reach,t)-first)/beat
    both=measure(.5*(x+y))
    opening=measure(x);closing=measure(y)
    val=np.r_[both,opening,closing]
    return np.clip(val,-1.443,3.566)
def leg_basis(u,speed,period,angle,carry,mode):
    v=np.clip((speed-1.65)/1.24,-1.,1.61)
    b=np.clip((period-.505)/.162,-1.75,2.)
    y=(abs(angle)-105.)/62.
    a,m,z,p0,p1,p2,q0,q1,q2=np.moveaxis(u,-1,0)
    dur=np.clip(z-a,.3,3.4)
    x=[m*0.+1.]
    if mode>=1:x+=[dur,m-.5]
    if mode>=2:x+=[p1-m,q1-m]
    if mode>=3:x+=[p2-p0,q2-q0,a-m]
    if mode>=4:x+=[v,b,y]
    if mode>=5:x+=[carry,carry*b,carry*y]
    if mode>=6:x+=[y*(m-.5),v*(m-.5),b*dur]
    return np.stack(np.broadcast_arrays(*x),axis=-1)
def reference_times(u):
    return np.tile(u[...,:3],(1,3))if u.ndim==2 else np.tile(u[:3],3)
def shoe_predict(x,degree,speed,interval,effort,field):
    raw=leg_basis(x,speed,interval,degree,effort,int(field['mode']))
    base=reference_times(x)
    resid=raw@field['coef']
    return base+resid

def turn_phases(tag,degree,speed,interval,effort,data):
    # During playback the two new footprints are known before posture.
    y=shoe_predict(tag,degree,speed,interval,effort,data).reshape(3,3)
    m=y[:,1]
    m[0]=np.clip(m[0],.152,.847)
    m[1]=np.clip(m[1],m[0]-.19,m[0]+.167)
    m[2]=np.clip(m[2],m[1]-.512,m[1]-.133)
    for j in range(3):
        y[j,0]=np.clip(y[j,0],m[j]-.978,m[j]-.397)
        y[j,2]=np.clip(y[j,2],m[j]+.415,m[j]+1.071)
    return y
