"""Predict the non-periodic arm response from the current legs and pelvis.
All corrections are expressed in the trajectory frame. The model acts
on a generated movement, not on a reference performance.
"""
from flight_profile13 import *

def torso_legs(p,r,side,h):
    f=ry(-h)
    hip=mv(f,p[83]-p[69])
    up=mv(f@r[1],EY)
    columns=[side*atan_h(hip),side*np.arcsin(unit(hip)[:,1].clip(-1,1)),np.arctan2(up[:,2],up[:,1])]
    for s,j in ((side,69 if side<0 else 83),(-side,83 if side<0 else 69)):
        foot=mv(f,p[j+2]-p[1])/LEG
        thigh=mv(f,p[j+1]-p[j]);calf=mv(f,p[j+2]-p[j+1])
        toe=mv(f@r[j+2],EZ)
        columns.extend([foot[:,0]*s,foot[:,1],foot[:,2],angle(thigh,calf),pitch(thigh),np.arctan2(-toe[:,1],length(flat(toe)))])
    return np.column_stack(columns)

def gain(dt,down,running):
    return np.array([1.,float(down)-.52,float(running)-.44,(.346-dt)/.242])
def residual(net,xraw,feature,amplitude,clock,dt,down,run):
    base=waves(clock)@np.tensordot(feature,net['expected'],axes=1)
    scaled=(xraw-base)/net['range0']
    dx=3.4*np.tanh(scaled/3.4)
    # Apply a compressed, coupled correction. Avoid transferring
    # uncertain back-to-front style variation to an unsupported context.
    w=np.tensordot(gain(dt,down,run),net['respond'],axes=1)
    correction=dx@w
    cap=net['span']
    return amplitude*cap*np.tanh(correction/cap)
def add_response(p,r,plan,y,t,facing,settings,net):
    if settings.transfer<=0 or 'respond' not in net:return y
    dt=plan.duration
    k=plan.ticks
    hz=1./(t[1]-t[0])
    grid=np.arange(len(k),dtype=float)+(1 if plan.first<0 else 0)
    from scipy.interpolate import PchipInterpolator
    # Observe the current state at the true support, not at the
    # deliberately anticipated hand target.
    phase=PchipInterpolator(k,grid)(np.clip(t,k[0],k[-1]))
    phase+=(t-np.clip(t,k[0],k[-1]))/dt
    feature=terms(float(np.median(plan.step)),float(np.median(plan.rise)),dt,plan.run,settings.source)
    for s,ref in y.items():
        signal=torso_legs(p,r,s,facing)
        v=residual(net,signal,feature,settings.transfer,phase+int(s<0),dt,plan.down,plan.run)
        # Low weight on mean limb carriage; higher on the generated
        # coordination at the moment that the supporting thigh loads.
        correction=smooth(v,.029*hz)-.57*smooth(v,.297*hz)
        ref+=correction
    return y
