"""Fast running-specific elbow, forearm and palm response. No source clips."""
from phase12 import *
from kin12 import EX,EY,EZ
from kin12 import frame,basis,expv,cross,blend,smoother,rotvec
def flatfeatures(d):
    v=(d['v']-3.52)/1.44;u=d['up']+.37;b=d['low']-1.03;z=d['lean']-.121
    y=d['pc'];du=d['d_arm'];db=d['d_fore']
    return np.stack(np.broadcast_arrays(*[v,u,b,z,y,du,db,d['rate'],d['stance'],v*v,u**2,b**2,du**2,db**2,
       u*v,b*v,z*u,y*u,y*b,y*db,u*du,b*db,v*db,u*b,np.cos(d['low']),np.sin(d['low'])]),-1)
def allfeatures(d):
    x=flatfeatures(d)
    extras=np.stack(np.broadcast_arrays(*[d['ua'],d['la'],d['elbow'],d['armZ'],d['armX'],d['armY'],d['dz'],
                d['la']**2,d['la']*d['low'],d['la']*d['up'],d['armY']*d['up'],d['ua']*d['up']]),-1)
    return np.concatenate([x,extras],axis=1)
@lru_cache(1)
def model():
    with np.load(model_folder()/'M4/wrist.npz')as d:return dict(d)
def regression(x,k,m=None):
    if m is None:m=model()
    x=(x-m[k+'xc'])/m[k+'xs']
    z=np.concatenate([np.clip(x,-3.2,3.2),np.ones((len(x),1))],-1)
    return z@m[k+'weight']
def anchors(s):
    w=9 if s<0 else 35
    shaft=unit(L[w+4]+L[w+7])
    wide=unit(L[w+1]-L[w+10])
    n=unit(cross(wide,shaft))*(-s)
    return shaft,n
def medial_up(side,fore):
    d=-side*EX
    lead=unit(d-fore*dot(fore,d)[:,None])
    return lead,unit(cross(lead,fore))*side
def wrist_frame(side,lower,inward,upward,spin):
    """Two bend axes and axial roll. Derive forearm twist after aiming the hand."""
    d,up=medial_up(side,lower)
    a=np.sin(inward)
    b=np.sin(upward)
    forward=np.sqrt(np.maximum(.02,1.-a*a-b*b))
    along=unit(d*a[:,None]+up*b[:,None]+lower*forward[:,None])
    center=unit(d-dot(d,along)[:,None]*along)
    n=unit(center*np.cos(spin)[:,None]+cross(center,along)*side*np.sin(spin)[:,None])
    return basis(*anchors(side),along,n)
def digit_response(curl,s):
    params=model()
    nodes=params['digits']
    w=CubicSpline(nodes,params['digit_rot'],axis=0)(limit(curl,*nodes[[0,-1]],.057))
    return w*[1,s,s]
def compare_frame(a,ref,r,j,s,up,lo,angle0,fore0):
    # Inputs are in a yaw-compensated body frame.
    yaw=a.h
    local=ry(-yaw)
    top=mv(local@ref,up);low=mv(local@ref,lo)
    upper=np.arctan2(top[:,2],-top[:,1]);fore=np.arctan2(low[:,2],-low[:,1])
    side=s
    vel=a.pace_v
    hz=a.p.hz
    rate=2*PI*np.clip(1.045+vel*.15,.95,2.14)
    w=mv(local@r[1],L[2])+mv(local@r[2],L[3])
    bend=np.arctan2(w[:,2],w[:,1])
    y=angle(top,low)
    vv=mv(local@r[3],L[j-1])+mv(local@r[j-1],L[j])
    ch=vv+w+top*length(L[j+1])+low*length(L[j+2])
    tilt=a.y['chest_yaw']+a.pose_lead
    stance=(a.get(1,'az')-a.get(-1,'az'))*LEG*a.ratio
    return dict(v=vel,up=upper,low=fore,ua=top[:,0]*s,la=low[:,0]*s,elbow=y,lean=bend,
               rate=a.heading_speed*s,pc=tilt*s,stance=stance*s,
               d_arm=np.gradient(smooth(upper,.033*hz),a.t)/rate,
               d_fore=np.gradient(smooth(fore,.033*hz),a.t)/rate,
               armX=ch[:,0]*s,armY=ch[:,1],armZ=ch[:,2],
               dz=np.gradient(smooth(ch[:,2],.04*hz),a.t)/rate),low
def pump_response(a,s,angle0,fore,side,side_low):
    """Predict the lateral component before the arm solves. At high and forward
    reach a natural hand can pass inside the shoulder line."""
    hz=a.p.hz
    velocity=a.pace_v;rate=2*PI*np.clip(1.045+velocity*.15,.95,2.14)
    y=a.y
    stance=(a.get(1,'az')-a.get(-1,'az'))*LEG*a.ratio
    f=dict(v=velocity,up=angle0,low=fore,lean=y['pitch'],pc=(y['chest_yaw']+a.pose_lead)*s,
        d_arm=np.gradient(smooth(angle0,.033*hz),a.t)/rate,d_fore=np.gradient(smooth(fore,.033*hz),a.t)/rate,
        rate=a.heading_speed*s,stance=stance*s)
    trained=smooth(regression(flatfeatures(f),'plane'),.025*hz)
    xu=limit(trained[:,0],.098,.498,.018)
    xl=limit(trained[:,1],-.61,.462,.02)
    return mix(side,xu-.042,a.runs*.53),mix(side_low,xl,a.runs*.61)
def apply(a,r,j,s,arm,low,ref,ang,fore,amount):
    inp,v=compare_frame(a,ref,r,j,s,arm,low,ang,fore)
    hz=a.p.hz
    values=regression(allfeatures(inp),'palm')
    if hasattr(a,'power'):
        from rush12 import hands
        values=hands(a,j,values)
    a0,b,spin,qx,qy,qz,curl=smooth(values,.031*hz).T
    lim=lambda x,rad:.5*rad*np.tanh(x*2./rad)
    # Individual variation follows direction of swing. No stretching to reach a contact.
    a0=lim(a0*.81,.65)
    b=lim(b-.021,.6)
    spin=limit(spin,-.975,-.084,.052)
    rot=a.R@wrist_frame(s,v,a0,b,spin)
    # Set pronation on the lower arm; avoid forcing the entire axial turn onto the wrist.
    local=expv(V(qx*.9,s*qy*.91,s*qz*.78))
    ref0=rot@tr(local)
    armrot=align(mv(ref0,L[j+2]),mv(a.R,v))@ref0
    w=amount
    r[j+1]=blend(r[j+1],armrot,w)
    r[j+2]=blend(r[j+2],rot,w)
    mean=smooth(curl,.24*hz)
    stretch=getattr(a.p,'fist',0.)
    target=(mean*.7+curl*.3)+.104+.13*ease(a.pace_v,2.5,5.25)+.47*stretch
    if hasattr(a,'power'):
        active=a.power
        target=mix(target,.51*curl+.137+.48*stretch,active)
    grip=limit(target,.24 if hasattr(a,'power') else .31,1.06,.056)
    digit=digit_response(grip,s)
    # Caller supplies baseline global phalange rotations. Reuse their local curls
    # when blending with the learned grip so no phalanx detaches.
    return expv(digit)
