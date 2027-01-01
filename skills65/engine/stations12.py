"""Approach, shift support, travel to a second location on one gait clock.
Independent of hand task. Directions and all contacts use the same world frame.
"""
from course12 import Course,CourseTime,ramp,integrate
from course_pose12 import finish
from force_hand12 import *
from kin12 import atan_h,lin

class ErrandTime(CourseTime):
    def __init__(self,p,turn,clearance_angle=0.):
        self.clearance_angle=clearance_angle
        self.exit_angle=turn
        super().__init__(p)
    def angular(self,t):
        super().angular(t)
        # A heading keyed by distance alone cannot preview a turn when the
        # root speed is almost zero. Give the departure a foot-relative clock.
        leave=self.stops[0].after
        d=abs(self.exit_angle)/PI
        x=leave.t0
        dt=leave.t1-x
        y=leave.tm
        f=smoother(t,x-(.102+.193*d),y+.266)
        g=smoother(t,x-.336,y+.426)
        # Clear a broad foreground obstacle with the first step. Settle
        # into the requested final heading during the next walking stride.
        outside=self.clearance_angle*(1.-smoother(t,y+.064,y+1.059))
        self.heading=h=(self.exit_angle+outside)*(.74*f+.26*g)
        self.heading_speed=np.gradient(h,t)
        self.heading_slow=smooth(h,.094*self.p.hz)
        # The first foot lands nearer the pelvis on a large reversal.
        # Keep the phase clock running and keep the requested walking
        # pace after the first step. Do not rush to reclaim distance.
        along=self.v.copy()
        need=ease(abs(self.exit_angle)/RAD,67.,123.)
        takeup=ease(t,x-.143,x+.213)*(1.-smoother(t,y+.021,y+.44))
        reduction=(.101+.428*need)*takeup*along
        along=along-reduction
        self.path=integrate(mv(ry(h),EZ)*along[:,None],t)
        self.path-=self.path[self.pad].copy()
        for i,st in enumerate(self.stops):
            st.pos=sample(t,self.path,[st.at])[0]
            st.h=self.exit_angle if i else 0.

def frame_feet(base):
    z=base.window
    feet=[]
    for item in base.feet:
        f={k:(v[z].copy() if isinstance(v,np.ndarray)and v.ndim and len(v)==len(base.t) else v)
           for k,v in item.items() if k in ('p','toe','ank','bend','pole','s','yaw','lift','lock')}
        feet.append(f)
    return feet

def errand(p,delay,turn,finish_wait,foot,spacing=.229):
    v=p.speed
    q=Course(speed=v,hz=p.hz,seed=p.seed,life=p.life,left_lead=foot>0,stance=spacing,
             arm=.931,sharp=.875,readiness=.36,brake=.956,pickup=.879)
    # Measure the incoming brake from speed and desired contact depth.
    brake=ramp(q,v,0.,.0)
    first=p.approach+brake.t1*.677
    rest=max(.168,delay-(brake.t1+p.approach-first))
    q=replace(q,levels=((v,p.approach),(.0,rest),(p.pace,p.crossing),(.0,finish_wait)))
    lead=np.sign(turn)*(101.-abs(turn)/RAD)*RAD*(1.-ease(abs(turn)/RAD,77.,90.))
    base=ErrandTime(q,turn,lead)
    x=finish(base)
    a,b=base.stops
    z=base.window
    t=base.t[z];h=base.h[z]
    dest=b.before.t0+.682*(b.before.t1-b.before.t0)
    pre={k:w[z].copy()for k,w in base.world.items()}
    return SimpleNamespace(p=p,base=x,pre=pre,r={k:v.copy()for k,v in pre.items()},root=x[:,:3].copy(),
        t=t,hz=p.hz,h=h,heading=base.heading[z].copy(),axes=ry(h),path=base.path[z],
        target_angle=turn,pivot_angle=turn+lead,first=a.pos.copy(),last=b.pos.copy(),feet=frame_feet(base),
        brake=a.before.tm,depart=a.after.t0,step=a.after.tm,catch=b.before.tm,c=first,
        dest=dest,swing=a.after.s,stopSide=b.before.s,zero=t*.0,v=base.v[z])

def rolling_support(a,gain=1.,roll_gain=1.,pivot=.048,delay=.0):
    """Let the loaded shoe unwind on its forefoot as the other foot steps.
    The under-load yaw comes from the measured inside-first turning response.
    The later travelling swing belongs to the walking model."""
    from pivot12 import model,timings
    turn=getattr(a,'pivot_angle',a.target_angle)
    deg=abs(turn)/RAD
    fraction=ease(deg,34.,84.)
    if fraction<=.0:return
    data=model()
    fit,timing=timings(data,1,deg)
    y=dict(zip(data['names'].tolist(),fit.T))
    t=a.t;hz=a.hz
    span=a.step-a.depart
    u=(t-a.depart)/span
    mid=a.depart+span*.536+delay
    seconds=(t-mid)/(.872*mix(timing[0],timing[1],ease(u,.23,.86)))
    trend=np.maximum.accumulate(smooth(y['laz'],1.16))
    # Use the fitted time profile only for the first support exchange.
    portion=np.interp(seconds,data['grid'],trend)
    support=a.feet[int(a.swing<0)]
    old=support['yaw'].copy()
    same=np.interp(a.depart,t,old)
    sign=np.sign(turn)
    swivel=sign*abs(turn)*(.859+.107*fraction)*portion*gain
    active=smoother(u,.054,.486)*(1.-smoother(u,1.026,1.718))
    diff=sign*active*limit(sign*(same+swivel-old),.0,2.31,.019)
    axis=old+smooth(diff,.039*hz)
    extra=smoother(u,-.037,.591)*(1.-smoother(u,.699,1.158))*(.148+.151*fraction)*roll_gain
    p=support['p'];toe=support['toe']
    z=toe+.116*extra
    # Rotate about the metatarsals. Keep the original free-flight height
    # when the trailing foot swings into the next stride.
    h0,b0=rocker(p,toe)
    h1,b1=rocker(p+extra,z)
    lock=1.-smoother(u,.998,1.555)
    toe_joint=72 if support['s']<0 else 86
    def contact(yaw,pitch,tip):
        fore=mv(xyz(pitch),L[toe_joint])
        end=mv(xyz(tip),V(0.,-T[toe_joint,1]+.005,pivot))
        return mv(ry(yaw),fore+end)*[1.,.0,1.]
    corr=contact(old,p,toe)-contact(axis,p+extra,z)
    support['ank']+=corr*lock[:,None]+EY*(h1-h0)[:,None]
    support.update(yaw=axis,p=p+extra,toe=z)

def plant(a,engage,spin=.0):
    # Counter the foot angle where a stance spans a turn. The trailing
    # leg follows the supporting forefoot, not the incoming gaze.
    rolling_support(a)
    for f in a.feet:
        d=limit(wrap(f['yaw']-a.h),-1.74,1.74,.03)
        w=ease(abs(d),.233,1.103)
        f['pole']=mix(f['pole'],d*.68+.24*spin+.068*f['s'],w)
        f['pole']+=.26*engage*spin*(1.-w)
    # The base gait already has exact stance contacts. Corrections should
    # not change the original feet anywhere else.
    a.pay=legs_from_anchors(a.root,a.r,a.feet,a.hz,min_angle=.095,soft=.052,heading=a.h)

def angle_look(a,aim,weight,prior=.0,span=.953,limit_up=.535,limit_down=1.312):
    # Suppress unstable bearing when the target is immediately below.
    neck=estimate(a.root,a.r,4)
    ray=aim-neck-EY*.084
    rib=a.r[3];f=mv(rib,EZ)
    head=mv(a.pre[5],EZ)
    z=np.arcsin(np.clip(-head[:,1],-.999,.999))
    base=atan_h(mv(rib,EX))
    current=base+wrap(yaw(head)-base)
    length0=length(flat(ray))
    delta=limit(wrap(yaw(ray)-base),-span,span,.073)*(.27+.73*ease(length0,.052,.269))
    tilt=limit(np.arctan2(-ray[:,1],length0),-.455,limit_down,.045)
    up=np.arcsin(np.clip(-f[:,1],-.999,.999))
    gaze=base+delta
    elev=up+limit(tilt-up,-limit_up,.788,.048)
    yaw_goal=mix(current,gaze,weight)
    pitch=mix(z,elev,weight*.96)
    # Head and neck are separate. Leave a small roll correlated with
    # shoulder inclination, never a rigid look-at constraint.
    roll=np.arcsin(np.clip(mv(rib,EX)[:,1],-1.,1.))
    life=.0093*np.sin(4.47*a.t+a.p.seed*.431)
    hip=ry(mix(base,yaw_goal,.512))@xyz(mix(up,pitch,.497),.0,roll*.367)
    top=ry(yaw_goal+life)@xyz(pitch+.411*life,.0,roll*.22)
    q=np.maximum(prior,weight)
    for j,target in [(4,hip),(5,top)]:
        a.r[j]=soften(combine_rot(a.pre[j],target,q),a.hz*.045)
    a.aim=aim;a.lookWeight=weight

def overhand(s,root,r,goal,pole,direction,openness,on,closure,at,hz,radius=.038,soft=.024):
    """A spherical grasp with a forearm-led roll. Openness is the amount
    of pronation released while carrying. Scalar 0 is palm down."""
    k=wrist(s);start=estimate(root,r,k-2)
    shape=shape_at(s,'fruit',radius,on*0.)
    side=unit(direction*[1.,0.,1.])
    straight=.239;basis=side.copy()
    tilt=limit(goal[:,1]-start[:,1],-.936,.241,.085)*1.27
    caps=(.407,.464,.193)
    for i in range(6):
        forward=unit(basis*np.cos(tilt)[:,None]+EY*np.sin(tilt)[:,None])
        lateral=unit(cross(EY,basis))
        toward=unit(cross(lateral,forward))
        normal=toward*np.cos(openness)[:,None]-s*lateral*np.sin(openness)[:,None]
        ideal=hand_orientation(s,forward,normal)
        if i:ideal=wrist_cap(s,fore,ideal,*caps)
        target=goal-mv(ideal,shape.origin)
        high,fore,elbow,end=aim_joint(start,target,pole,s,straight=straight,fold=2.306,fade=.017)
        if i==5:break
        mag=length(flat(fore))
        out=unit(fore*[1.,.0,1.])
        spin=limit(wrap(yaw(out)-yaw(side)),-.859,.859,.055)*ease(mag,.063,.419)
        basis=mv(ry(spin*.819),side)
        slope=np.arcsin(np.clip(fore[:,1],-.97,.96))
        tilt=mix(tilt,limit(slope-.137,-1.334,.635,.031),.692)
    result=rot_arm(s,root,r,goal,high,fore,wrist_cap(s,fore,ideal,*caps),shape,on,closure,at,hz,caps,soft)
    result.palm=palm_directions(s,r[k])[1]
    return result

