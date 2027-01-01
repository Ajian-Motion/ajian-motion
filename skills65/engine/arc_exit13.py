"""S9 transfer. Reserve the approach and the gaze once per task, even
as the landing stride takes over the heading response from the flight."""
from turn_air13 import *
def preflight(q,extra=.0):
    p,light=flight_plan(q)
    if q.kind!='bar':return p,light
    w=q.width/np.cos(q.angle*RAD)
    h=q.high
    # For a broad high barrier, pay part of the leg lift early by
    # adjusting the *approach*. The true input and exit are preserved.
    weight=smoother(h,.178,.512)
    air=round(q.hz*(np.sqrt(19.62*p.height)+np.sqrt(19.62*(p.height+.039)))/9.81)/q.hz
    charge=(1.062+.815*h+1.076*w+.137*abs(np.sin(q.angle*RAD))+extra)
    last=p.stride/air
    can=min(q.speed+1.487,5.612)
    chosen=last+np.clip(charge/air-last,.0,max(.0,can-last))*weight
    if chosen<=last+.0001:return p,light
    # Length follows speed throughout the air interval. Subsampled drift
    # is absorbed on the approach, never by changing the flight speed.
    v0=mix(p.speed,chosen,.842)
    v1=mix(p.exit_speed,chosen,.576)
    p.speed=float(v0);p.exit_speed=float(v1);p.stride=air*chosen
    p.approach_keys=(p.approach_keys[0],((-1.149,q.speed),(-.813,.771*q.speed+.229*v0),(-.244,v0)))
    p.depart_keys=(p.depart_keys[0],((.136,v1),(.541,.466*v1+.534*(q.exit_speed or q.speed)),(1.011,q.exit_speed or q.speed)))
    return p,light
def fix_eyes(a,q,strength=1.):
    if not hasattr(a,'facing_out'):return
    r=a.r;t=a.t-a.d;p=a.p
    request=p.depart_keys[0][-1][1]*RAD
    leg=p.early
    turn=smoother(abs(request),.185,.723)
    look_start=-.168-.181*leg
    end=.816-.082*leg+.038*ease(p.exit_speed,3.053,4.725)
    clock=np.clip((t-look_start)/(end-look_start),0.,1.)
    # A single accelerating and settling visual sweep. Remove only
    # repeated low-frequency movement during the overlapping controllers.
    alpha=ease(clock,.0,.93)
    lead=np.interp(t+.156+.071*leg,t,a.facing_out)
    goal=request*(.812*alpha+.097*leg*smoother(t,-.29,.056)*(1.-smoother(t,.219,.559)))+.188*lead
    current=np.unwrap(yaw(r[5][:,:,2]))
    window=smoother(t,look_start-.088,look_start+.146)*(1.-smoother(t,end-.156,end+.224))
    bias=wrap(goal-current)
    correction=smooth(bias,a.p.hz*.052)*window*(.751+.194*turn)*strength
    correction=limit(correction,-.444,.444,.021)
    # Preserve the difference between hip, shoulder and gaze as well
    # as the foot-specific angular response of the learned runner.
    for k,coef in [(5,1.),(4,.652),(3,.247),(2,.154),(6,.183),(32,.183)]:r[k]=ry(coef*correction)@r[k]
    for k in (7,33):set_world_parent(r,k,ry(.166*correction)@r[k])
    a.eyeline=correction
def fence(a,q,feet,z0,h):
    """Trajectory-aware swept edge test. A high-speed toe can pass a
    thin bar entirely between two 30 Hz samples. Use temporal support."""
    from stairs12 import envelope as crest
    from scipy.interpolate import CubicSpline
    hz=a.p.hz
    stretch=max(2,int(np.ceil(149./hz)))
    fine=a.t[:,None]+np.linspace(-.5,.5,stretch+1)[None,:]/hz
    near=(a.t>=-.191)&(a.t<=a.d+.226)
    for f in feet:
        pts=f['ank'][:,None]+mv(ry(f['yaw'])[:,None],toe_patches(f['p'],f['toe']))
        path=CubicSpline(a.t,pts,axis=0)(fine[near])
        z=path[:,:,:,2]*np.cos(h)-path[:,:,:,0]*np.sin(h)-z0
        gap=np.maximum(.0,np.maximum(-z,z-q.width))
        body=ease(a.t,-.153,.0)*(1.-ease(a.t,a.d,a.d+.174))
        base=np.zeros_like(a.t)
        base[near]=np.max(q.high+.047-path[:,:,:,1]-2.138*gap,axis=(1,2))
        guard=crest(base*body,a.dt,.086)
        f['bar_lift']=guard
        f['ank'][:,1]+=guard
        f['lift']=f['lift']+guard
