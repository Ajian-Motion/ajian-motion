"""Cross narrow obstacles and open gaps. User controls are world quantities.
Reduce the run-up, departure and horizontal clearance to a local traversal
frame, run the same pre/post movement fields, then restore world direction."""
from running_jump12 import *
from jump12 import Jump
from blocks12 import box
from air_model12 import dct,conditioning

@dataclass
class Crossing:
    kind:str='gap'
    width:float=1.42          # metres at right angles to the facing edges
    drop:float=.0
    high:float=.144           # height of a raised hurdle
    speed:float=3.484
    exit_speed:float=.0
    angle:float=.0            # travel heading through the obstacle
    approach:float=.0         # heading change before reaching the jump
    departure:float=.0        # additional heading on the run out
    run_up:float=0.          # optional longitudinal distance from the near edge
    before:float=1.67
    after:float=1.696
    left:bool=False
    seed:int=712
    life:float=.914
    energy:float=1.
    arm:float=1.
    hz:int=60
    loose:float=0.
    def check(self):
        assert 0.<=self.loose<=1.
        if self.kind not in ('gap','bar'):raise ValueError('kind must be gap or bar')
        assert .0<=self.run_up<=36. and 1.18<=self.before<19. and 1.19<=self.after<19.
        assert 2.15<=self.speed<=5.58 and (self.exit_speed==0 or 2.07<=self.exit_speed<=5.54)
        assert 30<=self.hz<=120 and abs(self.angle)<=45.
        assert abs(self.approach)<=69. and abs(self.departure)<=69.
        assert abs(self.approach+self.angle)<=85. and abs(self.departure+self.angle)<=85.
        assert .0<=self.life<=1.35 and .74<=self.energy<=1.27 and .79<=self.arm<=1.19
        if self.kind=='bar':
            assert .034<=self.width<=.648 and .044<=self.high<=.363 and self.drop==0.
        else:assert .21<=self.width<=2.85 and .0<=self.drop<=1.1
        return self
@lru_cache(1)
def bound_weights():
    with np.load(model_folder()/'S2/clear.npz',allow_pickle=False)as z:return dict(z)
def light_phase(a,w):
    raw=bound_weights()
    n=np.clip(a.speed,2.67,5.57)
    coeff=np.einsum('m,mhk->hk',conditioning('stride',n,.0,raw['step_peak']),raw['pattern'])
    basis=dct(a.u,len(coeff))@coeff
    # A faster cadence gives the same light traversal a different reach.
    target=dict(zip(raw['features'].tolist(),basis.T))
    life=a.p.life
    # Restore a small part of joint dispersion lost on averaging.
    rng=np.random.default_rng(a.p.seed+761)
    style=np.tanh(rng.normal(0.,1.,5))*life
    shape=np.einsum('k,kpi->pi',style,raw['variation'])
    vary=dct(a.u,len(shape))@shape
    for key,delta in zip(raw['vkeys'].tolist(),vary.T):
        target[key]=target[key]+.448*delta
    # The arm is in world space, whereas chest yaw is deliberately
    # attenuated in the common solver. Restore the contact-side twist.
    target['chest_yaw']*=1.47
    target['hip_yaw']*=1.376
    lead=np.exp(-((a.u-.235)/.422)**2)
    catch=np.exp(-((a.u-.873)/.433)**2)
    opening=np.exp(-((a.u-.346)/.321)**2)
    for k,s in [('l_',-1.),('r_',1.)]:
        # Keep the elbow swinging through the apex even if a low board
        # lengthens the step. Right arm follows the lifting left knee.
        turn=s*(.126*lead-.097*catch)
        for pre,angle in [('upper',turn),('lower',.793*turn+.061*opening)]:
            y,z=target[k+pre+'Y'],target[k+pre+'Z']
            target[k+pre+'Y']=np.cos(angle)*y+np.sin(angle)*z
            target[k+pre+'Z']=np.cos(angle)*z-np.sin(angle)*y
    for key in a.m:
        layer=w
        if key.endswith(('alpha','footp','toe','pole','knee','az','ax','ay','footy','floor')):
            layer*=.725
        a.m[key]=mix(a.m[key],target[key],layer)

def flight_plan(q):
    raw=bound_weights()
    w=q.width/np.cos(q.angle*RAD)
    end=q.exit_speed or q.speed
    v=q.speed
    dive=q.drop
    if q.kind=='gap':
        # Ground contact is the footprint, not the hip. Model the shift
        # from pelvis to loaded foot, retaining a reserve on both sides.
        lead=(raw['step_take']+raw['leap_land'])*.5
        slack=.172+.044*abs(q.angle/45.)+.073*ease(w,.9,2.53)
        min_leg=w+2.*(slack-lead*.536)+.061*abs(q.angle/43.)
        # A long gap gets an earlier change of stride. Use a bounded boost.
        cruise=np.clip(max(v,min_leg/.556),2.17,min(5.64,v+1.323))
        target=min_leg/cruise
        v0=4.905*target-(dive+.039)/target
        h=np.clip(max(.081+.057*ease(w,.52,1.87),max(0.,v0)**2/19.62+.012),.08,.417)
        h*=np.clip(q.energy,.956,1.1)
        h=min(h,.416)
    else:
        cruise=v
        min_leg=.854+w+.48*q.high
        target=min_leg/v
        h=np.clip(max((4.905*target-.039/target)**2/19.62,.061+.574*q.high+.186*w*q.high),.079,.389)
        h=np.clip(q.energy*h,.078,.41)
    impulse=np.sqrt(19.62*h)
    air_time=round(q.hz*(impulse+np.sqrt(impulse**2+19.62*(dive+.039)))/9.81)/q.hz
    vz=max(cruise,min_leg/air_time)
    if vz>min(v+1.776,5.954) or vz>cruise*1.257:
        raise ValueError('gap too wide at this approach speed, increase speed or cross at a smaller angle')
    push=np.clip(.39*vz+.61*cruise,2.15,5.633)
    catch=np.clip(.39*vz+.61*end,2.07,5.56)
    p=Jump(action='stride',speed=push,exit_speed=catch,drop=dive,height=h,stride=air_time*vz,
        before=q.before,after=q.after,seed=q.seed,left=q.left,energy=q.energy,life=q.life,arm=q.arm,hz=q.hz)
    s=-1. if q.left else 1.
    # Let M4 prepare the turn. End the steering before the launch step
    # plants. Exit is a new momentum decision after a supported landing.
    pre=np.clip(.606+abs(q.approach)*.0084,.63,q.before-.313)
    after=np.clip(.754+abs(q.departure)*.008,.73,q.after-.36)
    p.approach_keys=(((float(-pre-.289),q.approach*s),(-.301,0.)),
                     ((-1.104,v),(-.823,.91*v+.07*push),(-.303,push)))
    p.depart_keys=(((.332,.0),(after+.254,q.departure*s)),
                      ((.276,catch),(.956,end)))
    # Use a learned light stride for short transfers. On a full leap
    # reach both arms, then spread for balance before the landing.
    frac=(1.-ease(air_time,raw['step_duration']+.041,raw['leap_duration']-.024))
    if q.kind=='bar':
        frac=np.clip(max(frac,.59+.264*(1.-ease(q.high,.083,.349))),0.,.974)
    else:frac*=.92-.12*ease(q.drop,.08,.85)
    if q.loose:
        p.arm=min(1.254,p.arm+.105*q.loose*frac)
    return p,frac

def assign_motion(a,q,light):
    if light>.0:light_phase(a,light)
    # Arms swing less wide on short passages. For a gap, avoid the
    # late extra knee fold by extending toward the landing support.
    q0=a.u
    stretch=ease(q0,.17,.544)*(1.-ease(q0,.713,.94))
    relax=light*q.loose
    if relax:
        # Let the elbow open slightly and lag as the humerus comes back.
        # Balance waist-high hands by a wider beat around contralateral
        # knee lift, keeping the chest broad during the recovery.
        side0=ease(q0,-.88,-.02)*(1.-ease(q0,1.03,1.82))
        fall=np.exp(-((q0-.655)/.518)**2)
        wind=np.exp(-((q0-.24)/.468)**2)
        drift=np.sin((q0+.184)*PI)*side0
        a.m['chest_yaw']-=relax*(.093*wind-.031*fall)
        for ss,sgn in [('r_',1.),('l_',-1.)]:
            for seg,pitch1 in [('upper',sgn*(.158*wind-.115*fall+.054*drift)),('lower',sgn*(.068*wind-.117*fall+.047*drift)-.193*fall)]:
                y,z=a.m[ss+seg+'Y'],a.m[ss+seg+'Z']
                a.m[ss+seg+'Y']=np.cos(relax*pitch1)*y+np.sin(relax*pitch1)*z
                a.m[ss+seg+'Z']=np.cos(relax*pitch1)*z-np.sin(relax*pitch1)*y
            a.m[ss+'bend']-=relax*(.125*fall+.114*wind)
    a.m['l_knee']-=stretch*.116*(1.-light)
    a.m['l_alpha']+=stretch*.091*(1.-light)
    # Track the landing spot and then look through to the route.
    point=smoother(a.t,-.698,-.272)*(1.-smoother(a.t,a.d-.186,a.d+.056))
    a.m['head_pitch']+=point*(.105+.108*q.drop)
    a.m['head_yaw']+=smoother(a.t,a.d-.054,a.d+.237)*q.departure*RAD*.28*(-1. if q.left else 1.)
    a.recoil=np.clip(a.recoil+.095*light,.594,.802)
    # The arms need not both open into a wide parachute for a small drop.
    a.m['head_pitch']+=np.clip(q.angle*RAD,-.12,.12)*point*.08

def barrier_stage(q,lo,hi,w):
    center=q.width*.5
    stage=ledges([], [0.],lo,hi,width=w,name='矮挡木',edges=False)
    lines=np.arange(np.ceil(lo/.73),np.floor(hi/.73)+.1)*.73
    for z in lines:stage['blocks'].append(box([0.,.00021,z],[w-.02,.0006,.0048],[.758,.789,.747]))
    block=box([0.,q.high*.5,center],[min(2.49,w),q.high,q.width],[.572,.646,.584])
    stripe=box([0.,q.high-.006,center],[min(2.5,w),.014,q.width+.003],[.91,.689,.421])
    stage['blocks'].extend([block,stripe])
    stage.update(obstacle=[.0,q.width,q.high])
    return stage
def full_stage(q,root):
    lo=root[0,2]-1.7;hi=root[-1,2]+1.8
    width=max(2.82,float(np.max(np.abs(root[:,0]))*2.+1.68))
    if q.kind=='bar':return barrier_stage(q,lo,hi,width)
    stage=ledges([0.,q.width],[.0,-1.37-q.drop,-q.drop],lo,hi,width,name='跨沟')
    return stage
def rebase(x,a,q,offset):
    if q.left:x=mirror(x)
    x=orient_world(x,q.angle)
    x[:,2]-=offset
    stage=full_stage(q,x)
    a.scene=a.stage=stage;a.task=q;a.offset=offset
    a.root=x[:,:3]
    return x
def cross_core(q):
    p,light=flight_plan(q)
    p.closed()
    a=design(p)
    a.light=light
    assign_motion(a,q,light)
    pelvis(a)
    thorax(a)
    feet=[transfer_leg(a,s)for s in(-1,1)]
    sign=-1. if q.left else 1.
    h=sign*q.angle*RAD
    # Project both feet, choosing a stance reserve on the approach side.
    # An angle changes the free corridor even if hip speed is unchanged.
    mix_z=lambda x:x[...,2]*np.cos(h)-x[...,0]*np.sin(h)
    if q.kind=='gap':
        full=mix_z(a.target-a.origin)
        # Heel and toe footprint extremes. Keep both inside the ledges.
        pad=np.clip((full-q.width-.26)*.48,.045,.559)
        z0=mix_z(a.origin)+.184+pad
    else:
        z0=a.dist*.524*np.cos(h)-.5*q.width
        avoid_bar(a,q,feet,z0,h)
    protect(a,feet)
    x,a=join_runner(a)
    x=rebase(x,a,q,z0)
    assert x.shape==(a.n,207) and np.isfinite(x).all()
    return x,a
def crossing(config,debug=False):
    q=Crossing(**config)if isinstance(config,dict)else config
    q.check()
    x,a=cross_core(q)
    if q.run_up:
        incoming=q.speed*np.cos((q.approach+q.angle)*RAD)
        if incoming<.79:raise ValueError('approach close to parallel with gap')
        best=abs(-x[0,2]-q.run_up)
        for _ in range(3):
            err=q.run_up+x[0,2]
            before=np.clip(a.onset+err/incoming,1.18,18.94)
            if abs(err)<.59*incoming/q.hz+.009 or abs(before-a.onset)<.47/q.hz:break
            y,b=cross_core(replace(q,before=before))
            if abs(-y[0,2]-q.run_up)>=best:break
            x,a=y,b;best=abs(-y[0,2]-q.run_up)
        if best>.79*q.speed/q.hz+.035:
            raise ValueError('cannot fit requested run-up within the approach, change run_up or approach')
        # Integer frame duration leaves less than one stride sample of
        # freedom. On a gap absorb it at the release margin, preserving
        # the identical velocity field and the exact requested start.
        if q.kind=='gap':
            c=q.run_up+x[0,2]
            x[:,2]-=c
            a.offset+=c
            a.scene=a.stage=full_stage(q,x)
    a.run_up=-x[0,2]
    return (x,a)if debug else x
def avoid_bar(a,q,feet,z0,h):
    from stairs12 import envelope as crest
    for f in feet:
        pts=f['ank'][:,None]+mv(ry(f['yaw'])[:,None],toe_patches(f['p'],f['toe']))
        z=pts[:,:,2]*np.cos(h)-pts[:,:,0]*np.sin(h)-z0
        margin=np.maximum(.0,np.maximum(-z,z-q.width))
        # Smooth the required clearance over the foot's *own* crossing
        # time. The trailing leg stays folded longer than the reaching leg.
        body=ease(a.t,-.153,.0)*(1.-ease(a.t,a.d,a.d+.174))
        depth=(q.high+.061-pts[:,:,1])-2.25*margin
        require=depth.max(1)*body
        guard=crest(require,a.dt,.092)
        f['bar_lift']=guard
        f['ank'][:,1]+=guard
        f['lift']=f['lift']+guard
