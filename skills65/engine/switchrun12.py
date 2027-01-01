"""Fast descent initiated within a staircase. One world and event clock.
An outside-foot brace on the upper tread precedes a second support below
it. The torso and the head lead the actual change of travel direction."""
from free_terrain12 import outdoors, FreeTerrain
from stairs12 import Stairs,step_clearance
from action12 import *
from kin12 import sample as time_sample,canon,sole_area,orient,atan_h,pitch,fixq
from dataclasses import asdict
from blocks12 import ledges
@dataclass
class StairReturn:
    highest:int=10
    rise:float=.153
    tread:float=.317
    extra:int=7
    before:int=5
    after:int=6
    speed:float=2.97
    approach:float=0.
    strength:float=1.
    period:float=.254
    stride:int=2
    descend:float=.219
    sprint:float=.745
    turn:str='right'
    wait:float=.075
    exit:float=.206
    turn_time:float=.987
    response:float=1.
    seed:int=271
    hz:int=60
    def closed(self):
        assert self.stride in [1,2]and self.highest%self.stride==0
        assert 5<=self.highest<=22 and 3<=self.extra<=10 and self.highest+self.extra<=34
        assert 3<=self.before<=11 and 3<=self.after<=12 and .123<=self.rise<=.183 and .285<=self.tread<=.34
        assert self.turn in ('left','right')and .86<=self.turn_time<=1.29 and 0<=self.wait<=.31
        assert .15<=self.exit<=.307 and 2.36<=self.speed<=3.15 and 30<=self.hz<=120
        assert .225<=self.period<=.342 and .197<=self.descend<=.283
        assert (self.approach==0. or 3.48<=self.approach<=5.19) and .0<=self.strength<=1.
        assert .0<=self.sprint<=1. and .0<=self.response<=1.
        return self
@lru_cache(1)
def response_file():
    with np.load(model_folder()/'M7/step-reverse.npz',allow_pickle=False)as a:return dict(a)
def steering(u):
    q=response_file();b=np.polynomial.chebyshev.chebvander(np.clip(u/.66,-1.,1.),7)
    return dict(zip(q['labels'],(b@q['coeff']).T))
def branch(p,up):
    # A pass is the time at which the opposite leg travels alongside
    # the supporting foot. Choose parity once for both sides of the turn.
    count=p.highest+p.extra
    mid=p.highest//p.stride if up else p.extra+1
    path=Stairs(count=count,tread=p.tread,rise=p.rise*(1 if up else -1),skip=p.stride if up else 1,
                period=p.period if up else max(.224,p.descend),tempo=1. if up else max(.224,p.descend)/p.descend,
                speed=p.speed if up else p.speed*.916,before=p.before if up else 3,after=3 if up else p.after,
                left_lead=(mid%2==1 if up else mid%2==0),gait='run',assertive=.932,effort=p.sprint if up else p.sprint*.729,
                hz=p.hz,seed=p.seed+(0 if up else 51801))
    if p.approach:
        from energy_stairs12 import fast_frame
        body,a=fast_frame(path,p.approach*(1. if up else .942),p.strength,p.response,p)
    else:body,a=outdoors(FreeTerrain(asdict(path),response=p.response),True)
    g=a.schedule;ix=mid-g['k'][0]
    assert g['foot'][ix]==(-1 if up else 1)
    base=g['times'][ix]
    return SimpleNamespace(x=body,at=base,t=a.t[a.window],sp=g,cmd=path)
def timing(p):
    a=branch(p,True);b=branch(p,False)
    w=p.turn_time
    hz=p.hz
    end=.438*w+p.wait
    duration=a.at+end+b.t[-1]-b.at
    t=np.arange(round(hz*duration)+1)/hz
    tdiff=t-a.at
    # During an intentional hold the movement slows at the instant of
    # reversal. Feet continue through the load, even on a longer check.
    v=tdiff/w
    if p.wait:
        half=p.wait/(2*w);q=v-.138-half
        scale=.109+.46*half
        v-=half*(1.+np.tanh(q/scale))
    u=time_sample(a.x,t,a.t)
    d=time_sample(b.x,tdiff-end+b.at,b.t)
    u[:,:1]-=.5*p.exit
    offset=(p.highest+p.extra-1)*p.tread
    d=orient_world(d,180.)
    d[:,:3]+=V(p.exit*.5,p.rise*(p.highest+p.extra),offset)
    z0=(p.highest-.5)*p.tread
    q0=p.highest*p.rise
    return SimpleNamespace(cfg=p,a=a,b=b,t=t,hz=hz,clock=v,absolute=tdiff,sec=t[-1],phase=end,here=V(0.,q0,z0),
        y=q0,z=z0,zero=t*0.,in0=u,out0=d,start=a.at,finish=a.at+end,
        scene=ledges(np.arange(p.highest+p.extra)*p.tread,np.arange(p.highest+p.extra+1)*p.rise,
                 min(-2.,u[:,2].min()-1.91,d[:,2].min()-1.91),offset+1.23,width=1.82,name='楼梯中段折返'))
def motion(a):
    p=a.cfg;t=a.clock;z=a.zero;hz=a.hz
    step=p.tread;rise=p.rise;lat=p.exit*.5
    at=steering(t-.138)
    a.field=at
    # Re-time the learned running stop around a shorter uphill last reach.
    # A common curve still drives the hip and torso orientations.
    incoming=smoother(t,-.441,-.088)
    outgoing=smoother(t,.313,.713)
    def yaw_curve(key,t0,t1,strength):
        w=smoother(t,t0,t1)
        v=at[key];change=limit(v,-.02,PI+.023,.031)
        return smooth(mix(w*PI,change,strength),.023*hz)
    pelvic=yaw_curve('hips',-.242,.522,.652)
    chest=yaw_curve('ribs',-.261,.50,.707)
    eye=yaw_curve('look',-.292,.409,.73)
    a.pelvic=pelvic
    a.chest=chest;a.eye=eye
    def di(*items,soft=.037):return knot(t,*items,soft=soft,hz=hz)
    width=step/.317
    center=a.here+V(
        di((-.488,-lat),(-.31,-lat+.009),(-.125,-lat-.012),(.064,-lat-.003),(.196,-.046),(.323,-.008),(.462,lat-.019),(.64,lat+.017)),
        di((-.51,.808-4*rise),(-.26,.821-2*rise),(-.09,.604),(.056,.556),(.172,.576),(.292,.604),(.445,.831-rise),(.68,.833-2*rise)),
        di((-.48,-1.14),(-.268,-.614),(-.121,-.359),(.029,-.242),(.143,-.208),(.25,-.226),(.442,-.319),(.681,-.629))*width)
    ramp=1.-smoother(t,-.22,-.036)
    if p.stride==1:
        center[:,2]=a.z+width*di((-.54,-.778),(-.381,-.546),(-.249,-.397),(-.142,-.307),(-.013,-.247),(.143,-.203),(.25,-.221),(.442,-.319),(.681,-.629))
        center[:,1]+=rise*(1.-smoother(t,-.289,-.063))
    reversal=limit(at['z']*.52,-.514,0.,.012)
    sign=smoother(t,-.197,-.046)*(1.-smoother(t,.346,.532))
    center[:,2]+=sign*.331*(a.z-.199*width+reversal-center[:,2])
    center[:,1]+=sign*.126*(a.y+.556+at['y']-center[:,1])
    a.root=combine(combine(a.in0[:,:3],center,smoother(t,-.356,-.129)),a.out0[:,:3],smoother(t,.294,.543))
    # A single, active braking impulse. Opening the inside arm follows
    # rib orientation. The free leg lands one level below the bracing one.
    early=smoother(t,-.44,-.066);late=smoother(t,.27,.695)
    q=di((-.46,.33),(-.239,.29),(-.118,.231),(.02,.274),(.115,.36),(.24,.442),(.33,.453),(.449,.368),(.644,.295))
    lean=mix(q,limit(at['pitch'],.162,.566,.027),.286)
    hp=.667*lean-.043
    side=di((-.359,.0),(-.101,-.074),(.071,-.107),(.198,-.034),(.343,.013),(.59,.032))
    slope=di((-.377,.0),(-.13,.12),(.093,.164),(.239,.06),(.449,-.056),(.674,.0))
    view=di((-.368,.15),(-.093,.139),(.072,.217),(.226,.379),(.44,.433),(.618,.379))
    r=spine(pelvic,lean,hp,twist=(chest-pelvic)/.942,hip_roll=-side*.49,side=side,
        shoulders=slope,view=view,gaze=eye-pelvic,head_roll=-.14*slope,arch=.105)
    r[0]=np.broadcast_to(ID,(len(t),3,3))
    r[4]=ry(.53*chest+.47*eye)@xyz(.68*lean+.187,0.,.38*slope)
    for s,lab in ((-1,'outer'),(1,'inner')):
        def arm_part(name):
            return unit(np.column_stack([at[lab+name+i]for i in 'xyz']))
        upper=arm_part('high');fore=arm_part('low')
        # Brake by opening both arms. Bring them back to a running carriage
        # as the hips release. The hand follows the elbow around the turn.
        if s<0:
            ua=di((-.39,.19),(-.228,-.48),(.056,-.63),(.174,-.29),(.302,-.432),(.45,-.87),(.643,.158))
            fa=di((-.34,1.62),(-.16,.66),(.043,.54),(.174,1.01),(.35,.62),(.456,.61),(.62,1.46))
            reach=.252+.477*np.exp(-((t+.04)/.182)**2)
        else:
            ua=di((-.35,-.72),(-.13,.052),(.014,-.192),(.127,-.989),(.229,-1.16),(.348,-.61),(.46,.216),(.626,-.72))
            fa=di((-.39,.69),(-.181,1.47),(.024,1.083),(.16,-.067),(.306,.051),(.458,1.546),(.64,.58))
            reach=.272+.454*np.exp(-((t-.227)/.214)**2)
        up=unit(mix(ray(ua,s*reach),upper,.36))
        lo=unit(mix(ray(fa,s*(.476*reach-.142)),fore,.384))
        arm_vectors(r,s,chest,up,lo,wrist_flex=-.064,twist=-.198,curl=.484-.15*np.exp(-((t-.172)/.211)**2))
    _,ri=fk(a.in0);_,ro=fk(a.out0)
    a.ri=ri;a.ro=ro
    a.pose=r
    # Interpolate local rotations, with each joint's own time of entry.
    # This also keeps finger curl independent of the 180° body turn.
    solved={0:r[0]}
    for j in ids:
        if j>=69:continue
        l=par[j]
        if j in (5,4):w0=smoother(t,-.578,-.213);w1=smoother(t,.31,.752)
        elif j<6:w0=early;w1=late
        else:w0=smoother(t,-.372,-.039);w1=smoother(t,.226,.626)
        vin=tr(ri[l])@ri[j];base=tr(r[l])@r[j];vout=tr(ro[l])@ro[j]
        if j==1:
            qin=ry(-pelvic)@vin;qout=ry(-pelvic)@vout
            vals=ry(pelvic)@combine_rot(combine_rot(qin,ry(-pelvic)@base,w0),qout,w1)
        else:
            vals=combine_rot(combine_rot(vin,base,w0),vout,w1)
        solved[j]=solved[l]@vals
    a.r=solved
    a.h=atan_h(mv(solved[1],EX))
    a.h=np.unwrap(a.h)
    a.p0=fk(a.in0)[0];a.p1=fk(a.out0)[0]
def continuous_path(a):
    """A single change of travel direction, even when the approach
    cadence and the duration of the turn differ by a large factor."""
    t=a.clock;h=a.hz;p=a.cfg;d=p.tread
    u=a.absolute
    crest=.143
    # Time-warp normalized support times back to the actual task clock.
    iq=int(np.argmin(abs(t-crest)))
    top=a.z-d*(.646 if p.stride==2 else .607)
    q=a.root[:,2].copy()
    def endpoint(val):
        j=np.argmin(abs(t-val))
        return float(q[j]),float(np.gradient(q,t)[j]),float(t[j])
    after,speed,last=endpoint(.635)
    if p.stride==1:
        before,inc,first=endpoint(-.433)
        v=min(max(.20,inc),2.55*(top-before)/(crest-first))
        approach=hermite(t,[first,crest],[before,top],[v,.0])
        a.root[:,2]=mix(q,approach,smoother(t,first-.016,first+.117)*(1.-smoother(t,.13,.187)))
    # Small rebound of the braking foot should not replay a forward step.
    outv=np.clip(speed,-2.43*(top-after)/(last-crest),-.39)
    afterpath=hermite(t,[crest,last],[top,after],[.0,outv])
    blend0=smoother(t,.119,.182)*(1.-smoother(t,.538,.634))
    a.root[:,2]=mix(a.root[:,2],afterpath,blend0)
    amount=smoother(t,-.49,-.396)*(1.-smoother(t,.581,.709))
    a.root[:,2]=mix(a.root[:,2],smooth(a.root[:,2],.029*h),.67*amount)
def free_hands(a):
    from thigh_space12 import allow_knee
    a.clearance={}
    t=a.clock
    early=smoother(t,-.369,-.133)*(1.-smoother(t,.529,.721))
    for s in (-1,1):
        # Shape one outward sweep before the knee passes the hand.
        a.clearance[s]=allow_knee(a.r,a.root,s,a.h,.724*early,a.hz)
def foot(a,s):
    t=a.clock;z=a.zero;p=a.cfg;hz=a.hz;lat=.5*p.exit
    j=leg(s);d=p.tread;h=p.rise
    def di(*items,soft=.027):return knot(t,*items,soft=soft,hz=hz)
    w=1. if p.stride==2 else .5
    if s<0 and hasattr(p,'brake'):
        arrive=.039*p.brake*smoother(t,-.326,-.206)*(1.-smoother(t,-.104,.132))
        t=t+arrive
    if s<0:
        # Outer foot moves into the rise with its toe already open.
        # It stays on the upper tread until the inside foot is loaded.
        start=smoother(t,-.371,-.146)
        finish=smoother(t,.381,.637)
        az=di((-.375,-4),(-.239,13),(-.074,69),(.095,71),(.203,75),(.303,104),(.407,147),(.539,171))*RAD
        pitch0=di((-.303,.913),(-.199,.488),(-.083,.047),(-.026,.018),(.171,.024),(.271,.216),(.383,.661),(.429,.72),(.511,.476),(.61,.096))
        toe=pitch0*(1.-.887*smoother(t,.144,.291)*(1.-smoother(t,.319,.406)))
        # Keep the ball of the foot near the pivot while raising the heel.
        off=mv(ry(z+71*RAD),V(.0,.0,.083))-mv(ry(az),V(.0,.0,.083))
        x=di((-.361,-lat-.068),(-.203,-lat-.041),(-.087,-lat+.008),(.262,-lat+.008),
            (.343,-lat+.033),(.427,-lat+.124),(.524,lat+.042),(.612,lat+.071))
        zz=d*di((-.394,-3.61*w),(-.286,-2.043*w),(-.176,-.573*w),(-.081,-.048),(.261,-.048),(.344,-.084),(.436,-.757),(.514,-1.416),(.605,-1.848))
        floor=h*di((-.34,-2.29*w),(-.262,-.232*w),(-.195,.451),(-.091,.06),(-.056,0.),(.297,.0),(.388,.246),(.433,.122),(.533,-.938),(.617,-2.))
        loss=smoother(t,.14,.281)*(1.-smoother(t,.331,.486))
        x+=loss*off[:,0]+.074*np.exp(-((t-.432)/.071)**2);zz+=loss*off[:,2]
    else:
        # The right foot leaves the previous step before the left takes
        # the weight. Keep it behind the upper riser on the descent.
        start=smoother(t,-.205,-.06) if p.stride==2 else smoother(t,-.161,.032)
        finish=smoother(t,.395,.513)
        az=di((-.264,5),(-.164,29),(.0,92),(.122,154),(.163,164),(.32,173),(.412,182),(.525,184))*RAD
        pitch0=di((-.267,.054),(-.207,.435),(-.144,.86),(-.059,.932),(.042,.465),(.142,.071),(.19,.017),(.351,.009),(.446,.003))
        toe=pitch0*(.172+.828*smoother(t,-.179,-.078))
        x=di((-.258,-lat+.064),(-.181,-lat+.087),(-.063,-lat+.171),(.045,-lat+.21),(.151,lat+.012),(.261,lat+.012),(.437,lat-.072))
        zz=d*di((-.27,-2.134*w),(-.144,-1.687*w),(-.032,-1.092*w),(.071,-.831),(.174,-.953),(.253,-.953),(.433,-.835))
        floor=h*di((-.264,-2.*w),(-.192,-1.688*w),(-.096,-1.05*w),(-.023,-.505*w),(.049,-.602),(.137,-.93),(.18,-1.),(.485,-1.))
        # Aim at the same support as the descending controller, even
        # though the leg arrives before that controller's swing begins.
        ip=int(np.argmin(np.abs(t-.439)))
        distal=a.p1[j+2][ip]-a.here
        alignY=PI+wrap(yaw(mv(a.ro[j+2][ip],EZ))-PI)
        centered=mv(ry(z+alignY),V(.0,.0,.069))-mv(ry(az),V(.0,.0,.069))
        sync=smoother(t,-.055,.156)
        x=mix(x,distal[0]+centered[:,0],sync)
        zz=mix(zz,distal[2]+centered[:,2],sync)
        floor+=.034*np.exp(-((t+.128)/.055)**2)
        if p.stride==1:
            zz=np.minimum(zz,-.848*d)
            floor-=(.039*np.exp(-((t+.064)/.093)**2))
    heel,roll=rocker(pitch0,toe)
    ank=V(x,floor+heel,zz)+a.here+mv(ry(az),V(z,z,roll))
    def between(v,mid,out):return mix(mix(v,mid,start),out,finish)
    def yawof(m,around):
        return around+wrap(yaw(mv(m,EZ))-around)
    def angleof(m):
        u=mv(m,EZ);return np.arctan2(-u[:,1],length(flat(u)))
    fw=between(yawof(a.ri[j+2],.0),az,yawof(a.ro[j+2],PI))
    pitch0=between(angleof(a.ri[j+2]),pitch0,angleof(a.ro[j+2]))
    toe=between(angleof(a.ri[j+3]),toe,angleof(a.ro[j+3]))
    pos=combine(combine(a.p0[j+2],ank,start),a.p1[j+2],finish)
    mask=smoother(t,-.364,-.219)*(1.-smoother(t,.537,.715))
    world=a.a.sp['world']
    if p.approach:mask=smoother(t,-.473,-.321)*(1.-smoother(t,.53,.711))
    gap=step_clearance(world,pos,fw,pitch0,toe,buffer=.0034)
    corr=envelope(gap-pos[:,1]+.00036,hz*.061)
    pos[:,1]+=mask*corr
    # The knee follows a compromise between the weight-bearing foot and
    # the hips. Limit only excess differential twist, never world heading.
    rel=wrap(fw-a.h)
    support=.659 if s<0 else .619
    pole=limit(rel*support,-.634,.676,.053)+s*.084
    return dict(s=s,ank=pos,yaw=fw,p=pitch0,toe=toe,pole=pole,corrected=corr*mask)
def apply_lower(a):
    # Preserve the original stance curves beyond the turn. Avoid an IK
    # snap at either boundary by carrying the old joint basis into it.
    a.feet=[foot(a,s)for s in (-1,1)]
    r=a.r;t=a.clock
    before=a.root.copy()
    a.fee=legs_from_anchors(a.root,r,a.feet,a.hz,min_angle=.22,soft=.057,heading=a.h)
    enter=smoother(t,-.414,-.218)
    exit=smoother(t,.493,.731)
    a.root=mix(before,a.root,(enter*(1.-exit))[:,None])
    for j in (69,70,71,72,83,84,85,86):
        r[j]=combine_rot(combine_rot(a.ri[j],r[j],enter),a.ro[j],exit)
def return_run(spec,debug=False):
    if isinstance(spec,dict):spec=StairReturn(**spec)
    spec.closed()
    a=timing(spec)
    motion(a)
    if spec.approach:continuous_path(a)
    if hasattr(spec,'brake'):
        from staggered12 import finish_clock
        finish_clock(a)
    apply_lower(a)
    if spec.approach:free_hands(a)
    x=fixq(from_world(a.root,a.r))
    if spec.turn=='left':x=mirror(x)
    a.events=[['踏上楼梯',float(a.a.sp['times'][1-a.a.sp['k'][0]])],['转肩刹步',float(a.start-.139)],
       ['重心换向',float(a.start+.139*spec.turn_time+spec.wait*.5)],['沿阶向下',float(a.finish)],
       ['冲出梯段',float(a.finish+a.b.sp['times'][a.b.sp['n']-a.b.sp['k'][0]]-a.b.at)]]
    a.body=x
    assert np.isfinite(x).all()
    return (x,a)if debug else x

