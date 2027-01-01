"""S7 | continuous arrival on two feet, observation and recovery.
The wall plane is z=0. Its top and right edge are task geometry.
All preparation and exit phases are calculated from the live trajectory."""
from course12 import Course,course
from cover_field12 import *
from reach12 import *
from low_hold12 import sway_low
from kin12 import lin,ground
from blocks12 import box,ledges
@dataclass
class Shelter:
    height:float=1.714
    look:str='edge'
    left:bool=False
    speed:float=3.72
    power:float=.72
    run_in:float=1.256
    angle:float=.0
    clear:float=.304
    lean:float=1.
    wait:float=.699
    duration:float=.747
    after:float=1.125
    tempo:float=1.
    eye:float=0.
    seed:int=5013
    brace:bool=True
    release:bool=False
    life:float=.872
    hz:int=60
    def closed(self):
        assert self.look in ('over','edge','none')
        if self.look=='edge':assert 1.352<=self.height<=2.417
        elif self.look=='over':assert .924<=self.height<=1.279
        else:assert .923<=self.height<=2.417
        assert not self.speed or 1.041<=self.speed<=5.763
        assert .563<=self.run_in<=19 and .0<=self.power<=1.
        assert abs(self.angle)<=51. and .25<=self.clear<=.436
        assert .271<=self.wait<=12 and .212<=self.duration<=12. and .39<=self.after<=17.01
        assert .694<=self.tempo<=1.43 and .691<=self.lean<=1.182 and abs(self.eye)<39.
        assert .0<=self.life<=1.258 and 30<=self.hz<=120
        return self
def shelter_wall(height,x,side,z0,over):
    # Project geometry only. The ground stays flat across the whole approach.
    width=2.62 if not over else 2.27
    cx=.0 if over else side*(x-.5*width)
    h=height;bits=[]
    for cy,d,col in [(h*.5,h,[.458,.542,.517]),(.035,.07,[.337,.412,.408]),(h-.036,.072,[.737,.745,.647])]:
        bits.append(box([cx,cy,.086],[width+(.014 if d<.13 else .0),d,.172+(.012 if d<.13 else .0)],col))
    for s in (-1,1):
        bits.append(box([cx+s*(width*.5-.029),h*.5,.087],[.058,h-.145,.179],[.387,.486,.466]))
    for i in (.247,.497,.747):
        bits.append(box([cx+(i-.5)*width,h*.5,.084],[.006,h-.145,.18],[.369,.445,.411]))
    a=ledges([],[0.],z0-1.983,2.12,width=5.4,edges=True,name='低墙'if over else'转角')
    a['blocks']+=bits
    a['barrier']=dict(height=h,edge=side*x,front=.0,side=side)
    return a
@lru_cache(1)
def observation_model():
    with np.load(model_folder()/'S7/event.npz',allow_pickle=False)as z:return dict(z)
def look_values(u,around,back):
    model=observation_model()
    W=model[('around'if around else 'over')+'-'+('True'if back else 'False')]
    prior=phase_terms(u,len(W))@W
    end=phase_terms([.0,1.],len(W))@W
    w=np.maximum(.138,end[1]-end[0])
    out=(prior-end[0])/w
    # Endpoint plateaux do not carry a residual degree of peek. Blend with
    # smooth, short pursuit when the end is close to the return.
    v=np.clip(out,-.049,1.092)
    v*=smoother(u,.0,.104)[:,None]
    v+=smoother(u,.876,1.)[:,None]*(1.-v)
    return v
def contact_clock(a):
    p=a.p;t=a.t
    over=a.low
    event=1.014 if not over else .829
    a.watch=a.at+p.wait
    a.out=a.watch+event/p.tempo
    a.hide=a.out+p.duration
    a.done=a.hide+event/p.tempo
    if p.look=='none':
        a.watch=t[-1]+2.
        a.hide=t[-1]+4.
    def channels(delay):
        u=lin((t-delay-a.watch)*p.tempo,.0,event)
        v=lin((t-delay-a.hide)*p.tempo,.0,event)
        return look_values(u,not over,False)*(1.-look_values(v,not over,True))
    arm=channels(.018)[:,3]
    neck=channels(-.074)[:,0]
    feel=channels(.022)[:,2]
    center=channels(.004)[:,0]
    # Endpoint requirements are specified for the eyes. The torso need
    # not match that displacement. A weighted part travels via the pelvis.
    raw=channels(.0)[:,1]
    a.eyes=neck;a.spine=feel;a.peek=center;a.early=channels(-.148)[:,0]
    a.palm=arm;a.hips=.47*raw+.53*center
    a.events=[]
    if p.speed:a.events+=[['开始侧身',a.cut-.308],['承重',a.cut+.076],['入位',a.at]]
    if p.look!='none':
        a.events.extend([['观察',a.watch],['探出',a.out],['撤回',a.hide],['回到遮挡后',a.done]])
@lru_cache(1)
def guard_modes():
    with np.load(model_folder()/'S7/guard.npz',allow_pickle=False)as z:return dict(z)
def guard_change(a):
    # After a quiet approach, or if both hands are free, lower the
    # shoulders and release one forearm before the second catches up.
    p=a.p
    time=a.t-a.cut
    quiet=1.-ease(p.speed,1.355,2.632)
    a.quiet=max(quiet,float(not p.brace))if p.look!='none'else .0
    a.ease=a.zero
    if a.quiet<=.0:return
    label='low'if a.low else 'stand'
    d=guard_modes()
    rng=np.random.default_rng(p.seed+802)
    basis=d[label+'-modes']
    band=d[label+'-band']
    series=rng.uniform(-PI,PI,(len(band),len(basis)))
    freq=band[:,None]*np.array([[.622],[.922],[1.387]])+rng.uniform(-.071,.071,series.shape)
    coeff=np.sum(np.cos(a.t[:,None,None]*(2.*PI)*freq+series)*np.array([.782,.549,.412])[None,:,None],1)
    y=coeff@basis
    sig=d[label+'-amp']*1.68+.0001
    y=np.tanh(1.38*y/sig)*sig*p.life
    a.ease=(smoother(time,.094,.721)if p.speed else 1.+a.zero)*a.quiet
    weight=a.ease[:,None]*np.array([.4,.45,.46,.73,.73,.64,.67,.98,.96]+[.963]*12)
    a.sway=a.sway*(1.-.421*weight)+y*weight
def rest_arm7(a,sign,upper,fore):
    # Use an arc around the torso. The free hand anticipates the
    # return to cover. Avoid folding both elbows in the same way.
    if a.quiet<=.0 or (sign<0 and a.p.brace):return upper,fore
    t=a.t;z=a.zero
    inward=a.delay(a.ease,.065*sign)
    leave=a.delay(a.peek,.102+.081*sign)
    speed=a.delay(a.early,-.042*sign)
    motion=speed-leave
    hold=smoother(t,a.out-.056,a.out+.426)*(1.-smoother(t,a.hide-.076,a.hide+.231))
    fore_drop=-.077 if sign<0 else .081
    if a.low:
        # While rising from a crouch the elbow stays behind, letting
        # the wrist come up independently of the shoulder.
        extend=sign*(.129*leave-.27*motion+.071*hold)
        up=V(z+.067*sign,-.076*motion,z+fore_drop-.092*leave-extend)
        down=V(z+sign*.081,-.218-.318*leave-.352*motion-.123*hold+fore_drop,.037+.107*leave)
    else:
        extend=sign*(.109*leave+.071*motion+.067*hold)
        up=V(z+.062*sign,-.077*motion,z-.011+.085*motion+extend)
        down=V(z+sign*.086,-.491-.204*motion+fore_drop+.169*leave-.115*hold,.011+.029*leave)
    return unit(upper+up*inward[:,None]),unit(fore+down*a.delay(inward,.107)[:,None])

def create_shelter(p):
    p=p.closed();hz=p.hz;speed=p.speed or 1.37
    low=p.look=='over'or p.height<1.35
    base=1.014 if not low else .829
    after=p.after+(p.wait+p.duration+2.*base/p.tempo if p.look!='none' else 0.)
    # Keep the habitual approach speed and phase right up to the capture
    # step. A static instruction starts from the settled support.
    orient0=p.angle*(-1. if p.left else 1.)
    sign=-1
    levels=((speed,p.run_in,p.power*ease(speed,2.613,4.8)),(0.,after+1.248))
    turns=((0.,orient0),(.376,.877*orient0),(.953,.0),(1.,.0))
    cfg=Course(hz=hz,levels=levels,turns=turns if orient0 else (),version='D_multi',left_lead=True,
          sharp=.849,life=p.life,seed=p.seed,brake=.774,stance=.225)
    x,l=course(cfg,True)
    if l.stops[0].sign!=sign:x,l=course(replace(cfg,left_lead=False),True)
    assert l.stops[0].sign==sign
    event=l.stops[0]
    t=l.t[l.window];v=l.v[l.window]
    cut=event.before.tc
    at=cut+.673
    lo=0 if p.speed else int(round(at*hz))
    hi=min(len(t),int(round((at+after)*hz))+1)
    src=x[:hi]
    wl=slice(l.window.start,l.window.start+hi)
    t=t[:hi]
    p0,r0=fk(src)
    # Align the entire route to the wall at the intent level. Positive
    # screen bearings always use the actor's right after final reflection.
    base_height=float(np.clip(p.height-.547,.472,.727)if low else .772)
    clearance=p.clear+(.163+.053*ease(1.29-p.height,.0,.212)if low else .012)
    root_goal=np.array([-.143 if low else -.358,0.,-clearance])
    base_pos=event.pos
    add=root_goal-base_pos
    p0={k:q+add for k,q in p0.items()}
    r={k:v.copy()for k,v in r0.items()}
    h=l.h[wl]
    phase=l.phi[wl]
    rawfeet=[]
    for z in l.feet:
        rawfeet.append(dict(s=z['s'],**{key:z[key][wl]for key in ['p','toe','yaw','pole','lift','lock']}))
    y=lin(t-cut,-.697,.817)
    stop_turn=.808 if low else 1.247
    coeff=arrival_query(speed,base_height,stop_turn)
    reaction,values=cover_query(y,coeff,'arrive')
    a=SimpleNamespace(p=p,t=t,hz=hz,zero=t*.0,speed=speed,view=slice(lo,hi),source=p0,pre=r0,r=r,h=h,phi=phase,low=low,
        cut=cut,at=at,rootGoal=root_goal,initial=src,signal=reaction,info=values,level=base_height,go=stop_turn,
        rawfeet=rawfeet,active=p0[1],vel=v[:hi],scene=None)
    a.tilt=tilt=ease(speed,1.29,4.974)
    a.sway=sway_low(t,p.seed,p.life*.674)
    contact_clock(a)
    a.delay=lambda field,d:np.interp(a.t-d,a.t,field)
    guard_change(a)
    return a
def settle7(a):
    p=a.p;t=a.t;hz=a.hz;dt=t-a.cut;g=a.signal;l=a.tilt;low=a.low;z=a.zero
    # The final foot on the wall side catches forward motion. The other
    # steps round it, rather than rotating together after a halt.
    a.delay=lambda field,d:np.interp(t-d,t,field)
    lim=smoother(dt,-.523,.44)
    convert=smoother(dt,-.481,.087)
    hold=smoother(dt,-.036,.467)
    aim=lin(dt,-.471,.484)
    mask=smoother(dt,-.532,.409)
    reference=limit(g[:,3],.0,1.,.021)
    body=.576*smoother(dt,-.389,.284)+.424*reference*smoother(dt,-.564,-.168)
    body=mix(body,a.zero+1.,smoother(dt,.164,.63))
    capture=smoother(dt,-.219,.141)*(1.-smoother(dt,.201,.803))
    yaw_peak=(.13+.117*l)*capture
    closing=(smoother(dt,-.328,.167)*(1.-smoother(dt,.174,.627)))
    # Bend before arrival, rather than raising the pelvis like a full stop.
    prox=a.source[1]
    stance=a.rootGoal
    root=prox.copy()
    pred=limit(g[:,1],-.163,.246)
    crouch=lin(a.level,.393,.74)
    y0=(a.level+.043*a.sway[:,4]+a.sway[:,1])
    if low:
        lower=smoother(dt,-.462-.083*l,.397+.064*l)
        y1=y0-.027*np.exp(-((dt-.422)/.163)**2)
        pose=mix(prox[:,1],y1,lower)
        lift=np.clip(p.height+.107-(a.level+.46),.117,.266)
        lift=min(lift*p.lean,.801-a.level)
        move=lift*a.hips
        pose+=move
        root[:,1]=pose+.054*pred*closing
    else:
        y1=y0+.736*pred*convert-.027*closing
        root[:,1]=mix(prox[:,1],y1,smoother(dt,-.472,.021))-.044*a.hips
    # Absorb forward speed briefly before leaning back from the wall.
    q=dt-.012
    roll=smoother(q,-.215,.214)*(1.-smoother(q,.224,.623))
    root[:,2]+=(.041+.048*l)*roll
    root[:,2]+=hold*(a.sway[:,2]+(.073 if low else -.008)*a.hips)
    root[:,0]+=hold*(a.sway[:,0]+(.027 if low else .138)*a.hips*p.lean)
    # Feed the sideward step in earlier than the full turn of the trunk.
    root[:,0]-=(.036+.027*l)*np.exp(-((dt+.144)/.177)**2)
    root[:,0]+=.041*roll
    h=a.h*(1.-convert)+a.go*body+yaw_peak
    a.heading=h;a.root=root;a.body=body;a.catch=capture;a.contact=roll;a.close=closing;a.settle=hold
    a.shift=mask;a.degree=convert
    # In a hard arrival the body rebounds, then gives way again as the
    # rear heel settles. This response continues beyond the braking step.
    strength=(.363+.637*l)*int(p.speed>0.)
    a.give=strength*smoother(dt,.071,.434)*(1.-smoother(dt,.431,1.246))
    a.load=strength*smoother(dt,.49,.918)*(1.-smoother(dt,1.017,1.774))
    a.rest=strength*smoother(dt,.492,1.517)*(1.-smoother(a.early,.0,.894))
    a.withdraw=smoother(dt,.749,1.573)*int(p.release and p.brace)
    if not low:
        root[:,1]-=.037*a.give+.023*a.load
        root[:,2]+=.014*a.give-.048*a.load-.016*a.rest
        root[:,0]-=.041*a.give+.032*a.rest
    else:
        root[:,2]+=.017*a.give-.021*a.load
        root[:,0]-=.018*a.give-.012*a.load
def trunk7(a):
    p=a.p;t=a.t;hz=a.hz;dt=t-a.cut;z=a.zero;M=a.signal;s=a.sway
    low=a.low;k=a.tilt;body=a.body;rise=a.spine
    h=a.heading
    lean=limit(M[:,2],.096,.966)
    # The reach side follows an arc. The wall-side shoulder arrives
    # before the pelvis. Eye height is independent of hip extension.
    close=a.close
    hand=a.contact
    if low:
        base=.876+.231*ease(1.212-p.height,.0,.267)
        pitch=base-(base-.412-.037*(1.-p.lean))*rise+.046*close
        alpha=.751*body+.249*a.shift
        pitch=mix(.445+lean*.287,pitch,smoother(dt,-.282,.404))
        offset=.113+.132*ease(1.224-p.height,.0,.245)
        facing=offset+.207*s[:,4]
    else:
        pitch=.434+.035*k-.173*close+.417*rise*p.lean+.039*s[:,4]
        alpha=a.degree
        facing=.008+.168*rise
    if low:
        pitch+=.052*a.load-.047*a.give
    else:
        pitch+=.141*a.load+.118*a.rest-.088*a.give
    pitch+=s[:,3]
    pelvis=limit(.789*pitch-.047,.045,.784)
    tilt=.059+.054*hand-.041*rise+.458*s[:,4]
    shoulder=.104-.162*rise+.029*hand+s[:,5]
    # On entry, turn the hips separately from the back. On peeking,
    # rotate across the wall while keeping the near foot under the eyes.
    waist=.038+(-.077 if low else .067)*rise-.118*close+.093*a.give-.092*a.load
    gain=1. if not low else .746
    spin=(.256*close-.197+(-.293 if low else .067)*rise)*gain+s[:,6]
    if not low:
        # Let the thorax share the head turn when looking diagonally
        # back across the wall. The feet stay in the approach stance.
        spin+=np.minimum(0.,p.eye*RAD+.117)*.527*rise
        spin+=.224*a.give-.115*a.load-.136*a.rest-.323*rise
        facing+=.171*rise-.068*a.give
    # The head learns its onset independently from the final desired
    # direction. It returns a little before the shoulders do.
    first=.372+.682*body-.69*a.settle+.346*close+.487*a.give+.132*a.load-.126*a.rest
    seek=first+(.019 if low else .302)
    seek=mix(seek,z+p.eye*RAD,a.eyes)+.39*s[:,7]
    neck= .117+.158*a.catch-.158*a.eyes+.563*s[:,8]+.076*a.load-.083*a.give
    if low:neck+=.169*(1.-a.eyes)
    side=facing-.014*a.catch
    vals=spine(h,pitch,pelvis,waist,spin,tilt,shoulder,side,view=neck,gaze=seek-h,head_roll=-.352*side+.06*a.eyes)
    aa=smoother(dt,-.533,.096)
    for j,v in vals.items():
        if j==5:w=a.delay(aa,-.108)
        elif j in (3,4,6,32):w=a.delay(aa,-.047)
        else:w=aa
        a.r[j]=soften(combine_rot(a.pre[j],v,w),.026*hz)
    a.pitch=pitch
def eyes7(root,r):
    return estimate(root,r,5)+mv(r[5],np.array([.0,.044,.068]))
def see7(a):
    # A position beyond the near corner can still be blocked by the far
    # corner, especially when looking diagonally back along the barrier.
    # The target is in world space. Never move the wall to meet the eyes.
    a.edge=.0
    a.sidestep=.0
    a.inside=.0
    if a.p.look=='none':return
    p=a.p;r=a.r;t=a.t
    confident=(t>=a.out+.012)&(t<a.hide-.022)
    assert confident.any()
    q=eyes7(a.root,r)
    dir=mv(r[5],EZ)
    face=np.maximum(.504,dir[:,2])
    if a.low:
        distance=q[:,1]+np.minimum(0.,dir[:,1])*(.191-q[:,2])/face
        # Expose the eyes and part of the face, with the lower body
        # staying sheltered. Account for shoulder height relative to hips.
        gap=p.height+.093-np.quantile(distance[confident],.163)
        a.root[:,1]+=np.clip(gap,-.073,.036)*a.hips
        return
    # Move forward in the open area for glancing back past the edge.
    e=limit(-p.eye/36.,.0,1.,.031)
    front=.021+.097*e
    a.root[:,2]+=front*a.hips
    current=q[:,0]+np.minimum(.0,dir[:,0])*(.187-q[:,2]-front*a.hips)/face
    miss=.067+.034*(p.lean-.87)-np.quantile(current[confident],.119)
    # Share the reach. The inner foot has a longer base if the viewing
    # angle will require leaning well beyond the wall. Keep both soles set.
    a.sidestep=.437*limit(miss,.0,.266,.024)
    a.inside=miss
    turn=.489*limit(miss,-.022,.314,.021)
    m=smoother(a.spine,.0,.966)
    post=xyz(.0,.0,-m*turn/.339)
    for j in (2,3,4,6,32):r[j]=post@r[j]
    current=eyes7(a.root,r)
    ray=current[:,0]+np.minimum(.0,dir[:,0])*(.187-current[:,2])/face
    bias=.071+.032*(p.lean-.87)-np.quantile(ray[confident],.119)
    a.root[:,0]+=np.clip(bias,-.023,.219)*a.hips
def feet7(a):
    p=a.p;root=a.root;t=a.t;hz=a.hz;dt=t-a.cut
    feet=[];low=a.low
    contacts=[]
    for side,(s,f) in enumerate(zip((-1,1),a.rawfeet)):
        # First plant on left, last trailing step on right. Find actual
        # lift and touchdown on the current gait, not a frame index.
        f=f.copy()
        lift=f['lift']
        ii=np.where((lift>.012)&(dt<.472))[0]
        if not len(ii):raise ArithmeticError('no swing before the stop')
        stop=ii[-1];consecutive=np.where(np.diff(ii)>1)[0]
        start=ii[consecutive[-1]+1]if len(consecutive)else ii[0]
        if stop<=start+1:raise ArithmeticError('no continuous swing')
        early=t[start]-.047;late=t[stop]+.023
        swing=lin(t,early,late)
        change=smoother(swing,.018,.961)
        contacts.append([s,early,late])
        oldpitch=f['p'];oldtoe=f['toe'];oldyaw=f['yaw']
        pitch=.248+.623*ease(1.256-p.height,.018,.309)if low else .261
        if s<0:
            strength=ease(a.speed,1.612,3.158)
            lateral=.123+.089*strength+a.sidestep*(.34+.66*strength)
            depth=.104+.052*strength
            shift=np.array([lateral,.0,depth]if not low else[.061,.0,.108+.049*strength])
            if not p.speed:shift=np.array([.156+.472*a.sidestep,.0,.156]if not low else[.04,.0,.169])
            yaw=.713 if not low else .217
            pole=.82 if not low else .353
            roll=.0
        else:
            shift=np.array([-.282,.0,-.236]if not low else[-.154,.0,-.306])
            if not p.speed:shift[2]-=.056
            yaw=1.313 if not low else 1.164
            pole=1.292 if not low else 1.193
            roll=pitch
        j=leg(s)
        pt=a.source[j+2]
        h1,d1=rocker(oldpitch,oldtoe)
        base=pt-V(np.sin(oldyaw)*d1,h1,np.cos(oldyaw)*d1)
        delta=shift+a.rootGoal-base[-1]*[1.,.0,1.]
        spin=change*(.321+.679*smoother(dt,early-a.cut-.066,late-a.cut+.021))
        goal=base+change[:,None]*delta
        # Opposite legs must stay on their own side until the lead foot
        # has passed the support leg in the direction of travel.
        if s<0:
            # The lead leg crosses *in front* of the grounded trailing
            # foot. Its toe must arc around it before yawing to the wall.
            fwd=a.source[85]
            gate=ease(swing,.0,.317)*(1.-ease(swing,.868,1.))
            goal[:,0]-=(.117 if not low else .076)*np.sin(PI*swing)**2
            dist=goal[:,2]-fwd[:,2]
            cross_weight=ease(dist,-.391,-.19)*(1.-ease(dist,.186,.472))
            turn=mix(oldyaw,yaw,smoother(swing,.453,.988))
            # Compare toe and heel in the plane of the passing leg.
            nx=goal[:,0]+np.maximum(.0,.117*np.sin(turn))
            margin=nx-fwd[:,0]+.106
            bias=envelope(margin*cross_weight*gate,hz*.096,.003)
            goal[:,0]-=np.minimum(.301,bias)*gate
            # Spread lateral clearance over the remaining swing. At high
            # speed a correction on a single frame can almost straighten
            # the knee just before the heel meets the ground.
            free=smooth(goal,.039*hz)
            span=ease(swing,.02,.313)*(1.-ease(swing,.892,1.056))
            for ax in (0,2):goal[:,ax]=mix(goal[:,ax],free[:,ax],span)
        else:
            goal[:,0]+=.049*np.sin(PI*swing)**2
        # Blend to a stable landing instead of replanting at the old stop.
        f['yaw']=turn if s<0 else mix(oldyaw,yaw,change)
        f['pole']=mix(a.h+f['pole'],pole,spin)
        contact=smoother(t,late-.072,late+.185)
        if s>0:
            if low:
                roll=roll*(1.-.606*a.hips)+.061*a.load
            else:
                roll=roll*(1.+.759*a.give-.212*a.load)+.21*a.hips
        f['p']=mix(oldpitch,roll,contact)
        f['toe']=mix(oldtoe,.33*roll,contact)
        hh,ff=rocker(f['p'],f['toe'])
        f['ank']=goal+V(ff*np.sin(f['yaw']),hh,ff*np.cos(f['yaw']))
        f['base']=goal;f['j']=j;f['step']=change
        feet.append(f)
    a.feet=feet;a.contacts=contacts
    r=a.r
    orig=root.copy()
    # Bias the loaded knee away from the fast extension singularity
    # before solving the leg. Use the unsmoothed lateral reach to set a
    # continuous pelvis-height envelope early enough for a run-in.
    fk0=feet[0]
    diff=root+mv(r[1],L[69])-fk0['ank']
    A=length(L[70]);B=length(L[71])
    deg=.173+.247*smoother(dt,-.389,-.201)*(1.-smoother(dt,.127,.343))
    cap=A*A+B*B+2.*A*B*np.cos(deg)
    excess=diff[:,1]-np.sqrt(np.maximum(.015,cap-length(flat(diff))**2))
    prepay=envelope(excess,.136*hz,.0043)*smoother(dt,-.551,-.372)
    root[:,1]-=prepay
    pay=legs_from_anchors(root,r,feet,hz,min_angle=.163,soft=.072)+prepay
    mixin=smoother(dt,-.694,-.382)
    a.root=combine(a.source[1],root,mixin)
    for j in (69,70,71,72,83,84,85,86):
        r[j]=combine_rot(a.pre[j],r[j],mixin)
    a.pay=pay*mixin
def arms7(a):
    p=a.p;r=a.r;root=a.root;t=a.t;dt=t-a.cut;z=a.zero;hz=a.hz
    k=a.tilt;low=a.low;s=a.sway;h=a.heading
    a.brace={}
    # The outside hand keeps its forward swing and folds in front.
    # The inside hand fans out, allowing the elbow to come under it.
    for sign in (-1,1):
        j=wrist(sign)-2;w=j+2
        q=9 if sign<0 else 15
        b=a.catch
        o=a.palm
        upper=unit(V(sign*(.251+.177*b+.054*o),-.821+.168*b-.043*o,
                    .027+.114*o+.122*b-.219*a.catch*k*sign)+1.37*s[:,q:q+3])
        fore=unit(V(-sign*(.214+.085*b+.207*o),.291+.164*o+.349*b,
                    .748+.084*o+.163*b-.183*o*int(low))+1.71*s[:,q+3:q+6])
        if sign>0 and not low:
            upper=unit(V(z+.208+.077*b,-.858+.184*b,-.318+.176*o+.126*b)+1.47*s[:,q:q+3])
            fore=unit(V(z-.209-.002*b,.239-.129*o+.112*b,.684+.194*o)+1.63*s[:,q+3:q+6])
        # As the near hand bears the stop, the free hand continues
        # forward and folds back toward the hip on its own clock.
        tuck=a.withdraw if sign<0 else a.rest
        if not low:
            pulse=a.delay(a.give,.058 if sign<0 else .101)
            hand_back=a.delay(tuck,.097 if sign<0 else .141)
            protect=.286*pulse
            upper=unit(upper+V(sign*.143*pulse,z,protect-.144*tuck))
            fore=unit(fore+V(-sign*.451*pulse,-.603*hand_back,.111*pulse))
        upper,fore=rest_arm7(a,sign,upper,fore)
        ah=h-.156-.283*o
        tab={j-1:r[j-1]}
        arm_vectors(tab,sign,ah,upper,fore,wrist_flex=.086,twist=.107,curl=z+.341)
        start=-.458+.057*sign
        on=smoother(dt,start,.106+.054*sign)
        for bone in (j,j+1):
            r[bone]=combine_rot(a.pre[bone],tab[bone],a.delay(on,.021*(bone-j)))
        before=tr(a.pre[j+1])@a.pre[w]
        finish=tr(tab[j+1])@tab[w]
        r[w]=r[j+1]@combine_rot(before,finish,a.delay(on,.041))
        curl=.385+.076*b-.093*o
        if sign<0 and p.brace:
            shoulder=root+joint_offset(r,j)
            # Place the palm on the broad face of the wall. Keep it
            # slightly behind the head and off its visual axis.
            lead=smoother(dt,-.299,.173)
            high=p.height-.185 if low else 1.147
            tx=a.rootGoal[0]-(.029 if not low else -.014)
            end=V(z+tx+.048*o,z+high+.025*o,z-.014)
            guide=V(z-.408,z-.778,z-.311+.183*o)
            center=shoulder+V(z-.194+.064*b,z+.046+.134*b,z+.375)
            reach=combine(center,end,lead)
            grip=hand_orientation(sign,V(z-.158+.094*o,z+.967,z+.104),V(z,z+.015,z+1.))
            a.brace[sign]=contact_arm(root,r,sign,reach,grip,guide,
                smoother(dt,-.458,.019)*(1.-a.withdraw),hz,flexion=.394,extension=.436,deviate=.198,relative_hand=True)
            curl=.322-.209*smoother(dt,-.313,.038)+.037*o+.156*a.withdraw
        local=tr(r[j+1])@r[w]
        r[j]=soften(r[j],.043*hz)
        r[j+1]=soften(r[j+1],.043*hz)
        axis=unit(mv(r[j+1],L[w]))
        r[w]=wrist_cap(sign,axis,r[j+1]@soften(local,.045*hz),.391,.429,.199)
        fingers(r,w,sign,mix(z+.343,curl,on))
def shelter(cfg,debug=False):
    p=Shelter(**cfg)if isinstance(cfg,dict)else cfg
    a=create_shelter(p);settle7(a);trunk7(a);see7(a);feet7(a);arms7(a)
    side=-1 if p.left else 1
    a.scene=shelter_wall(p.height,a.edge,side,float(a.root[a.view.start,2]),a.low)
    a.relative=a.t[a.view]-a.t[a.view.start]
    a.events=[[name,when-a.t[a.view.start]]for name,when in a.events]
    x=fixq(from_world(a.root[a.view],{j:y[a.view]for j,y in a.r.items()}))
    if p.left:x=mirror(x)
    assert np.isfinite(x).all()
    return (x,a)if debug else x

