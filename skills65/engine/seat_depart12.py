"""Turn from sitting into an outgoing step. The first active foot is the
side towards the exit. The opposite foot becomes the first walking swing."""
from stations12 import *
from chair_field12 import model_folder,lru_cache,phase_terms
@lru_cache(1)
def preparation_model():
    with np.load(model_folder()/'I5/prepare.npz',allow_pickle=False)as u:return dict(u)
def setup_turn(cfg):
    if cfg.end!='walk' or cfg.departure=='forward':return 0.
    v=abs(cfg.exit)
    need=v>=(28. if cfg.departure=='side'else 57.)
    if not need:return 0.
    return float(np.sign(cfg.exit)*min(.816*v,80.81)*RAD)
def prepare_pop(x,degrees):
    m=preparation_model();z=(np.clip(degrees,60.,127.)-91.)/42.
    u=(x-m['range'][0])/np.ptp(m['range'])
    y=phase_terms(np.clip(u,.0,1.),m['weight'].shape[1])@np.tensordot([1.,z,z*z],m['weight'],axes=1)
    return dict(zip(m['keys'].tolist(),y.T))
def start_open(a,delta):
    a.diverted=bool(delta)
    a.lead=a.zero
    a.backlag=a.zero
    a.outcue=a.zero
    a.outdelta=delta
    if not delta:return
    p=a.p;deg=abs(p.exit);sgn=np.sign(delta)
    assert sgn==-a.swing
    # Short rests still have to leave time for a foot to clear the floor.
    dt=(.69+.31*a.ut/.50)
    sec=(a.t-a.rise)/dt
    pad=max(1.,1.222/(a.rise-a.sit-.82*a.dt))
    sec=np.where(sec<.0,sec*pad,sec)
    data=prepare_pop(sec,deg)
    a.outdata=data
    t=a.t
    s=int(sgn>0)
    side=a.feet[s];remainder=a.feet[1-s]
    # Turn the departure course as a rigid frame. The anchor below the
    # near foot is shared between the seated move and the first stride.
    target=p.exit*RAD
    az=limit(delta*1.06,-1.53,1.53,.02)
    beta=(1.-smoother(sec,.059,.494))
    phase=mix(np.clip(data['pelvis']*1.235,.0,1.),1.,1.-beta)
    phase=phase*smoother(sec,-1.243,-.714)
    # A wide bench leaves no space below the thigh for a seated pivot.
    # Open towards its front edge first and finish turning as weight leaves.
    broad=p.style in ('bench','sofa')
    phase=phase*(.605+.395*smoother(sec,-.427,.256)) if broad else phase
    azimuth=smooth(phase*delta,a.hz*.068)
    # Help the shoulder and gaze start slightly ahead of the pelvis.
    a.outcue=cue=smoother(sec,-1.436,-.716)*(1.-smoother(sec,.311,.824))
    a.lead=limit(target*data['head']-a.h-azimuth,-1.031,1.031,.07)*cue
    a.backlag=limit(target*data['chest']-a.h-azimuth,-.177,.215,.028)*cue
    a.h=a.h+azimuth
    a.axes=ry(a.h)
    a.turnFrame=ry(azimuth)
    for j,w in list(a.pre.items()):
        if j!=0:a.r[j]=a.pre[j]=a.turnFrame@w
    k=int(round((a.rise-.418)*a.hz))
    side_mark=side['ank'][k].copy()
    other_mark=remainder['ank'][k].copy()
    front=a.depth
    zready=front-.108-.134*ease(deg,49.,107.)
    # Shift the foot forward to clear the front edge of a wide bench.
    if broad:zready=max(zready,.363+.05*ease(deg,87.,112.))
    if p.style=='box':zready=max(zready,.255)
    zready=max(zready,.107)
    wide=(.31+.17*p.width+.034*ease(deg,83.,124.))*(.7+.30*ease(deg,27.,67.))
    if broad:wide*=.868
    xready=sgn*wide
    goal=a.chair+V(xready,0.,zready)
    goal[1]=side_mark[1]
    total=ry(delta)
    center=goal-total@(side_mark-a.st)
    prepared=mv(total,a.root-a.st)+center
    a.outcenter=center
    a.outroot=prepared
    a.entryroot=a.root.copy()
    a.root=combine(a.root,prepared,smoother(sec,-.543,.408))
    a.outsec=sec
    # Lift and open the leading foot while the pelvis remains supported.
    # The target follows from seat dimensions, not a stored foot trace.
    progress=smoother(sec,-1.072-.121*ease(deg,92.,120.),-.347)
    start=side['ank'].copy()
    anchor=mv(total,start-a.st)+center
    through=4.*progress*(1.-progress)
    trans=combine(start,anchor,progress)
    trans+=V(sgn*.055*through,.001*through,.052*through)
    side['yaw']+=delta*progress
    if broad:
        # Guide the raised knee forward before turning away.
        side['pole']-=sgn*.337*progress*(1.-smoother(sec,-.327,.197))
    h0,z0=rocker(side['p'],side['toe'])
    side['p']+=through*(-.121+.042*progress)
    side['toe']-=.06*through
    h1,z1=rocker(side['p'],side['toe'])
    side['ank']=trans+EY*(h1-h0+through*.043)[:,None]
    side['lock']*=1.-ease(through,.031,.322)
    side['lift']+=through*.043
    # The far foot remains planted until its swing. Rotate the walk-in
    # anchor only while airborne. Its own learned step takes over at contact.
    m=1.-smoother(t,a.depart+.013,a.step-.039)
    old=remainder['ank'].copy()
    dest=mv(total,old-a.st)+center
    offset=other_mark-(total@(other_mark-a.st)+center)
    stretch=dest+m[:,None]*offset
    active=smoother(sec,-.332,-.071)
    remainder['ank']=combine(old,stretch,active)
    remainder['yaw']+=delta*(1.-m)
    # The departing heel unloads just before the longer first step.
    # Preserve the toe as the pivot until the support has peeled off.
    ds=a.step-a.depart
    phase2=(t-a.depart)/ds
    lift=smoother(phase2,-.073,.179)*(1.-smoother(phase2,.223,.494))
    foot=remainder
    h0,z0=rocker(foot['p'],foot['toe'])
    foot['p']+=.164*lift
    foot['toe']+=.052*lift
    h1,z1=rocker(foot['p'],foot['toe'])
    heel=mv(ry(foot['yaw']),V(.0,h1-h0,z1-z0))
    # Open up the passing lane for the free foot in a tight turn.
    transit=4.*m*(1.-m)
    spread=(.041+.039*ease(deg,84.,120.))*(1.-ease(p.width,.183,.281))
    shift=mv(ry(az),V(-sgn*spread*transit,.0,.0))
    foot['ank']+=heel+EY*(lift*.0098)[:,None]+shift
    foot['lift']+=lift*.0098
    foot['lock']*=1.-ease(lift,.022,.42)
    # Bring the guiding knee around more gradually than the ankle.
    a.outstep=progress
    a.opening=round(float(a.t[np.argmax(progress>.5)]),4)
def prepared_root(a,sag):
    if not a.diverted:return
    z=a.outsec
    side=np.sign(a.outdelta)
    # Lateral weight passes the projected foot line as the seat unloads.
    gate=smoother(z,-.874,-.226)
    actual=a.outroot
    v=a.outdata['dx']
    expected=a.outcenter[0]-a.chair[0]
    travel=limit(v/(abs(expected)+.009),-.135,1.,.041)
    side_w=mix(1.-sag,travel,.48)
    side_w=mix(side_w,1.,smoother(z,.15,.474))
    side_w+=.042*np.exp(-((z-.145)/.26)**2)
    side_w=mix(side_w,1.,smoother(z,.272,.527))
    w=1.-sag
    x=mix(a.chair[0],actual[:,0],side_w)
    y=mix(a.chair[2],actual[:,2],w)
    x+=-.016*side*np.exp(-((z+.642)/.321)**2)
    a.root[:,0]=mix(a.root[:,0],x,smoother(z,-1.163,-.46))
    a.root[:,2]=mix(a.root[:,2],y,gate)

