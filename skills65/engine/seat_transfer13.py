"""Transfer the last supporting foot off a raised rest into the first travelling stride."""
from bar_space13 import *
from scipy.ndimage import maximum_filter1d
def travel(p,side='auto'):
    # 'first' names the mounting foot; the waiting character starts
    # on the opposite side of the seat. Resolve that distinction once.
    p=expected_exit(p)
    if side not in ('auto','left','right','opposite','return'):
        raise ValueError('Unknown seat approach side')
    if side=='auto':return p
    if p.action!='both':raise ValueError('Entry side only applies to a full on-and-off action')
    reverse={'left':'right','right':'left'}
    if side=='opposite':side=reverse[p.leave]
    if side=='return':side=p.leave
    return replace(p,first=reverse[side])
def drop_path(a,drive=.85,lift=.96,descent=.78,swing=.0):
    # Each sample lives on the clock of the two floor contacts.
    u=a.u0;v=a.v;p=a.p;t=a.t;hz=a.hz
    k=1-a.stanceSide
    f=a.feet[k];g=a.wfeet[k];s=f['s']
    origin=V(s*.5*p.width,.0,a.footZ+.013*s)
    i=min(len(t)-1,round((a.step+.123)*hz))
    target=g['ank'][i]
    high=ease(p.footbar,.134,.325)
    dist=length(flat(origin-target))
    off=.227-.083*drive+swing
    # Ease away from the plank. The rear leg initially advances across
    # its front. Once clear, allow the knee to open over most of the step.
    progress=mix(smoother(u,off-.048,1.119),ease(u,off,1.021),.704)
    scoop=smoother(u,off-.045,.461+swing)*(1.-smoother(u,.49+swing,.991))
    arc=4.*progress*(1.-progress)
    point=combine(origin,target*V(1.,.0,1.),progress)
    z0=a.footZ+.097+.059
    rim=z0+.093+.027*high
    through=np.clip(rim-(origin[2]+.319*(target[2]-origin[2])),.0,.311)
    # Clear the rim of the rail before lifting the knee much farther.
    # A step returning toward the stool requires a longer sweep.
    point[:,2]+=through*scoop+.031*arc
    point[:,0]+=s*(.017*arc-.024*scoop)
    aim=smoother(u,off+.006,.968)
    yaw0=mix(s*.058,g['yaw'][i],aim)
    light=smoother(u,off-.073,off+.178)*(1.-smoother(u,off+.242,.646))
    tip=.145*light-.116*np.exp(-((u-.888)/.117)**2)
    toe=.637*tip
    height,roll=rocker(tip,toe)
    # Keep the end of the descent soft, even when the first travelling
    # heel is already well in front of the pelvis.
    start=.467-.164*descent+.48*swing
    drop=mix(ease(u,start+.065,1.029),smoother(u,start-.065,1.057),.745)
    point[:,1]=height+p.footbar*(1.-drop)+(.015+.009*high)*light*lift
    point+=mv(ry(yaw0),V(.0,.0,roll))
    force=smoother(u,off-.29,off-.083)
    release=smoother(u,.889,1.151)
    f['ank']=combine(f['ank'],combine(point,g['ank'],release),force)
    for field,sig in (('p',tip),('toe',toe),('yaw',yaw0)):
        f[field]=mix(f[field],mix(sig,g[field],release),force)
def ease_rear(a,flex=.836):
    if not flex:return
    # Reserve knee flexion through the load transition. Solve vertical
    # reach against both ankle constraints on one pelvis, smoothing the
    # correction on the way into the step, with the support foot fixed.
    j=69 if a.exit>0 else 83
    k=1-a.stanceSide
    f=a.feet[k];u=a.u0
    l1=length(L[j+1]);l2=length(L[j+2])
    hip=a.root+mv(a.r[1],L[j])
    vec=hip-f['ank']
    # The minimum bend decays as the leg lengthens toward the foothold.
    fall=mix(smoother(u,.267,1.159),ease(u,.261,1.11),.632)
    knee=(1.-fall)*1.14+.254
    z=np.sqrt(np.maximum(.027,l1**2+l2**2+2.*l1*l2*np.cos(knee)-length(flat(vec))**2))
    pay=vec[:,1]-z
    pay=np.minimum(np.maximum(.0,pay),.034)*smoother(u,.449,.756)*(1.-smoother(u,1.079,1.329))
    pad=maximum_filter1d(pay,max(1,int(.133*a.hz)),mode='nearest')
    a.root[:,1]-=smooth(pad,.066*a.hz)*flex
def step_clear(p,speed=1.17,side='auto',model=None,poles=None,learn=1.,pace=.736,carry=.0,width=-.023,offset=.402,takeoff=.974,
                drive=.85,lift=.96,descent=.78,flex=.836,step=.0,swing=1.,knee='simple',revision=True):
    p=travel(p,side)
    a=plan_steps(p,speed,offset,takeoff,lambda u:slow_first(u,pace))
    stool_body(a);stool_feet(a);stool_arms(a)
    handover(a,model,learn)
    take_foot(a,learn,width)
    if revision:drop_path(a,drive,lift,descent,step)
    else:exit_foot(a,carry)
    floats=knee=='float'
    ease_shoe(a,.92 if floats else 1.)
    learn_trunk(a,learn,.916)
    if revision:ease_rear(a,flex)
    if floats:knee_choice(a,poles,.743,'swing',.088)
    else:knee_choice(a,poles,.972,'formula',.057)
    top_free(a,(.973 if floats else .86)*swing)
    x,a=finish_steps(a)
    # Check the actual entry and exit in the fixed frame of the stool.
    if p.action=='both':
        if (x[-1,0]>0)!=(p.leave=='right') or (x[0,0]>0)!=(p.first=='left'):
            raise ValueError('Resolved exit side conflicts with world positions')
    return x,a
