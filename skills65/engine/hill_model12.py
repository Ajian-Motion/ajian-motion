"""Conditional terrain response. The features use actual support geometry,
not a terrain category or the name of a take. SI, normalized to leg length.
"""
from phase12 import *

def fields(speed,g,crosscut,turn=0.,arm=35.,gradeBefore=None,gradeAfter=None):
    v=np.clip((np.asarray(speed)-1.02)/.55,-1.52,1.87)
    e=np.clip((np.asarray(arm)-55.)/45.,-1.,1.24)
    a=np.clip(np.asarray(turn)/.551,-1.45,1.45)
    q=np.clip(np.asarray(g)/.309,-1.81,1.81)
    s=np.clip(np.asarray(crosscut)/.125,-1.29,1.29)
    values=[v*0.+1.,v,e,a,np.abs(a),a*e,v*v,v*e,e*e,abs(a)*v]
    y=abs(q);h=abs(s)
    # Grade, local support difference, and which side acts as a support.
    values+=[q,y,q*v,y*v,q*e,y*e,q*y,y*y,s,h,s*v,s*q,h*y]
    return np.stack(np.broadcast_arrays(*values),axis=-1)
@lru_cache(1)
def weights():
    with np.load(model_folder()/'M6/terrain.npz',allow_pickle=False)as a:return dict(a)
def response(speed,grade,crosscut,turn=0.,arm=35.,absolute=False):
    table=weights()
    v=fields(speed,grade,crosscut,turn,arm)
    if not absolute:v[...,:10]=0.
    fields0=v@table['beta']
    return {key:fields0[...,k]for k,key in enumerate(table['labels'])}


@lru_cache(1)
def patterns():
    with np.load(model_folder()/'M6/wave.npz',allow_pickle=False)as f:return dict(f)
def interpolate_steps(a):
    tab=patterns()
    k=tab['keys'].tolist()
    s=a.support;step=a.step_clock
    speed=sample(a.t,a.v,s['time'])
    v=fields(speed,s['g'],s['high'],s['turn'],35.+53.*a.p.arms_in)
    x=v[:,[0,1,2,3,4,5,6,8,10,11,12,13,14,15,18,19,20,21,22]]
    # Retain only the change associated with the new support geometry;
    # the participant's own cadence and upper-body style supply neutral.
    slopes=np.einsum('im,mjk->ijk',x[:,8:],tab['coef'][8:])
    odd=[k.index(j)for j in ('hip','chest','pelvisR','shoulderR','side','cervical')]
    slopes[:,:,odd]*=s['side'][:,None,None]
    left=s['side']<0
    swap=[k.index(('l' if j[0]=='r'else 'r')+j[1:]) if j[0]in 'rl'else i for i,j in enumerate(k)]
    slopes[left]=slopes[left][:,:,swap]
    # Match the *passage* of the unweighted foot, not the first heel strike.
    u=step-.531-s['id'][0]
    ix=np.floor(u).astype(int);progress=u-ix
    def at(i,fraction):
        c=(fraction+1.)*.5*(len(tab['s'])-1)
        j=np.clip(np.floor(c).astype(int),0,len(tab['s'])-2)
        return mix(slopes[i,j],slopes[i,j+1],(c-j)[:,None])
    gate=.5-.5*np.cos(progress*PI)
    w=mix(at(ix,progress),at(ix+1,progress-1.),gate[:,None])
    return dict(zip(k,(smooth(w,.047*a.p.hz)*a.p.adaptive*a.p.coordination).T))

def coordinate(a):
    """Recouple the phases of the two arms, pelvis and shoulder axis."""
    w=a.hill_wave=interpolate_steps(a)
    p=a.p
    g=a.baseGrade;hz=p.hz
    grip=a.care*p.adaptive*p.coordination
    g_up=ease(g,.02,.27)
    g_down=ease(-g,.045,.39)
    # Only transport a bounded portion of lateral predictions; arm opening
    # did not consistently improve on the independent development families.
    bend=w['pitch']
    a.extra_roll+=w['pelvisR']*.955
    a.tilt_corr+=w['shoulderR']*1.24
    a.extra_side+=w['side']*.77
    a.extra_yaw+=w['hip']*.706
    a.pose_lead+=w['chest']*1.32
    a.eyes+=.14*a.shift(w['gaze'],.181)
    # Descending fast and descending steeply require distinct weight
    # distribution. Head attention can remain down even as the hips sit back.
    corrected=.37*limit(bend,-.158,.352)
    corrected-=p.adaptive*p.coordination*RAD*(6.18*g_down+.35*g_up)
    corrected=corrected+1.093*(bend-smooth(bend,hz*.26))
    a.extra_lean+=corrected
    a.add_hip_pitch+=corrected*.46
    for s in (-1,1):
        side='r'if s>0 else 'l'
        other='l'if s>0 else 'r'
        def part(name):
            r=w[side+name];l=w[other+name]
            return (r+l)*.5,(r-l)*.5
        low,swing=part('arm')
        low_f,motion=part('fore')
        # Averaging a family reduces its range. Restore inter-arm contrast
        # while leaving forward and return strokes on the same impulse.
        boost=1.37+.222*g_up
        k=side+'_'
        a.y[k+'up_arm']+=.595*low+boost*swing
        a.y[k+'fore']+=.447*low_f+1.174*motion+.023*grip
        a.y[k+'out_fore']+=.50*w[side+'spread']
        # Preserve hand/thigh space through the broad backward arc.
        a.y[k+'out_arm']+=grip*.029



@lru_cache(1)
def scales():
    with np.load(model_folder()/'M6/strength.npz',allow_pickle=False) as z:return dict(z)
def energy(a):
    """Preserve individual-step excursions that would average out of phase."""
    z=scales();hz=a.p.hz;y=a.y
    support=a.support
    g=a.baseGrade;bias=a.care
    r=np.abs(support['high'])
    uneven=np.interp(a.step_clock,support['id']+.356,r)
    b=smooth(ease(uneven,.021,z['center'][3,2]),.23*hz)
    up=ease(g,.02,z['center'][1,1])
    down=ease(-g,.02,-z['center'][2,1])
    weights=np.stack([(1.-up-down)*(1-b),up*(1-b),down*(1-b),b],1)
    def predict(name):
        j=z['labels'].tolist().index(name)
        return weights@z['values'][:,j],weights@z['means'][:,j]
    full=(120./np.median(a.cad))*hz
    weight=smooth(np.maximum(bias,.71*b),hz*.139)*a.p.adaptive*a.p.coordination*a.p.energy
    def adjust(x,name,relative=1.,target=1.,bias=0.):
        wanted,mean=predict(name)
        anchor=smooth(x,.368*full)
        wave=x-anchor
        amplitude=2.72*np.sqrt(smooth(wave*wave,full*.316)+1e-7)
        jitter=limit((wanted*target)/np.maximum(amplitude,.015),.77,2.16,.091)
        return (wave*relative*(jitter-1.)+bias*limit(mean-anchor,-.092,.092,.018))*weight
    a.extra_roll=a.extra_roll+adjust(a.extra_roll+y['hip_roll'],'pelvisR',.815)
    a.tilt_corr=a.tilt_corr+adjust(y['chest_roll']+a.tilt_corr,'shoulderR',.79,1.12)
    a.extra_side=a.extra_side+adjust(a.extra_side+y['side_bend']*.84,'side',.77)
    # Use the basic gait's own hip lead at slow speeds.
    a.pose_lead=a.pose_lead+adjust(a.pose_lead+y['chest_yaw'],'chest',.895,1.174)
    pitch0=y['pitch']*.73+.029+a.extra_lean
    k=adjust(pitch0,'pitch',.72,1.0,.386)
    a.extra_lean=a.extra_lean+k
    a.add_hip_pitch=a.add_hip_pitch+k*.41
    for s in ('r_','l_'):
        z0='up_arm';front=y[s+z0];low=y[s+'fore']
        y[s+z0]=front+adjust(front,'rarm',.758,1.155,.189)
        y[s+'fore']=low+adjust(low,'rfore',.683,1.08,.214)

