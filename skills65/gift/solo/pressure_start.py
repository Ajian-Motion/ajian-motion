"""Optional held start and stop on the same physical timeline as the load.
Program supplies event cues. A small fit over transition residuals shapes the
torso response when force builds; release of a hand is an authoring choice.
"""
from pressure_drive import *
from am import smoother,EX,EY,EZ,L,generate,fk,dot,lin
def shape(u):
    v=np.clip(u,.0,1.);k=2*v-1.;x=16.*v*v*(1.-v)*(1.-v)
    return np.column_stack([x,x*k,x*(2*k*k-1.),x*(4*k*k*k-3*k)])
def impulse(state,phase,at):
    p=state.cmd
    if not p.impulse:return np.zeros((state.n,4))
    fwd,side=state.forward[at,2],abs(state.forward[at,0])
    speed=state.v[at]
    quick=smoother(speed,.74,1.57)
    k=np.array([1.,fwd,side,p.low,quick,phase,phase*fwd,phase*side])
    basis=k@load('impulse')['fit'].reshape(8,-1)
    # Limit the influence of ambiguous low or unmeasured pressure starts.
    weight=p.impulse*p.effort*(.63+.26*quick)
    dt=(state.t-state.t[at])
    curve=shape(dt/(1.31-.184*quick)+(.52 if phase else .203))
    return weight*(curve@basis.reshape(4,-1))
def motion(u):
    # Movement on both sides of an exchange belongs to the same leg clock.
    p=u.cmd;start,stop=p.window
    if not .236<=start or not stop<=p.seconds-.24 or stop-start<1.66:raise ValueError('supply a standing interval before and after motion')
    if p.reach and start<1.02 or p.release and p.seconds-stop<.93:raise ValueError('allow room to reach or release')
    first,last=np.searchsorted(u.t,[start,stop])
    speed=u.v
    entry=.61+.207*p.effort
    exit=.517+.178*p.effort
    travel=smoother(u.t,start,start+entry)*smoother(stop-u.t,0.,exit)
    if p.settle:
        from pressure_settle import ease_motion
        travel=ease_motion(u,speed,start,stop,entry,exit)
    first_step=smoother(u.t,start-.17,start+entry*.786)
    # As speed falls, the last supporting foot still has to come through.
    last_step=smoother(stop-u.t,-(.715 if p.release else .52),exit*.30)
    profile=first_step*last_step
    count=max(3,int(np.ceil(2.*np.trapz(u.hz*profile,u.t)-.185)))
    # End on the nearest stable two-foot configuration.
    rate=u.hz*profile
    prog=integrate(rate)
    clock0=.25 if (p.phase%1.)<.5 else .75
    factor=count*.5/prog[-1]
    u.phase=u.X[:,0]=clock0+prog*factor
    u.hz=rate*factor
    u.heading=np.interp(np.clip(u.t,start,stop),u.t,u.heading)
    u.B=ry(u.heading)
    u.vel=mv(u.B,u.forward*u.v[:,None])
    u.axis=integrate(u.vel*travel[:,None])
    u.grip=u.axis+mv(u.B,[.0,p.height,.421+.224*p.effort])
    impulse_in=impulse(u,.0,first)
    impulse_out=impulse(u,1.,last)
    hand_on=smoother(u.t,start-.931,start-.226)if p.reach else u.t*0.+1.
    hand_off=smoother(stop-u.t,-.742,-.047)if p.release else u.t*0.+1.
    hold=hand_on*hand_off
    begin=smoother(u.t,start-.931,start-.009)if p.reach else u.t*0.+1.
    end=smoother(stop-u.t,-.769,.139)if p.release else u.t*0.+1.
    u.pause=Record(first=first,last=last,wave=travel,clock=profile,at=clock0,end=u.phase[-1],
        move=begin*end,hold=hold,impulse=impulse_in+impulse_out)
def acclimate(u):
    v=u.body;p=u.cmd;w=u.pause
    if p.settle:
        from pressure_settle import schedule
        schedule(u)
    phi=w.move
    # At rest keep a little movement from the standing specialist.
    raw=generate('stand',seconds=(len(u.t)-1)/HZ,seed=479,stance=.199,stagger=.123,life=.682)
    pos,rest=fk(raw)
    w.rest=(pos,rest)
    chest=.5*(pos[7]+pos[33])-pos[1]
    angle=np.arctan2(chest[:,2],chest[:,1])
    v.pitch=v.pitch*phi+angle*(1.-phi)+.203*w.impulse[:,0]
    v.side=v.side*phi+(1.-phi)*np.arctan2(-chest[:,0],chest[:,1])
    v.twist*=phi;v.neck*=phi;v.hips*=phi;v.hipX*=phi
    v.hipY=v.hipY*phi+pos[1][:,1]/LEG*(1.-phi)+.405*w.impulse[:,1]
    v.offset+=.503*w.impulse[:,2]
    for s in (-1,1):
        part=u.part[s]
        part.reach-=.022*(1.-w.clock)*phi
def standing_root(u,y):
    p=u.cmd;w=u.pause
    return u.grip+mv(u.B,V(np.zeros(u.n),y-u.cmd.height,-.301-.203*p.effort))
def stationary_feet(u,actor,s,old,next_,event):
    p=u.cmd;w=u.pause
    t=u.t
    offset=.5 if s<0 else .0
    leading=1. if ((w.at+offset)%1.)<.5 else -1.
    front=1. if ((w.end+offset)%1.)<.5 else -1.
    z=.066+.09*p.effort
    root=actor.root
    def near(index,which):
        # A side load requires a stagger in depth rather than crossing one
        # straight ankle in front of the other. Keep the prescribed left/right
        # assignment in both representations, including the final support.
        across=u.B[index,:,0]
        lead=u.B[index,:,2]
        intent=-1. if p.pull else 1.
        right=unit(np.cross(EY,u.vel[index]))*intent
        c=np.clip(dot(across,right),-.94,1.)
        transverse=unit(across+right)
        width=.097+.037*(1.-c)
        offset=width*s*transverse+lead*(float(which)*z*max(.0,c)**1.55-.016)
        return root[index]+offset
    first=near(0,leading)
    final=near(-1,front)
    def fix(ph,y):
        y=np.where((ph<=(w.at+offset+.252))[:,None],first,y)
        y=np.where((ph>=(w.end+offset-.252))[:,None],final,y)
        y[:,1]=.0
        return y
    return fix(event-.5,old),fix(event+.5,next_)
def arms_at_rest(u,r):
    _,idle=u.pause.rest
    for i in [*range(7,25),*range(33,51)]:
        r[i]=u.B@idle[i]
def hand_cues(u,side):
    if u.cmd.settle:
        from pressure_settle import hold_range
        return hold_range(u,side)
    p=u.cmd
    edge=side*(1. if p.phase%1.<.5 else -1.)
    start,stop=p.window
    t=u.t+.036*edge
    on=(smoother(t,start-.945,start-.218) if p.reach else t*0.+1.)*(smoother(stop-t,-.739,-.071)if p.release else t*0.+1.)
    close=(smoother(t,start-.48,start-.149)if p.reach else t*0.+1.)*(smoother(stop-t,-.275,-.049)if p.release else t*0.+1.)
    touch=(smoother(t,start-.27,start-.20)if p.reach else t*0.+1.)*(smoother(stop-t,-.17,-.04)if p.release else t*0.+1.)
    return dict(on=on,close=close,touch=touch)
