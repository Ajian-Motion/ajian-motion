"""S1. Take-off and impact share a clock with the surrounding gait.
This is an instruction-driven generator. No lookup, concatenation of stored
clips, per-task target pose tables or source labels are used at runtime.
"""
from action12 import *
from air_model12 import lift,landing
from rest12 import standing,Idle
from blocks12 import ledges

@dataclass
class Jump:
    action:str='spring'
    height:float=.192
    drop:float=0.
    speed:float=3.71
    exit_speed:float=0.
    advance:float=.0
    stride:float=.0
    before:float=1.39
    after:float=1.65
    stance:float=.215
    stagger:float=.022
    arm:float=1.
    style:str='lift'
    energy:float=1.
    heading:float=0.
    left:bool=False
    life:float=.88
    seed:int=613
    hz:int=60
    def closed(self):
        assert self.action in ['spring','stride','drop']
        assert 24<=self.hz<=144 and .0<=self.life<=1.48
        assert .775<=self.before<19. and .91<=self.after<19.
        assert .71<=self.arm<=1.26 and .64<=self.energy<=1.32
        if self.action=='spring':
            assert self.style in ['lift','brush'] and .072<=self.height<=.349 and self.drop==0.
            assert .16<=self.stance<=.287 and abs(self.stagger)<=.058
            assert abs(self.advance)<=.345
        else:
            assert 2.05<=self.speed<=5.65
            assert self.exit_speed==0. or 1.97<=self.exit_speed<=5.65
            if self.action=='stride':assert .077<=self.height<=.419 and 0.<=self.drop<=1.24
            else:assert .18<=self.drop<=1.546
        return self

def timebase(p,flight):
    n0=round(p.before*p.hz);n=round(flight*p.hz);n1=round(p.after*p.hz)
    t=np.arange(-n0,n+n1+1)/p.hz
    return t,n/p.hz,n0,n0+n

def flight_z(t,d,distance):
    # Feet are fixed before and after. During flight move with the pelvis,
    # easing the relative lag at push-off and the reach at contact.
    x=t/d;z=np.clip(x,0.,1.)
    return distance*(smoother(z)*.411+z*.589)
def spring(p):
    t,d,i,j=timebase(p,2.*np.sqrt(2*p.height/9.81))
    hz=p.hz;n=len(t)
    seed=np.random.default_rng(p.seed)
    base=standing(Idle(seconds=(n-1)/hz,hz=hz,stance=p.stance,stagger=p.stagger,seed=p.seed,
         support=-.021,life=p.life,transfer=((0.,-.023),(t.max()*.25+.09,-.004),((n-1)/hz-.46,.014),((n-1)/hz,.012))))
    pos,old=fk(base)
    ext=p.advance
    v=ext/d
    gain=np.clip((p.height-.075)/.265,0.,1.)
    urge=np.clip(p.energy*(.77+.462*gain),.596,1.455)
    crouch=.159+.108*gain+.026*abs(v)
    catch=.134+.077*gain+.012*abs(v)
    prep=-.174-.027*gain
    touch=d+.132+.038*gain
    asym=p.life*seed.normal(0.,.012)
    u=np.interp(t,[-.46,0,d,d+.49],[-1.,0.,1.,2.])
    pat=lift('spring',u,abs(v),0.,p.height)
    # Standing limb timing follows the joint fit. A free arm countermovement
    # is chosen separately, without transferring a ball throw.
    weight=smoother(t,-.693,-.241)*(1.-smoother(t,touch+.174,touch+.65))
    knee0=(pat['r_knee']+pat['l_knee'])*.5
    lean0=limit(knee0*.313,.0,.522)
    kn=lambda *pairs:knot(t,*pairs,soft=.024,hz=hz)
    lean=kn((-.65,.02),(prep-.039,.526*urge),(.0,.067),(.36*d,-.047),(.841*d,.037),(touch+.014,.408*urge),
            (touch+.332,.041),(touch+.519,-.008),(touch+.806,.022))
    lean+=.127*(lean0-smooth(lean0,.156*hz))*weight
    pitch=lean+.047+.047*v
    hip=pitch*.511-.054
    look=kn((-.65,.04),(prep-.097,.143),(-.045,-.098),(.32*d,-.171),(.85*d,.09),(touch,.208),(touch+.41,.021))
    sw=asym+.009*np.sin(t*4.3+.17)
    h=t*0.
    r=spine(h,pitch,hip,hip_yaw=.46*sw,twist=-1.64*sw,hip_roll=pat['hip_roll']*.347,
            shoulders=sw,side=sw*.75,view=look,head_roll=sw*1.08)
    for side in (-1,1):
        # An arm leads the other slightly on the way up. They recover
        # unequally as weight settles without changing the double stance.
        lag=side*(.013+.018*asym+.011*sw+.0085*p.life*ease(t,.51*d,touch+.13))
        g=t+lag
        ctrl=lambda *pairs:knot(g,*pairs,soft=.029,hz=hz)
        if p.style=='brush':
            up=ctrl((-.63,-.06),(prep-.126,1.16),(prep+.019,1.07),(-.028,-.22),(.296*d,-.55),
                    (.72*d,-.38),(touch,.53),(touch+.337,-.17),(touch+.606,-.045))
            bend=ctrl((-.62,.37),(prep-.094,.46),(.0,.186),(.69*d,.165),(touch,.485),(touch+.46,.337))
        else:
            up=ctrl((-.68,-.08),(-.477,.095),(prep-.033,-.838*urge),(-.104,-.338),(.0,.616+.41*gain),
                     (d*.35,1.338+.499*gain),(d*.79,1.051+.262*gain),(touch+.054,-.602*urge),
                     (touch+.281,.086),(touch+.477,-.15),(touch+.681,-.071))
            bend=ctrl((-.55,.403),(prep-.063,.318),(-.074,.651),(.11*d,.671),(.49*d,.347),
                     (d,.41),(touch,.568),(touch+.358,.34))
        up=up*p.arm+.041*p.life*side*np.sin(6.8*t+.16)*(.45+.55*ease(t,d-.09,touch+.25))
        fore=up+bend+.084*np.sin(g*8.4-.29)*p.life
        width=ctrl((-.64,.198),(prep,.285),(.20*d,.218),(.51*d,.302),(d,.325),(touch,.315),(touch+.424,.189))
        width+=.023*np.exp(-((up+.16)/.56)**2)
        we=width*.566+.011*side
        upper,lower=span(side,up,fore,width,we)
        rise=ease(up,.44,1.856)
        arm_vectors(r,side,h,upper,lower,-.022+.088*np.sin(.24+t*6.9),.015+.135*rise,
              .282+.083*np.cos(t*7.7),.19*np.sin(up),.196*rise)
    for k in r:r[k]=combine_rot(old[k],r[k],weight)
    r[0]=old[0]
    # Compression and takeoff are interdependent. Use measured neutral bend
    # and the amount of requested momentum to set the hips above the planted feet.
    crouch=.52*crouch+.48*(.898-np.interp(prep,t,pat['height']))+.018*gain
    y0=.932+.012*gain
    y1=.914+.006*gain
    vy=.5*9.81*d+(y1-y0)/d
    end=vy-9.81*d
    base_y=pos[1][:,1]
    y=hermite(t,[-.66,-.496,prep,.0,d,touch,touch+.337,touch+.54,touch+.77],
          [.898,.912,.896-crouch,y0,y1,.896-catch,.902,.891,.90],
          [0.,.0,0.,vy,end,0.,.0,0.,0.])
    # Make the return to neutral respect this stance width and the
    # retargeted ankle length. Do not use the toe-off height at rest.
    y-=.014*np.exp(-((t+.46)/.204)**2)+.015*np.exp(-((t-touch-.356)/.142)**2)
    y=mix(base_y,y,weight)
    f=t/d
    # Sagittal acceleration starts at the pelvis before the supporting toes lift.
    z=hermite(t,[-.637,-.411,prep-.016,.0,d,touch,touch+.36,touch+.678],
          [.0,-.01,-.118*urge+.028*v,.020,ext+.020,ext+.047*v-.082*urge,ext+.013,ext],
          [0.,-.143,.0,v,v,.0,0.,.0])
    z=mix(pos[1][:,2]+ext*ease(f,.0,1.),z,weight)
    x=mix(pos[1][:,0],pat['sway']*.37+.0021*np.sin(t*7.1)+asym*.27,weight)
    root=V(x,y,z)
    feet=[];u0=np.clip(f,0.,1.)
    for s,joint in ((-1,71),(1,85)):
        pivot=old[joint][i]
        yaw0=np.full(n,yaw(pivot@EZ))
        leg0=name(s)
        toeoff=kn((-.19,.0),(-.082,.105),(.0,.568),(.194*d,.604),(.742*d,.49),
                  (d,.371),(d+.082,.033),(touch+.086,.0))
        q=limit(pat[leg0+'footp'],.116,.777)
        tangle=mix(toeoff,q,.395*ease(f,-.115,.148)*(1.-ease(f,.741,1.115)))
        bangle=tangle*kn((-.26,.01),(-.08,.0),(.0,.185),(d*.184,1.),(d*.742,.97),(d,.286),(touch,.034),(touch+.11,1.))
        sole,rot=rocker(tangle,bangle)
        start=pos[joint][i].copy()
        anchor=np.broadcast_to(start,(n,3)).copy()
        anchor[:,2]+=smooth(flight_z(t,d,ext),hz*.018)
        contact=anchor+mv(ry(yaw0),V(0.,0.,rot))
        contact[:,1]=sole
        # Relative ankle height is fitted on the airborne portion. Keep
        # approach roll-off and landing roll-in outside the free phase.
        floor=(np.maximum(.0,4.*u0*(1.-u0)))
        knee=limit(pat[leg0+'knee'],.129,.655)
        swing=pat[leg0+'alpha']
        along=swing-.056+np.sin(PI*u0)*(-.119*urge+.059*s)
        release=smoother(u0,.0,.366)*(1.-smoother(u0,.65,1.))
        contact[:,2]+=np.sin(along)*LEG*release*.615
        contact[:,0]+=release*(.014*s+.35*asym)
        # Infer a smooth changing free knee first, preserving both toe
        # contacts at the two limits. With the actual 3-D horizontal offset
        # this avoids a spurious second bend when the legs pass one another.
        hip_pos=position_of_hip(root,r,s)
        dd=length(flat(contact-hip_pos))**2
        dl=length(L[joint-1]);dr=length(L[joint])
        delayed=.052*np.sin(PI*u0)*ease(knee,.04,.42)
        swing=smooth(knee+delayed+.054+.04*urge,hz*.057)
        desired=dl*dl+dr*dr+2.*dl*dr*np.cos(swing)
        target_y=hip_pos[:,1]-np.sqrt(np.maximum(.004,desired-dd))
        gap=target_y-sole
        # Smooth the unilateral limit over toe-off. Ankle and hip pay a
        # small shared amount while the foot rolls across the forefoot.
        lift_y=smooth(.0033*np.logaddexp(0.,gap/.0033),hz*.029)
        lift_y+=smooth(.005*np.logaddexp(0.,((gap-lift_y)-.009)/.005),hz*.018)
        # Knee motion during loading is produced by lowering the pelvis.
        # The unweighted limb model must not manufacture an extra hop.
        lift_y*=smoother(t,-.069,-.016)*(1.-smoother(t,d+.013,d+.077))
        contact[:,1]+=lift_y
        target=pos[joint].copy();target[:,2]+=ext*ease(f,.0,1.)
        ank=combine(target,contact,weight)
        pole=s*(.131+.063*ease(lean0,.064,.43))+.017*np.sin(t*4.6+.15*s)
        feet.append(dict(ank=ank,pole=pole,p=tangle,toe=bangle,s=s,yaw=yaw0,lift=lift_y))
    paid=legs_from_anchors(root,r,feet,hz,.151,.045)
    out=fixq(from_world(root,r))
    a=SimpleNamespace(t=t-t[0],dt=1./hz,i=i,j=j,d=d,p=p,weight=weight,root=root,feet=feet,world=r,settle=paid,
                      onset=-t[0],landing=d-t[0],scene=ledges([], [0.], -2.5,2.65,width=3.84,name='起跳区'))
    return out,a

def jump(config,debug=False):
    if isinstance(config,dict):config=Jump(**config)
    p=config.closed()
    if p.action=='spring':
        x,a=spring(p)
    else:
        from running_jump12 import takeoff
        x,a=takeoff(p)
    if p.left:x=mirror(x)
    if p.heading:x=orient_world(x,p.heading)
    assert np.isfinite(x).all() and x.shape[1]==207
    return (x,a)if debug else x
