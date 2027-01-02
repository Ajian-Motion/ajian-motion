"""Continuous staggered stance with an ordered toe release, stride and settle."""
from watering import *
from pressure_feet import vertical_limit
def footwork(u):
    if u.c.step in ('stagger','loaded'):
        from water_transfer import move
        return move(u)
    t=u.t;s=u.s
    z=t*0
    f=u.f
    base=f.work[0]
    u.feet=[]
    u.location=z+base;u.move=z.copy();u.direction=z.copy()
    u.shift=z.copy();u.release=z.copy()
    for ev in u.moves:
        a=(t-ev.start)/ev.span
        d=np.sign(ev.dist)
        # The mass can move before the second foot leaves, without making
        # either sole follow the pelvis during support.
        u.location+=ev.dist*smoother(a,-.174,1.18)
        u.move+=smoother(a,-.31,.24)*(1.-smoother(a,.66,1.19))
        u.direction+=d*smoother(a,-.27,.23)*(1.-smoother(a,.57,1.12))
        u.shift+=d*(-(.076 if ev.order==0 else .016)*np.exp(-((a-.115)/.167)**2)+(.072 if ev.order+1==ev.steps else .016)*np.exp(-((a-.886)/.16)**2))
        u.release+=np.exp(-((a-.5)/.242)**2)
    u.direction=smooth(np.clip(u.direction,-1.,1.),.121*HZ)
    u.move=smooth(np.minimum(1.,u.move),.117*HZ)
    u.location=smooth(u.location,.058*HZ)
    for sign in (-1,1):
        lead=sign==s
        forward=.132 if lead else -.132
        x=z+base+sign*.091;y=z.copy();lift=z.copy()
        tw=z.copy();pitch=z.copy();yaw0=s*(-.088 if lead else -.879)
        for ev in u.moves:
            v=(t-ev.start)/ev.span
            first=(ev.dist*sign>0)
            begin=.026 if first else .524
            tau=np.clip((v-begin)/(.452 if first else .424),.0,1.)
            gate=np.sin(np.pi*tau)**2
            off=smoother(tau,.029,.972)
            x+=ev.dist*off
            y+=(-.018 if first else .024)*gate
            pitch+=(.334 if lead else .482)*gate*(.745-tau)
            tw+=sign*gate*(.166 if first else .107)
            lift+=gate*(.038+.037*abs(ev.dist))
        pivot=yaw0+tw
        # Place the toe lever exactly on its supporting ground until liftoff.
        pad,offset=feet12.rocker(pitch,pitch*.61)
        anchor=V(x,z,y+forward)
        joint=anchor+V(.0,pad+lift,.0)+mv(ry(pivot),EZ)*offset[:,None]
        u.feet.append(dict(s=sign,flat=anchor,ank=joint,p=pitch,toe=pitch*.61,yaw=pivot,air=lift))
    l,r=u.feet
    u.width=np.clip((r['flat']-l['flat'])[:,0]/LEG,.057,.535)
    u.span=np.clip(s*(r['flat']-l['flat'])[:,2]/LEG,.03,.48)
def upper_axis(bend,side,heading,roll):
    # Preserve length while distributing bend and twist.
    return xyz(bend,.0,-side)@ry(heading)@xyz(.0,.0,roll)
def pose(u):
    s=u.s;b=u.b;z=u.t*0;c=u.c;t=u.t
    def get(k,lo,hi,w=.073):
        return smooth(np.clip(b[k],lo,hi),w*HZ)
    hip=s*get('hip',-.85,.17)*.947
    sh=s*get('chest',-.91,.232)
    p=get('bodyTilt',-.091,.334)
    lat=s*get('bodySide',-.184,.129)
    roll=s*get('chestRoll',-.19,.19)+lat
    life=np.sin(t*2.947+c.seed*.411)*.0041
    # Unwind toward the new line of sight during side steps.
    slide=-u.direction*s
    hip+=s*(.087-.216*slide)*u.move
    sh+=s*(.101-.177*slide)*u.move
    p+=life+.008*u.flow
    baseX=get('weightX',-.077,.058,.113)
    baseZ=get('weightZ',-.008,.171,.104)
    back=s*baseX*LEG*.83
    x=u.location+(1.-.86*u.move)*back+u.shift
    zz=(1.-.61*u.move)*(.012+baseZ*LEG*.723)-.035*slide
    # Interpolate height through double support. Skinning positions use
    # the root in metres, not a character-specific absolute hip key.
    h=.879-.008*u.flow-.057*p-.016*u.move-.010*u.release+.42*life
    # Load remains on the planted foot, but the pelvis cannot stop and
    # reaccelerate with every foot. Limit the fast lateral component.
    root=V(smooth(x,.142*HZ),smooth(h,.064*HZ),smooth(zz,.108*HZ))
    if c.step in ('stagger','loaded'):
        from water_transfer import balance
        hip,sh,root=balance(u,hip,sh,root)
    r={k:np.broadcast_to(ID,(u.n,3,3)).copy()for k in [0,*ids]}
    r[1]=upper_axis(p*.52+.011,lat*.45,hip,.22*roll)
    r[2]=upper_axis(p*1.04,lat*.94,.51*hip+.49*sh,.47*roll)
    r[3]=upper_axis(p*1.23+.032,lat*1.21,sh,.81*roll)
    for j,d in [(6,-1),(32,1)]:
        r[j]=r[3]@xyz(.0,-d*(.09 if d==s else .022),-.013*d)
    r[4]=upper_axis(p*.83+.106,lat*.54,.64*sh,roll*.4)
    r[5]=upper_axis(p+.142,lat*.45,.516*sh,roll*.3)
    a=u.a=Actor(from_world(root,r));a.heading=hip
    shift,ratio=vertical_limit(u,a,u.feet)
    # Spread the vertical allowance over both sides of the impending
    # reach. The central 2.3 sigma contains at least 97% of kernel mass.
    from scipy.ndimage import maximum_filter1d
    sigma=.103*HZ
    broad=maximum_filter1d(shift,2*int(np.ceil(2.3*sigma))+1,mode='nearest')
    u.sink=smooth(broad,sigma)*1.042;u.limit=ratio
    a.root[:,1]-=u.sink
    for i,foot in enumerate(u.feet):
        yaw=foot['yaw'];sign=foot['s']
        pole=.822*yaw+.178*hip+sign*.085
        foot['pole']=pole-hip
    feet12.solve_legs(State(h=hip,root=a.root),u.feet,a.r)
    u.torso=p;u.chest=sh;u.hip=hip
