"""Short sidesteps in a staggered work stance. Front step in the free
direction, preparatory step of the trailing foot if moving into a held load.
Timing is parameterised by travel, not a sampled source timeline.
"""
from watering import *
from control import phase
def groups(u):
    for i in range(len(u.at)-1):
        a=[m for m in u.moves if m.i==i]
        if not a:continue
        width=a[0].dist
        start,end=a[0].start,a[-1].end
        n=len(a)
        side=width*u.s>0.
        unit_t=(end-start)/(2*n+.795)
        size=abs(width)
        marks=[];elapsed=start
        def add(front,dist,fwd,turn,high,span):
            nonlocal elapsed
            middle=elapsed+.5*span*unit_t
            marks.append(State(front=front,dx=dist,dz=fwd,yaw=turn*u.s,h=high,
                t=middle,a=elapsed,b=elapsed+span*unit_t))
            elapsed+=span*unit_t
        if side:
            z=.104+.044*np.clip(size/.41,.0,1.)
            add(False,-u.s*.013,z,.396,.027,.795)
            for j in range(n):
                add(True,width,.0,.0,.052,1.025)
                endstep=j==n-1
                add(False,width+(.013*u.s if j==0 else .0),-z if endstep else .0,
                    -.396 if endstep else .0,.046,.975)
        else:
            # Lead toe turns with the pelvis, the free foot passes behind,
            # then the leading sole returns to its working direction.
            travel=.741*width
            turn=.367+.174*np.clip(size/.42,.0,1.)
            add(True,travel,.039,-turn,.034,1.)
            for j in range(n):
                add(False,width,.0,.0,.072,1.)
                if j<n-1:add(True,width,.0,.0,.052,1.)
            add(True,width-travel,-.039,turn,.021,.795)
        assert abs(elapsed-end)<1.e-6
        yield State(i=i,start=start,end=end,dist=width*n,sign=np.sign(width),toward=side,events=marks)
def move(u):
    t=u.t;s=u.s
    z=t*0.
    u.steps=list(groups(u))
    u.feet=[];base=u.f.work[0]
    u.direction=z.copy();u.move=z.copy();u.release=z.copy();u.shift=z.copy()
    u.depth=z.copy();u.yield0=z.copy()
    for k in u.steps:
        v=(t-k.start)/(k.end-k.start);d=k.sign
        active=phase(t,k.start+.201,k.end-.248,rise=.446,fall=.453)
        u.move+=active
        u.direction+=active*d
        u.release+=active*.51
        for j,b in enumerate(k.events):
            span=np.clip(.485*(b.b-b.a),.199,.399)
            pres=np.exp(-((t-b.t+.029)/span)**2)
            other= -1 if b.front else 1
            u.depth+=other*(.055 if u.c.step=='loaded'else .082)*pres
            u.shift+=other*.042*s*pres
        if not k.toward:
            u.yield0+=phase(t,k.events[0].t,k.events[-1].a,rise=.458,fall=.648)
    for sign in [-1,1]:
        front=sign==s
        x=z+base+sign*.065
        forward=z+(.141 if front else -.136)
        pitch=z+(.012 if front else .171)
        # Foot vectors already contain some natural outward rotation.
        yaw=z+s*(-.25 if front else -.748)
        air=z.copy()
        for k in u.steps:
            for j,b in enumerate(k.events):
                if b.front!=front:continue
                tau=np.clip((t-b.a)/(b.b-b.a),.0,1.)
                step=smoother(tau,.0,1.)
                raised=np.sin(np.pi*tau)**2
                x+=b.dx*step
                forward+=b.dz*step
                if front:
                    forward+=.011*raised
                else:forward-=.012*raised
                yaw+=b.yaw*step
                if k.toward and front:yaw+=s*.314*raised
                if k.toward and not front:
                    if j==0:pitch-=.16*step
                    elif j==len(k.events)-1:pitch+=.16*step
                # Rear toe rolls first, before the foot changes its position.
                pitch+=raised*(.264 if front else .461)*(.768-tau)
                loft=b.h
                if u.c.step=='loaded':
                    loft=min(loft,.022+.06*min(.37,np.hypot(b.dx,b.dz)))
                    if not front:loft*=.773
                air+=raised*loft
            if not k.toward and not front:
                pitch-=.148*phase(t,k.start+.069,k.events[0].b,rise=.401,fall=.482)
        toe=pitch*.433
        pad,offset=feet12.rocker(pitch,toe)
        anchor=V(x,z,forward)
        ankle=anchor+V(.0,pad+air,.0)+mv(ry(yaw),EZ)*offset[:,None]
        u.feet.append(dict(s=sign,flat=anchor,ank=ankle,p=pitch,toe=toe,yaw=yaw,air=air))
    left,right=u.feet
    step=right['flat']-left['flat']
    u.span=np.clip(step[:,2]*s/LEG,.065,.391)
    # Keep this input in the training range. Use bearing, not a negative
    # foot width, for the independent below-the-waist crossing movement.
    u.width=np.clip(step[:,0]/LEG,.079,.472)
    u.location=smooth(.5*(left['flat']+right['flat'])[:,0],.13*HZ)
def balance(u,hip,shoulder,root):
    s=u.s;t=u.t
    x=root[:,0].copy()
    # Alternate the loaded foot, carrying the turn through the pelvis.
    desired=-s*(.641+.313*u.yield0-.39*np.maximum(.0,s*u.direction))
    hip+=.722*u.move*(desired-hip)
    shoulder+=.47*u.move*(desired*.65-shoulder)
    root[:,0]=smooth(x,.023*HZ)
    root[:,2]=smooth(root[:,2]+u.depth-.034*u.yield0,.091*HZ)
    if u.c.step=='loaded':
        # Measured transfer events led the hand and initial pelvis drop.
        # Keep most of the weight on the stance limb. Soften the short
        # additional lift with a pre-load rather than a full squat.
        adjustment=u.move*.014
        for step in u.steps:
            a=step.events[0]
            next0=step.events[1]
            pin=next0.t if step.toward else a.t
            window=max(.29,.83*(a.b-a.a))
            pulse=np.exp(-((t-pin+.066)/window)**2)
            adjustment+=.015*pulse
            for b in step.events[1:]:
                gauge=np.exp(-((t-b.b+.012)/.167)**2)
                adjustment+=.0052*gauge
        root[:,1]-=smooth(adjustment,.074*HZ)
        root[:,0]=smooth(x,.091*HZ)
        root[:,2]=smooth(root[:,2],.071*HZ)
    else:root[:,1]+=.012*u.move
    return hip,shoulder,root
