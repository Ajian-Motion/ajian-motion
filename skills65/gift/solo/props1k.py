"""Procedural props for the motion collection. No mesh files required."""
from assembly import *
from dataclasses import asdict
from furniture import table,tiled
from am import place_parts,stand_object,cylinder
from wheels import draw_wheels
def head_parts(c):
    return [rod([0.,-.083,.0],[0.,c.shaft,.0],.013,OAK),
        rod([.0,-.074,.0],[.0,.056,.0],.015,PINE),
        rod([.0,c.shaft-.047,0.],[.0,c.shaft-.035,.0],.0145,GOLD),
        box([.0,c.shaft,0.],[.047,.048,c.face*1.57],IRON),
        rod([.0,c.shaft,c.face*.75],[.0,c.shaft,c.face],.023,STEEL),
        box([.0,c.shaft+.008,-c.face*.874],[.039,.02,c.face*.245],IRON)]

def hammer(q,body=False):
    u=q.control;c=q.c
    sc=Stage('木工作业',Actor(q.body),scene=tiled('木工作业',-1.5,1.87,3.37))
    if not body:
        if u.bench:sc.put(table(1.27,.563,u.mark[1]-c.depth-.027),np.array([.015,.0,.472])+getattr(u,'footing',np.zeros(3)))
        panel_y=q.control.mark[1]-c.depth-.005
        if u.flat:
            width=.328 if u.bench else .639
            top=panel_y
            block=.022 if u.bench else top
            centerX=u.mark[0]if u.bench else getattr(u,'footing',np.zeros(3))[0]+.075*c.hand
            sc.put([box([centerX,top-.5*block,q.control.mark[2]-(.0 if u.bench else .026)],[width,block,.254 if u.bench else .335],SAND)])
        else:
            level=u.mark[2]+c.depth+.006
            sc.put([box([.0,.955,level+.054],[1.74,1.91,.108],OAK),
                box([.0,u.mark[1],level+.002],[1.74,.334,.014],SAND)])
        R=np.broadcast_to(u.plane,(len(q.body),3,3))
        sc.add('木销',Rigid(q.target,R),[rod([0.,0.,0.],[0.,0.,.145],.0146,GOLD)])
        sc.add('木工锤',q.tool,head_parts(q.c))
    sc.labels(('准备',.44),*[('落锤'+str(k+1),float(t))for k,t in enumerate(u.hits)],('收锤',float(u.hits[-1]+.362)))
    return sc
def shovel_parts(c):
    d=c.handle
    # Thin lip, spine and sidewalls. Local +Y goes from the rear grip to the lip.
    parts=[rod([.0,.082 if c.grip=='cross'else -.052,.0],[.0,d-.107,.0],.017,OAK),
           rod([.0,c.spacing-.077,.0],[.0,c.spacing+.077,.0],.021,PINE),
           box([.0,d-.117,.0],[.249,.23,.018],IRON),
           box([.0,d-.019,.0],[.251,.038,.016],STEEL),
           rod([.0,d-.306,.0],[.0,d-.052,.0],.022,STEEL),
           rod([.0,d-.309,.0],[.0,d-.29,.0],.023,JADE)]
    if c.grip=='cross':
        parts.append(rod([-.08,.0,.0],[.08,.0,.0],.017,INK))
        for s in (-1,1):parts.append(rod([.069*s,.0,.0],[.0,.109,.0],.011,STEEL))
    else:parts.append(rod([.0,-.057,.0],[.0,.056,.0],.02,INK))
    for s in (-1,1):parts.append(box([.116*s,d-.152,-.022],[.014,.157,.051],STEEL))
    return parts
def terrain(q):
    end=.0 if q.c.cycles<=1 else q.c.advance*(q.c.cycles-1)
    room=tiled('连续铲起',-1.83,2.61+end,4.74+1.5*end,color=[.826,.825,.745])
    room['blocks']=room['blocks'][:2]
    return room
def pour(sc,q):
    u=q.control;c=q.c;t=u.t
    plant=c.handle
    lip=q.tool.point([.0,plant,.0])
    rseed=np.random.default_rng(2315)
    for n,(i,k) in enumerate(zip(u.lows,u.highs)):
        point=lip[i]
        if c.advance>.24 or n==0:
            # A very shallow irregular bed. Its height follows the selected
            # ground contact. The clumps are illustrative, not a soil solver.
            seed=np.random.default_rng(921+n)
            bed=[]
            for j,(dx,dz,radius) in enumerate([(-.114,.0,.201),(.074,.017,.183),(.0,-.043,.18),(.043,.083,.174),(-.15,.075,.145)]):
                loc=[point[0]+dx,.002,point[2]+dz]
                bed.append(bead(loc,radius,[.422+.009*j,.267+.006*j,.19],(point[1]+.009)/radius,13))
            for j in range(19):
                dx,dz=seed.uniform([-.253,-.187],[.254,.18])
                radius=seed.uniform(.018,.049)
                height=.009+point[1]*max(.0,1.-(dx/.316)**2-(dz/.282)**2)**.5
                bed.append(bead([point[0]+dx,height-.01,point[2]+dz],radius,[.412+.027*(j%5),.267+.013*(j%5),.183+.009*(j%5)],.59,9))
            sc.put(bed)
        start=float(t[i])
        lo=int(np.argmin(abs(u.u-n-.36)))
        act=int(np.argmin(abs(u.u-n-.418)))
        top=lo+int(np.argmax(np.linalg.norm(np.gradient(lip,t,axis=0)[lo:k+1],axis=1)))
        if t[top]-start<.62:top=act
        for j in range(6):
            x=(-1)**j*(.023+.026*(j//2))
            radius=.022+rseed.uniform(.0,.024)
            local=[x,plant-.046-(j//2)*.042,-.03-.23*radius]
            attached=q.tool.point(local)
            release=int(np.clip(top+round((j-2)*1.17),i+2,k+4))
            vel=(attached[release+1]-attached[release-1])*.5*HZ
            tau=np.maximum(.0,t-t[release])
            # Keep horizontal velocity at release; the clumps follow a
            # ballistic path until resting on the ground.
            launch=attached[release];v=vel.copy()
            v[1]=np.clip(vel[1],-.46,1.42)
            # Clamp the unmodelled sharp velocity at release, leave the
            # horizontal direction from the moving blade intact.
            v[[0,2]]*=min(1.,2.05/max(.001,np.linalg.norm(v[[0,2]])))
            low=radius*.74+.002
            flight=(v[1]+np.sqrt(max(0.,v[1]**2+19.62*(launch[1]-low))))/9.81
            dt=np.minimum(tau,flight)
            free=launch+dt[:,None]*v-4.905*dt[:,None]**2*EY
            path=np.where((tau>0.)[:,None],free,attached)
            sc.add('泥块%02d-%02d'%(n+1,j+1),Rigid(path),[bead([0,0,0],radius,[.385,.245,.149],.768,9)],show=start+.013*j)

def earth(q,body=False,soil=True):
    u=q.control;c=q.c
    actor=Actor(q.body)
    sc=Stage('双手铲起',actor,scene=None if body else terrain(q))
    if not body:
        sc.add('铁锹',q.tool,shovel_parts(q.c))
        if soil:pour(sc,q)
    for n,(low,high) in enumerate(zip(u.lows,u.highs)):
        sc.labels(('压入'+str(n+1),float(u.t[low])),('卸向侧面'+str(n+1),float(u.t[high])))
    return sc
def tray_parts(span,depth,offset=.0):
    w=span-.049;d=depth;parts=[box([0.,-.016,.0],[w,.02,d],OAK)]
    for s in PAIR:
        parts.append(box([0.,.008,s*(d/2-.009)],[w,.047,.014],BARK))
        parts.append(box([s*(w/2-.008),.002,0.],[.014,.046,d],BARK))
        parts.append(rod([s*span*.5,-.037,-offset],[s*span*.5,.075,-offset],.012,GOLD))
        parts.append(rod([s*span*.5,-.019,-offset],[s*span*.5,.059,-offset],.013,OAK))
        parts+=line([[s*(w/2-.012),.003,-.012-offset],[s*(w/2-.003),.071,-offset],[s*span*.5,.075,-offset]],.006,GOLD)
        parts+=line([[s*(w/2-.009),-.009,-offset],[s*(w/2-.001),-.034,-offset],[s*span*.5,-.037,-offset]],.006,GOLD)
    for s in PAIR:
        parts+=place_parts([s*(w*.237),.053,.028],ID,stand_object('cup',.034,.096,MILK))
        parts.append(cylinder([s*(w*.237),.091,.028],.0281,.002,BARK))
        parts.append(cylinder([s*(w*.237),-.004,.028],.057,.006,GOLD))
    parts+= [box([-.032,-.003,-.067],[.152,.008,.025],JADE),box([-.035,.003,-.069],[.147,.006,.017],SAND)]
    return parts

def tea(u,body=False):
    a=u.actor;c=u.c
    stage=Stage('端茶盘转弯',a,scene=None if body else tiled('茶室',-4.1,2.78,width=7.346))
    if not body:stage.add('茶盘',u.plate,tray_parts(c.span,c.depth,c.offset))
    for key,at in u.path.marks.items():
        name={'move':'起步','settle':'收步'}.get(key,key.replace('point','路标 '))
        stage.labels((name,at))
    focus=u.path.marks.get('point3',float(u.t[len(u.t)//2]))
    return stage
def cart_parts():
    # The pushing bar is the origin in X/Z. Y=0 is the ground.
    parts=[rod([-.224,.938,.0],[.224,.938,.0],.016,PINE),
       box([.0,.457,.389],[.441,.021,.55],JADE),
       box([.0,.177,.395],[.423,.018,.546],STEEL)]
    for s in PAIR:
        parts+=line([[s*.201,.938,.0],[s*.212,.847,.104],[s*.194,.177,.206],[s*.189,.174,.607]],.013,IRON)
        parts.append(rod([s*.188,.18,.59],[s*.149,.459,.218],.012,STEEL))
        parts.append(rod([s*.19,.18,.238],[s*.173,.471,.586],.011,IRON))
        parts.append(rod([s*.239,.739,.71],[s*.212,.469,.654],.009,JADE))
        parts.append(rod([s*.239,.739,.099],[s*.212,.469,.121],.009,JADE))
        for y in [0.,.5,1.]:
            x=s*(.213+.025*y)
            parts.append(rod([x,.465+.275*y,.119-.02*y],[x,.465+.275*y,.655+.055*y],.008,JADE if y else PINE))
        for k in range(1,7):
            v=k/7.
            parts.append(rod([s*.213,.465,.119+.536*v],[s*.238,.741,.099+.609*v],.0047,STEEL))
        for i,end in enumerate([0,1]):
            if s>0:continue
            z=.119+.536*end
            for j in range(5):
                dx=(j-2)*.17
                if j==0:parts.append(rod([-.23,.74,.098+.61*end],[.23,.74,.098+.61*end],.009,JADE))
                parts.append(rod([dx*.49,.463,z],[dx*.54,.74,.098+.61*end],.006,STEEL))
    parts+= [block([-.067,.611,.431],[.206,.27,.22],SAND,degrees(11.,0.,11.)),
            block([.096,.604,.251],[.142,.255,.201],CLAY,degrees(-18.,0.,-4.)),
            block([-.073,.724,.447],[.179,.052,.194],BARK,degrees(11.,0.,11.))]
    for i in range(4):
        parts.append(bead([.064+.078*(i%2),.53+.095*(i//2),.548],.061,SUN if i%2 else LEAF,1.18))
    parts+=place_parts([-.078,.568,.233],ID,stand_object('bottle',.043,.234,BLUE))
    return parts
def cargo_body():
    parts=[box([0,.403,.0],[.719,.745,.535],OAK),
           box([0,.776,.0],[.756,.024,.557],SAND)]
    for s in PAIR:
        for y in (.082,.716):
            parts.append(box([s*.363,y,0.],[.027,.097,.542],BARK))
            parts.append(box([0.,y,s*.272],[.74,.092,.03],BARK))
        parts.append(box([s*.303,.381,0.],[.061,.745,.552],BARK))
        parts.append(box([s*.224,.027,0.],[.091,.054,.518],BARK))
        parts.append(box([s*.371,.381,.0],[.041,.059,.215],IRON))
        for k in range(4):
            parts.append(box([0.,.203+.134*k,s*.269],[.571,.01,.008],SAND))
    parts.append(block([.0,.407,.281],[.217,.148,.011],MILK,degrees(z=1.55)))
    for i in (-1,1):parts.append(box([.061*i,.418,.288],[.01,.088,.008],JADE))
    return parts
def trolley(height,grip=.398):
    span=max(.273,.5*grip+.042)
    parts=[rod([-span,height,.0],[span,height,.0],.018,IRON),
       box([.0,.158,.517],[.606,.056,.638],JADE),box([.0,.336,.536],[.517,.298,.465],OAK)]
    for side in (-1.,1.):
        parts.append(rod([side*span,height,.0],[side*span,.158,.22],.014,STEEL))
        for alt in (.202,.462):
            parts.append(box([.0,alt,.538],[.522,.042,.479],BARK))
        parts.append(box([side*.181,.339,.536],[.038,.314,.496],SAND))
    parts.append(box([.0,.337,.774],[.157,.081,.006],MILK))
    return parts

def cart(r,prop):
    u=r.control;c=r.cmd;hh=c.height
    a=Actor(r.body);ang=68.;el=9.
    sc=Stage('推拉与施力',a)
    pivot=Rigid(r.wrist-EY*hh,r.rotation)
    if prop=='cart':
        sc=Stage('超市',a,scene=tiled('门店',-2.15,6.15,width=13.))
        sc.add('购物车',pivot,cart_parts())
        draw_wheels(sc,pivot,[[s*.188,.056,z]for z in [.208,.588]for s in [-1.,1.]],.056,width=.03,prefix='脚轮')
        ang=-73.
    if prop=='crate':
        sc=Stage('仓房',a,scene=tiled('仓房',-2.41,4.69,width=5.48))
        crate=Rigid(pivot.point([.0,.0,.229]),r.rotation)
        sc.add('木箱',crate,cargo_body());ang=77.
    if prop=='freight':
        sc.add('手推车',pivot,trolley(hh,c.width))
        draw_wheels(sc,pivot,[[s*.236,.067,z]for z in [.282,.748]for s in [-1.,1.]],.067,width=.036,prefix='轮子')
        ang=89. if not c.direction else -143.
    focus=c.seconds*.526
    if c.window:
        start,end=c.window
        if c.reach:sc.labels(('扶住',start-.185))
        sc.labels(('开始移动',start),('连续推送',focus),('准备停下',end-.627),('收步',end+.083))
        if c.release:sc.labels(('松开',end+.37))
    else:
        sc.labels(('第一步',.416),('持续施力',focus),('看收尾',c.seconds-.637))
    return sc

def frame_load(q):
    from portage_contact import prop_parts
    sc=Stage('搬运长物',Actor(q.body))
    sl=q.control.use
    if q.prop is not None:
        sc.add('框架',Rigid(q.prop.center[sl],q.prop.rotation[sl]),prop_parts(q.cmd))
    return sc
def beam(r):
    from shoulder_prop import timber
    return Stage('木料',Actor(r.body)).add('木料',r.prop,timber(r.config))
