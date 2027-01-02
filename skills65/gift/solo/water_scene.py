"""Visualise a side-mounted can and editable flower pots in the local player."""
from watering import *
from assembly import *
def planter(s=1.,tone=CLAY):
    # Body and soil. Plant uses a handful of ellipsoids, no texture files.
    h=.273
    parts=[turn_part([0.,0.,0.],[[0.,0.],[0.,.131],[.016,.133],[h-.045,.183],[h-.042,.194],[h-.027,.194],[h-.024,.182],
            [h-.007,.174],[h,.165],[h,.0,BARK]],tone),loop([0.,h-.027,0.],EY,.196,.0036,.015,GOLD),
           cylinder([0.,h+.001,.0],.155,.005,BARK)]
    for i in range(7):
        r=ry(s*i*2.3948)
        m=.88+.16*np.cos(i*2.8)
        y=.067*m+.037*np.cos(13.1*i)
        start=np.array([.0,h,.0])
        end=start+mv(r,[.066*m,y,0.])
        parts.append(rod(start,end,.0044,MOSS))
        parts.extend([bead(end+mv(r,[.052,.017,.0]),.037,[MOSS,LEAF,LIME][i%3],2.1,14,r@degrees(z=-61)),
            bead(end+mv(r,[-.023,.033,.018]),.032,[PINE,JADE][i%2],1.8,14,r@degrees(26,0,21))])
    for i in (0,1,2):
        center=[(-.035+.054*i)*s,.513-(i%2)*.074,s*.024*(i-1.5)]
        parts.append(rod([0.,h,.0],center,.0034,MOSS))
        for j in range(5):
            parts.append(bead(np.array(center)+mv(ry(j*np.pi*.4+s),EX*.021),.016,MILK if s<0 else PEACH,.79,12))
        parts.append(bead(np.array(center)+EY*.01,.015,SUN))
    return parts


def vessel():
    center=[0.,-.033,.155]
    shell=turn_part(center,[[-.106,0.],[-.106,.073],[-.093,.088],[.035,.086],[.067,.084],[.077,.069],
        [.077,.058],[.066,.058],[.058,.055],[.053,.0,INK]],JADE)
    parts=[shell,loop([0.,-.117,.155],EY,.091,.009,.011,GOLD),loop([0.,.037,.155],EY,.081,.011,.012,GOLD),
           rod([0.,-.078,.207],[0.,-.002,.352],.014,JADE),rod([0.,-.013,.328],[0.,.002,.366],.021,GOLD),
           rod([0.,.002,.367],[0.,.003,.371],.016,PINE)]
    # Clearance for a closed hand around a vertical handle on the back.
    parts+=line([(0.,.017,.096),(0.,.074,.057),(0.,.077,.011),.061*GRIP,-.068*GRIP,(0.,-.101,.022),(0.,-.108,.105)],.009,GOLD)
    parts.append(rod(.058*GRIP,-.061*GRIP,.013,PINE))
    for s in (-1,1):
        parts.append(rod([s*.084,-.029,.155],[s*.088,-.029,.155],.035,MILK,25))
        parts.append(rod([s*.087,-.029,.155],[s*.09,-.029,.155],.018,GOLD,16))
    return parts
def droplets(u,k):
    # Switch to soil when a ballistic droplet crosses the top, never
    # attach emitted water to the moving hand.
    t=u.t;i=k.i;floor=u.f.soil[i]
    start=k.start+.013;end=k.end+.014
    p=CubicSpline(t,u.nozzle,axis=0)
    r=np.arange(start,end,.074)
    seed=np.arange(len(r))*2.631
    az=np.interp(r,t,u.turn)
    v=p(r,1)*.68+mv(ry(az),V(.037*np.sin(seed),-.253+.016*np.sin(seed*.81),.112+.039*np.cos(seed)))
    loc=p(r)
    h=np.maximum(.0,loc[:,1]-floor)
    dt=(v[:,1]+np.sqrt(v[:,1]**2+19.62*h))/9.81
    final=loc+v*dt[:,None]-4.905*dt[:,None]**2*EY
    return State(start=r,end=r+dt,p=loc,v=v,impact=final,target=np.array([u.f.X[i],floor,u.f.Z[i]]))
def visual(u,water=True):
    n=u.n;s=u.s
    sc=Stage('移步浇花',u.a)
    sc.add('洒水壶',u.can,vessel())
    for k in u.at:
        i=k.i
        x,y,z=u.f.X[i],u.f.soil[i]-.273,u.f.Z[i]
        sc.put(planter((i%2)*2-1,PINE if i%2==0 else CLAY),[x,y,z])
        if y>.019:
            sc.put([cylinder([x,y*.5,z],.168,y,OAK),cylinder([x,y-.012,z],.188,.025,BARK)])
        b=droplets(u,k)
        if water:
            for m,(stamp,end) in enumerate(zip(b.start,b.end),1):
                dt=(np.clip(u.t-stamp,.0,end-stamp))[:,None]
                pos=b.p[m-1]+dt*b.v[m-1]-EY*4.905*dt*dt
                sc.add(f'水滴{i+1}-{m}',Rigid(pos),[bead([0,0,0],.0075+.0014*np.cos(m*2.37),SKY,1.97,10)],
                       show=stamp,hide=end)
        sc.labels(('看第%d盆'%(i+1),max(.0,k.start-.769/u.c.cadence)),('浇第%d盆'%(i+1),.5*(k.start+k.end)),('回正%d'%(i+1),k.end+.287/u.c.cadence))
        if i<len(u.at)-1:
            ev=next(q for q in u.moves if q.i==i)
            sc.labels(('迈步%d'%(i+1),ev.start+.36*ev.span))
    return sc
