"""Approach and exit energy for S8 / S9. Align M4 to the required
support phase before solving the trajectory or any limb, in either direction."""
from action12 import *
from body12 import solve
def effort(q,arrival=False):
    v=(q.exit_speed or q.speed) if arrival else q.speed
    override=getattr(q,'drive',-1.)
    if override>=0.:return float(override)
    return float(np.clip(.854*smoother(v,3.32,4.91)+.139*smoother(v,2.82,3.78),.0,1.))

def drive(p,q,t,frame,sample,slot,offset=0.,exit=False,down=.0):
    power=effort(q,exit)
    if power<=.025:return slot
    hz=p.hz
    keys=p.depart_keys if exit else p.approach_keys
    angles,speeds=(tuple((float(t[frame]+k-t[0]),float(y))for k,y in pairs)for pairs in keys)
    relative=((-.019,.0),(.213,.092),(.535,.746),(.971,1.)) if exit else ((-.812,1.),(-.463,.976),(-.272,.782),(-.036,.0))
    burst=tuple((float(t[frame]+k-t[0]),float(y*power))for k,y in relative)
    u=Walk(speed=p.speed,hz=hz,gait='run',version='D_multi',burst=burst,angles=angles,speeds=speeds,
        seconds=(len(t)-1)/hz,seed=p.seed+int(exit)*331,life=p.life,arm=1.+.43*(p.arm-1.),phase=.0,
        effort=np.clip(.117+1.234*(p.energy-1.),-.739,1.16))
    test=Timeline(u)
    reference=slot.phi[sample]
    aligned=replace(u,phase=float((reference-test.phi[test.window][sample])%1.))
    x,a=solve(aligned,True)
    x[:,2]+=offset-x[frame,2]
    x[:,0]-=a.path[a.pad+frame,0]
    x[:,1]-=down
    point,r=fk(x)
    R=a.window
    f={}
    for sign,bone,l in zip([-1,1],[71,85],a.feet):
        f[sign]={k:np.array(l[k][R])for k in ('p','toe','yaw','pole','lift','phase','lock','newbend')}
        f[sign]['ank']=point[bone]
    new=a.phi[R];res=(new[sample]-reference+.5)%1.-.5
    if abs(res)>1.e-6:raise RuntimeError('support phase mismatch')
    return SimpleNamespace(root=x[:,:3],r=r,p=point,feet=f,t=t,phi=new,phase=aligned.phase,fps=hz,power=power)

def in_launch(a,q):
    a.e=drive(a.p,q,a.t,a.i,a.i,a.e)
def out_launch(a,q):
    hit=a.j+int(round(a.hz*a.lag))
    a.stream=drive(a.p,q,a.t,a.j,hit,a.stream,a.travel,True)
def flight_charge(a,q):
    a.early=drive(a.p,q,a.t,a.i,a.i,a.early)
    a.late=drive(a.p,q,a.t,a.j,a.j,a.late,a.dist,True,q.drop)
