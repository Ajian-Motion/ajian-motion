"""M8 experimental separation of swing and contact.
The earlier guard implicitly used estimated floor distance as an eligibility
test. In a slowdown that very estimate can collapse. Use the timing of
the free foot, its progression and an actual movement cue instead.
"""
from contact13 import *
from feet12 import rocker
def plan(a,feet,model,mode='mix',amount=1.):
    t=a.t;n=a.p.hz
    via=passage(a,feet,model,quant=1)
    for j,(f,(pred,band)) in enumerate(zip(feet,via)):
        h0,z0=rocker(f['p'],f['toe'])
        height=f['ank'][:,1]-h0
        axis=mv(ry(f['yaw']),EZ)
        roll=f['ank']-axis*z0[:,None]
        path=mv(tr(a.R),np.gradient(smooth(roll,.024*n),t,axis=0))
        airborne=smoother(path[:,2],.542,1.414)
        # An already fixed anchor must not be corrected even if the
        # opposite foot is still rising. Keep both constraints smooth.
        free=1.-smoother(f['lock'],.007,.373)
        previous=smoother(f['lift'],.0007,.014)
        unbound=np.maximum(previous,airborne*smoother(band,.001,.61))
        activity=free*unbound
        footprint=smoother(a.v,.57,1.18)
        if mode=='constant':goal=.027*band
        elif mode=='profile':goal=np.minimum(.92*pred+.002*band,.088*band)
        elif mode in ('mix','refine'):
            # At the smallest walking lifts the data permit intentional
            # grazing. Keep a lower confidence bound rather than erase it.
            lo=(.0219+.0053*footprint)*band
            quant=np.minimum(.926*pred+.0023*band,(.035+.035*smoother(a.v,2.12,3.35))*band)
            goal=np.maximum(lo,quant)
        else:raise ValueError('unknown swing model')
        target=goal
        f['goal13']=target
        f['guard13']=.891*activity*band*(1.-smoother(height-target,.009,.067))*amount
        want=.0028*np.logaddexp(0.,(target-height)/.0028)
        lifted=np.minimum(.048,want)*unbound*band
        change=smooth(lifted,.025*n)*amount*activity
        f['explicit']=np.maximum(f.get('explicit',.0),smooth(f['guard13'],.014*n))
        f['ank'][:,1]+=change
        f['lift']=f['lift']+change
        f['offset13']=change
def solve(a,model=None,mode='mix',amount=1.):
    if mode=='base':return render(a)
    if model is None:model=data('M8')
    feet=[foot_plan(a,s)for s in (-1,1)]
    hip={0:np.broadcast_to(ID,(len(a.t),3,3)),1:straight_hip(a)}
    plan(a,feet,model,mode,amount)
    vertical(a,feet,hip[1])
    if mode=='refine':
        import copy
        backup=copy.deepcopy(feet);y=copy.deepcopy(a.y_info)
    joint_solve(a,feet,hip[1])
    if mode=='refine':
        changes=[]
        for previous,f in zip(backup,feet):
            level,_=rocker(f['p'],f['toe'])
            miss=f['goal13']+level-f['ank'][:,1]
            risk=.002*np.logaddexp(0.,miss/.002)*f['guard13']
            fixes=np.minimum(.035,smooth(risk,a.p.hz*.027))*(1.-smoother(f['lock'],.024,.337))
            previous['ank'][:,1]+=fixes
            previous['lift']+=fixes
            changes.append(np.max(fixes))
        if max(changes)>.002:
            a.y_info=y;feet=backup;joint_solve(a,feet,hip[1])
    return result(a,hip,feet)
