"""Reusable action graph for AC02. Every node is generated before matching.
Nothing in this module opens a reference actor, a movie or a pose cache.
"""
from riser_budget13 import *
from treads13 import Treads,treads
from trailing13 import approach_edge
from deck13 import roof,follow
from overstep13 import trained,free_step

def valid(q):
    q.check()
    if int(q.hz)!=q.hz or int(q.seed)!=q.seed or q.seed<0:
        raise ValueError('expected a nonnegative seed and an integer sampling rate')
    for p in q.parts:
        if p.get('kind') not in ('StepOff','Rail','Leap','Ladder','Shelter','Treads'):
            raise ValueError('unsupported family')
        if p.get('before',1)>18 or p.get('after',1)>18:raise ValueError('running handles too long')
    return q

def reserve(q):
    valid(q)
    parts=[p.copy()for p in q.parts]
    for i,gap in enumerate(q.spacing):
        # Leave enough timed motion on either side to offer multiple
        # support-compatible endpoints, also for a long open runway.
        left,right=parts[i:i+2]
        va=float(left.get('exit_speed') or left.get('speed') or 3.68)*q.pace
        vb=float(right.get('speed')or 3.64)*q.pace
        budget=(gap+.59)/(max(va,.4)+max(vb,.4))
        if left['kind']!='Treads':
            left.setdefault('after',min(9.42,max(2.416,budget+.957)))
        else:
            left.setdefault('after',min(16,max(10,round((budget+1.12)*3.42))))
        if right['kind']=='Shelter':
            right.setdefault('run_in',min(9.68,max(2.48,budget+1.05)))
        elif right['kind']!='Treads':
            right.setdefault('before',min(9.53,max(2.267,budget+.916)))
        else:
            right.setdefault('before',min(16,max(9,round((budget+.98)*3.42))))
    return replace(q,parts=parts)

def setting(q,k):
    kind=q.parts[k]['kind']
    cfg=q.parts[k].copy();cfg.pop('kind')
    signs=[cfg.pop('left')]if 'left'in cfg else [False,True]
    if not all(isinstance(v,bool)for v in signs):raise ValueError('the lead side is a boolean')
    if kind not in ('Treads','Shelter'):return block(q,k)
    seed=q.seed+1061*k+cfg.get('seed',0)
    cfg.update(seed=seed,hz=q.hz)
    if kind=='Treads':
        cfg['speed']=q.pace*cfg.get('speed',3.763)
        cfg['exit_speed']=q.pace*cfg.get('exit_speed',3.62)
        return [treads(k,Treads(left=side,**cfg))for side in signs]
    if k+1!=len(q.parts):raise ValueError('a shelter must be the last action')
    cfg['speed']=q.pace*cfg.get('speed',3.72)
    if cfg['speed']<=.0:raise ValueError('a moving approach is needed')
    out=[]
    for side in signs:
        p=Shelter(left=side,**cfg)
        x,a=approach_edge(p)
        out.append(record(k,kind,x,p,a,a.cut,a.t[-1],a.events,p.angle*RAD,.0,.0,
            a.phi+.5*side,None,side,(.837,.0)))
    return out

def plan_graph(task,engine=None):
    q=Line(**task)if isinstance(task,dict)else task
    spec=reserve(q)
    tracks=[setting(spec,k)for k in range(len(q.parts))]
    net=trained() if engine is None else engine[2]if len(engine)>2 else None
    graph=choices(q,None if engine is None else engine[:2],tracks)
    graph.clearance=net
    return graph

def missed(a):
    failures=[]
    s=arc(a.root,a.hz)
    for i,w in enumerate(a.windows):
        x,y=a.routes[i:i+2]
        t0=x.start/a.hz+x.actor.end
        t1=y.start/a.hz+y.actor.begin
        z=np.interp(t1,a.t,s)-np.interp(t0,a.t,s)
        w.travel=float(z)
        w.actual_time=t1-t0
        if abs(z-w.link.goal)>max(.058,.0167*w.link.goal):
            failures.append([i+1,w.link.goal,float(z)])
    return failures

def prepare(graph):
    table=booked(graph,stiff=.83)
    for group in table.library:
        for row in group:
            for c in row:
                # Preserve support before optimising distance. An opposite
                # leg should not win a blend by offering a shorter walk.
                valid=((c.phase<.058)&(c.gap<.224)&(c.conflict<.371)&(c.heading<.331))
                c.plans['ready']=c.plans['booked']+np.where(valid,0.,1.e6)
    return decide(table,'ready')

def play_graph(graph,policy=None,*,compare=False):
    q=graph.task
    best=prepare(graph)
    style=policy or q.strategy
    if style=='coupled':
        if any(z.cost>=1.e6 for z in best.nodes):
            step=next(i+1 for i,z in enumerate(best.nodes)if z.cost>=1.e6)
            raise ValueError(f'section {step}: no consistent foot / heading overlap. Allow another running step or reduce the directional change.')
        x,a=guide(best,mode='adaptive',relax=.021,limit=.284)
        if graph.clearance is not None:
            x,a=free_step(x,a,graph.clearance)
    else:
        picked=decide(graph,style,best.sides if compare else None)
        x,a=synthesize(picked)
    a.beyond=missed(a)
    if a.beyond and style=='coupled':
        i,wanted,actual=a.beyond[0]
        raise ValueError(f'section {i}: {wanted:.2f} m would disturb the stride (safest available {actual:.2f} m). Change the distance or unlock the lead side.')
    a.scene=roof(x,a)
    a.view=follow(x[:,:3],a.hz)
    return x,a
def traverse(q,engine=None,debug=False):
    graph=plan_graph(q,engine)
    x,a=play_graph(graph)
    return (x,a)if debug else x
