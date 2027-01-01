"""12.8.1 | Retract the hands and let the first two steps clear the edge.
Offer the learned step response, an analytic smoothing and no change for comparison.
"""
from entry_stacked_tray13 import porter
from objects12 import object_tracks
from flow_profile13 import transfer
from step_tangent13 import *
from kin12 import *
def correction(a,method,net=None):
    if method=='none' or not a.p.walk_off:return
    if method=='ease':return transfer(a,net,.88,.0,.062)
    if method=='full':return transfer(a,net,1.,.563,.052,.093)
    # A stood-up subject who is already crossing the room should not be
    # made to slow down merely because the average sampled start was slower.
    q=a.p
    f,s=[r.peak+a.leave.t for r in a.leave.b.launch]
    period=s-f;t=a.t
    axis=smooth(a.root,.045*a.hz)
    tau,_,span,rot=panel(t,axis,f,period,np.sign(q.leave_turn))
    mask=(tau>-.49)&(tau<.81)
    u=np.gradient(flat(axis),t,axis=0)
    v=length(u)[mask]
    highest=float(np.max(v-np.minimum.accumulate(v[::-1])[::-1]))
    stop=smoother(highest,.014,.234)
    low=1.-smoother(q.destination,.496,.923)if a.put else 0.
    weight=.111+.406*stop+.071*low
    if method=='flow':
        transfer(a,net,.96,weight,.064,.077)
    elif method=='baseline':
        transfer(a,net,.96,.0,.064,.077)
    else:raise ValueError('exit style: none / flow / ease / full / baseline')
def settings(cfg):
    opts=cfg.copy()
    gait=opts.pop('walk_out','flow')
    handling=float(opts.pop('level_care',1.))
    bend=float(opts.pop('low_brace',.88))
    if not (.0<=handling<=1.35 and .0<=bend<=1.16):raise ValueError('effort modifiers outside bounds')
    h=opts['height']
    if opts.get('carrier')=='tea'and h>=.0:
        # Control the advance of a full open tray by using the loaded
        # stance on very low handles. Cruise speed is kept separate.
        y=h+opts['size']*opts['grip']
        low=float(1.-smoother(y,.196,.597))
        free=float(1.-smoother(opts['load'],.11,.657))
        demand=low*(.37+.63*free)
        opts['pace']=max(.716,opts['pace']*(1.-.127*handling*demand))
        opts['load']+=.304*free*low*bend*(1.-opts['load'])
    return opts,gait
def carry_from(cfg,weights=None,recovery=None,net=None):
    p,task=settings(cfg)
    x,a=porter(p,weights,recovery)
    if a.p.walk_off and task!='none':
        correction(a,task,net)
        x=fixq(from_world(a.root,a.r))
    return x,a
def solve_preset(mode,cfg):
    if mode!='Freight':raise ValueError('expected Freight')
    x,a=carry_from(cfg)
    return x,object_tracks(a.scene,a.hz,len(x)),a.events
