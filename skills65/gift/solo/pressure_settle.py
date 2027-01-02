"""Unloading and settling are different events. Reuse rest and pressure fields in their active windows."""
import numpy as np
from am import tr,mv,V,RAD,HZ,LEG,EX,EY,unit,smooth,smoother,length,wrap
def ease_motion(u,speed,begin,end,rise,fall):
    # Preserve the forward route's original clock. A longer initial easing that
    # has to catch up halfway through breaks the learnt speed/step relation.
    return smoother(u.t,begin,begin+rise)*smoother(end-u.t,.0,fall)
def schedule(u):
    cmd=u.cmd;w=u.pause;t=u.t
    a,b=cmd.window
    gain=cmd.effort
    lead=min(1.398,a-.034)
    tail=min(1.42,cmd.seconds-b-.052)
    w.receive=smoother(t,a-lead,a+.168)
    w.unload=smoother(b-t,-tail,-.067)
    w.ease=smoother(t,a-.674,a+.617)*smoother(b-t,-.827,.381)
    # With hands still on the object, transfer back to the quieter standing field.
    base_in=(w.receive if cmd.reach else (.21+.49*gain)+(.79-.49*gain)*smoother(t,a-.519,a+.408))
    base_out=(w.unload if cmd.release else (.144+.498*gain)+(.856-.498*gain)*smoother(b-t,-tail,.253))
    w.move=base_in*base_out
    w.hold=(smoother(t,a-lead+.067,a-.126)if cmd.reach else 1.)*(smoother(b-t,-.623,-.043)if cmd.release else 1.)
    w.impulse*=1.-.255*gain
def gate_root(u,root):
    # Decouple wrist support from torso unfolding. Blend the work distance,
    # not an impossible full extension with both hands moving away.
    t=u.t
    w=u.pause;cmd=u.cmd
    a,b=cmd.window
    v=mv(tr(u.B),root-u.grip)
    base=v.copy()
    for left,enabled,event in [(True,cmd.reach,a),(False,cmd.release,b)]:
        if not enabled:continue
        k=1. if left else -1.
        s=k*(t-event)
        # Continue from the same stance just inside the onset or ending.
        sample=(s>=.007)&(s<.134)
        anchor=np.median(base[sample],axis=0)
        # Start close enough to reach, and recover just behind the final hold.
        stance=anchor[2]+(.061 if left else .012)
        settle=np.clip(stance,-.667,-.292)
        target=settle+(anchor[2]-settle)*smoother(s,-1.26,.04)
        if not left:target=anchor[2]+(settle-anchor[2])*smoother(-s,.23,1.)
        blend=smoother(s,-.145,.191)
        v[:,2]=v[:,2]*blend+(1.-blend)*target
    return u.grip+mv(u.B,v)
def hold_range(u,side):
    p=u.cmd;w=u.pause;t=u.t
    a,b=p.window
    early=side*(1. if p.phase%1.<.5 else -1.)
    beat=t+.052*early
    lead=min(a-.044,1.339)
    tail=min(1.01,p.seconds-b-.028)
    pre=smoother(beat,a-lead+.017,a-.127)if p.reach else w.move*0.+1.
    post=smoother(b-beat,-tail,-.024)if p.release else w.move*0.+1.
    close=(smoother(beat,a-.475,a-.089)if p.reach else 1.)*(smoother(b-beat,-.284,-.034)if p.release else 1.)
    touch=(smoother(beat,a-.216,a-.108)if p.reach else 1.)*(smoother(b-beat,-.176,-.04)if p.release else 1.)
    return dict(on=pre*post,close=close,touch=touch)

def avoid_edge(u,side,options):
    # The empty hand approaches from above the rim. Lift before withdrawal.
    a,b=u.cmd.window;cmd=u.cmd
    t=u.t+.052*side*(1. if cmd.phase%1.<.5 else -1.)
    left=min(.754,a-.44)
    right=min(.765,cmd.seconds-b-.125)
    approach=smoother(t,a-left-.233,a-.164) if cmd.reach else np.ones(u.n)
    exit=smoother(b-t,-right-.032,-.046) if cmd.release else np.ones(u.n)
    k=approach*exit
    task=k*k*(1.-k)*(1.-k)*16.
    # Blend during the approach, not during the stable pressure phase.
    pull=(1.-k)*(.173+.07*exit)
    rise=(1.-k)*.097+.057*task
    options['on']+=.83*cmd.clear*(np.sqrt(options['on'])-options['on'])
    return mv(u.B,V(.014*task*side,rise,-pull))*cmd.clear
