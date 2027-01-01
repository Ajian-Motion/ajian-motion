"""S8 | Support vault with an independent landing transfer.
A configuration describes a task. Does not consume a pose stream.
"""
from split_landing13 import *

@dataclass
class Rail(Vault):
    drop:float=.0
    def validate(self):
        self.closed()
        if self.drop!=0.:raise ValueError('Unsupported drop')
        return self

def end_rail(a,q,debug=False):
    w=smoother(a.t,-.601,-.363)*(1.-smoother(a.t,a.d+.459,a.d+.649))
    source=a.t<a.d*.5
    a.root=combine(np.where(source[:,None],a.e.root,a.l.root),a.root,w)
    for k in a.r:
        if k==0:continue
        pose=np.where(source[:,None,None],a.e.r[k],a.l.r[k])
        a.r[k]=combine_rot(pose,a.r[k],w)
    x=fixq(from_world(a.root,a.r))
    if q.left:x=mirror(x)
    a.root=x[:,:3];a.world=a.r
    a.scene=court(q.height,a.z,q.depth,float(x[:,2].min()-1.32),float(x[:,2].max()+1.38),float(max(2.84,2.*abs(x[:,0]).max()+1.68)))
    a.absolute=a.t.copy()
    a.t=a.t-a.t[0]
    a.onset=a.t[a.i];a.landing=a.t[a.j]
    a.second=a.landing+a.lag
    a.p.action='rail'
    assert np.isfinite(x).all() and x.shape==(a.n,207)
    return (x,a)if debug else x

def clear_rail(config,debug=False):
    q=Rail(**config)if isinstance(config,dict)else config
    a=schedule(q.validate())
    catch_clock(a)
    curve_root(a)
    prepare_pose(a)
    solve_clearance(a)
    response(a)
    finish_legs(a)
    hands(a)
    return end_rail(a,q,debug)
