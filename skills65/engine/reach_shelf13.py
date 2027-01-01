"""I9 | A deeper landing on a shelf without moving the planted feet.
The object, torso and free hands have different ease-in windows.
"""
from freight13 import *
def inset(a,b):
    return a.p.put_inset if b.put else a.p.take_inset
def body_on_shelf(a,scale=1.):
    # Independent of the depth of the crate. Inset is a spatial offset
    # along the surface, not a cue to make the animation itself longer.
    for b in a.stations:
        u=b.u;v=inset(a,b)
        if not v:continue
        direction=mv(b.ori,EZ)
        side=a.left*(-1 if b.put and a.p.turn else 1)
        deep=ease(b.height,.562,1.011)
        tall=ease(b.height,1.115,1.305)
        guard=1.-ease(b.height,.486,.812)
        load=a.load
        reach=smoother(u,-.63,-.032)*(1.-smoother(u,.071,.687))
        reach*=.972+.028*ease(abs(u),.0,.218)
        pitch=v*(.416+1.01*deep-.343*tall)*scale*reach
        hip=limit(a.lean+pitch,-.47,1.474,.055)-a.lean
        twist=smoother(u,-.742,-.013)*(1.-smoother(u,.012,.677))*side*v*(.208+.094*deep)
        ph=ry(b.face)
        for j,k in [(1,.687),(2,1.03),(3,1.06),(6,1.135),(32,1.135)]:
            spin=twist*(.532 if j==1 else 1.)
            a.r[j]=ph@xyz(k*hip,spin,.0)@ph.T@a.r[j]
        a.lean+=hip
        a.spin+=twist
        # At the highest tier most added reach is obtained by the arm
        # and a little from the chest. A lower tier needs some extra
        # flexion and a slight shift onto the leading foot.
        lean=smoother(u,-.701,-.137)*(1.-smoother(u,.077,.716))
        lateral=.075*side*v*smoother(u,-.563,-.112)*(1.-smoother(u,.085,.733))
        drop=v*(.164*guard+.029-.128*tall)
        pull=v*(.097+.081*guard+.029*load)
        a.root+=mv(ph,V(lateral,-drop*lean,pull*lean))
    a.cost+=with_legs(a,a.root)

def place_at_depth(a):
    t=a.t
    for b in a.stations:
        v=inset(a,b)
        if not v:continue
        delta=mv(b.ori,EZ)*v
        b.anchor=b.anchor+delta
        # The displacement along the shelf becomes a part of the reach.
        change=1.-smoother(b.u,.026,.598+.061*b.low)
        a.itemCenter+=change[:,None]*delta
    return a

def refresh_tables(a):
    p=a.p;t=a.t
    if not (p.take_inset or p.put_inset):return
    # Keep the front edge still. Make one longer surface when an object
    # is lifted and returned to a different depth on the same table.
    shared=bool(a.put and a.pick and not(p.turn or p.travel))
    low=np.min(a.root,axis=0);high=np.max(a.root,axis=0)
    out=flat_room('承托摆放',lo=low[2]-2.,hi=high[2]+2.,width=max(5.,np.max(abs(a.root[:,0]))*2.+3.))['blocks']
    for b in a.stations:
        level=b.height-a.offset
        if level<=.008 or (b.put and shared):continue
        amount=inset(a,b)
        extend=max(p.take_inset,p.put_inset)if shared else amount
        mid=.091+.066*ease(level,.716,1.036)+.5*extend-amount
        gap=.034 if p.kind=='tray'else .0
        pos=b.anchor*V(1.,0.,1.)+mv(b.ori,EZ)*mid
        out+=stand_table(pos,level,b.face,width=max(.631,p.width+.172)+gap,
                                    depth=max(p.depth+.183,.439)+extend)
    a.scene['blocks']=out
