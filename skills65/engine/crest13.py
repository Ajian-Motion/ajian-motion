"""S9 | Given an obstacle, share clearance between the takeoff distance
and both legs. Solve in the actor's launch frame. No motion clip lookup.
"""
from cross12 import *

@dataclass
class Over(Crossing):
    def check(self):
        if self.kind=='gap':return super().check()
        if self.kind!='bar':raise ValueError('expected bar or gap')
        if self.drop!=0. or not .044<=self.high<=.668:raise ValueError('height outside bar domain')
        if not .034<=self.width<=.648:raise ValueError('width outside bar domain')
        # The existing common validation also checks duration, direction,
        # effort, arm amplitude and animation rate. The new bar admits a
        # separate, higher range but never substitutes the stage geometry.
        if not (0.<=self.loose<=1. and .0<=self.run_up<=36. and 1.18<=self.before<19. and 1.19<=self.after<19.):
            raise ValueError('invalid timing or run-up')
        if not 2.15<=self.speed<=5.58 or (self.exit_speed!=0. and not 2.07<=self.exit_speed<=5.54):
            raise ValueError('invalid speed')
        if not (30<=self.hz<=120 and abs(self.angle)<=45. and abs(self.approach)<=69. and abs(self.departure)<=69.):
            raise ValueError('angle or frame rate outside domain')
        if abs(self.approach+self.angle)>85. or abs(self.departure+self.angle)>85.:
            raise ValueError('motion would be nearly parallel to edge')
        if not (0.<=self.life<=1.35 and .74<=self.energy<=1.27 and .79<=self.arm<=1.19):
            raise ValueError('amplitude outside domain')
        return self

def fit_lip(a,q,feet,h):
    """Look for an economical takeoff with a reserve before AND after.
    Soft minimum avoids jumping between nearby choices when speed varies."""
    length0=np.cos(h)*a.dist
    t=a.t
    mask=(t>-.144)&(t<a.d+.148)
    n=35
    turns=np.linspace(.312,.711,n)
    starts=(length0*turns-.5*q.width)[:,None,None]
    step=max(.04,length0*.42)
    pre_z=np.cos(h)*a.origin[2]-np.sin(h)*a.origin[0]
    end_z=np.cos(h)*a.target[2]-np.sin(h)*a.target[0]
    spacing=np.maximum(.0,pre_z+.288-starts[:,0,0])+np.maximum(.0,starts[:,0,0]+q.width+.221-end_z)
    cost=[];rise=[]
    for f in feet:
        points=f['ank'][mask,None]+mv(ry(f['yaw'][mask])[:,None],toe_patches(f['p'][mask],f['toe'][mask]))
        s=points[:,:,2]*np.cos(h)-points[:,:,0]*np.sin(h)
        gap=np.maximum(.0,np.maximum(starts-s,s-starts-q.width))
        req=np.maximum(.0,(q.high+.065-points[None,:,:,1])-2.26*gap).max(2)
        # A late high lift costs more than a fold around the apex.
        time=t[mask][None,:]/a.d
        near=1.+2.62*(np.maximum(.0,abs(time-.5)-.214)/.45)**2
        cost.append(.63*np.max(req*near,axis=1)+.37*np.sqrt((req*req*near).mean(1)))
        rise.append(req.max(1))
    total=.66*np.maximum(*cost)+.34*(cost[0]+cost[1])*.5
    total+=.56*(turns-.52)**2+.11*abs(turns-.52)+1.327*spacing
    selection=np.exp(-(total-total.min())/.0071)
    shift=float(np.sum(turns*selection)/selection.sum())
    a.lip_choice=shift
    a.lip_cost=np.stack([turns,total,*rise],1)
    return length0*shift-q.width*.5

def bound_motion(a,q,light):
    assign_motion(a,q,light)
    if q.kind!='bar':return
    # As the obstacle rises, open the front knee after clearing the far
    # edge and let the trailing heel collect behind the hip. Keep the
    # hands counterbalancing rather than both reaching toward the obstacle.
    size=ease(q.high,.221,.658)
    extra=.64+.36*ease(q.width,.123,.497)
    f=a.u
    high=smoother(f,-.113,.339)*(1.-smoother(f,.542,1.028))
    catch=smoother(f,.345,.674)*(1.-smoother(f,.796,1.127))
    m=a.m
    assist=size*extra
    m['l_alpha']+=assist*(.164*high-.033*catch)
    m['l_knee']+=assist*(.228*high-.104*catch)
    m['r_knee']+=assist*(.188*high+.133*catch)
    m['r_alpha']-=assist*(.072*high+.036*catch)
    m['r_pole']+=assist*.231*high
    m['r_ax']+=assist*.074*high
    m['r_footp']+=assist*(.131*high-.192*catch)
    m['l_footp']-=assist*(.18*high+.097*catch)
    m['chest_yaw']+=size*(.156*high-.042*catch)
    m['pitch']+=.154*assist*high
    m['head_pitch']-=.031*high
    m['side_bend']+=.024*assist*high
    m['chest_roll']-=.067*assist*high
    for s,side in [(-1.,'l_'),(1.,'r_')]:
        for seg,bias in [('upper',.297),('lower',.228)]:
            y=m[side+seg+'Y'];z=m[side+seg+'Z']
            rot=s*assist*(bias*high-.123*catch)
            m[side+seg+'Y']=y*np.cos(rot)+z*np.sin(rot)
            m[side+seg+'Z']=z*np.cos(rot)-y*np.sin(rot)
