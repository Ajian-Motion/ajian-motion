"""Select a stance from the pin and tool coordinates. A requested pin is
a world point; the model may place the feet near it but never move them
in mid-strike. The calibrated profiles are numeric and contain no poses.
"""
from mallet import *
from scipy.ndimage import maximum_filter1d
OPTIONS=('down','forward','lean','side','twist','bank','pitch','pole','planeTilt','supportZ',
         'braceTilt','braceTurn','braceRise','braceSide')
PROFILES=OPTIONS+('split','level','stride','width','shift','braceBack')
def plan(u,candidate=None):
    c=u.c;s=u.s
    mode='sleeve' if u.bench or c.stance=='prior' else 'support'
    params=field.weights(mode)[c.task]if candidate is None else candidate
    values=params[4:]
    u.fit={name:float(x)for name,x in zip(PROFILES,values)if abs(x)<2.}
    # Correct for projected handle length and work height around the
    # calibrated support. Local coordinates are reflected with the actor.
    target=params[:3].copy()
    lengthDelta=c.shaft-params[3]
    if u.flat:target[2]+=.756*lengthDelta
    if not u.flat:
        target[1]+=.626*lengthDelta
        target[2]-=.662*(c.depth-.05)
        target[0]+=.033*smoother(c.amplitude,.192,.312)
    if c.task=='ground':target[0]+=.022*smoother(c.amplitude,.242,.34)
    if c.task=='bench':target[1]=.81+c.depth
    if c.task=='ground':target[1]=.084+c.depth
    target[0]*=s
    if c.target:
        request=np.asarray(c.target,dtype=float)
        height=float(request[1]-target[1])
        u.footing=request-target
        u.footing[1]=.0
        target=request
        # Shift body height only if both feet are standing. In kneeling
        # work the tool changes height without unloading the supporting knee.
        if not u.kneel:
            u.fit['down']=float(np.clip(u.fit.get('down',.032)-.634*height,.008,.125))
        u.fit['lean']=u.fit.get('lean',.0)-np.clip(height*.461,-.081,.081)
    else:u.footing=np.zeros(3)
    if c.stance=='trained':
        if c.task=='ground':
            # A low board is easier to brace by sinking slightly on the
            # rear knee than by asking the palm for the extra displacement.
            low=max(.0,.084+c.depth-target[1])
            u.fit['level']=max(.356,u.fit['level']-.692*low)
        if c.task=='low_wall':
            u.fit['braceTilt']+=.106
            u.fit['braceBack']+=.009
        if c.task=='high_wall':u.fit['braceBack']-=.004
    u.mark=target
    u.target=u.mark+u.sink[:,None]*u.normal
def avoidance(a,u):
    """Reserve a little room for the face during the recoil. The correction
    acts over an arc between impacts. Endpoints and shaft orientation stay put.
    """
    hand=u.s
    mid=a.at(5)+mv(a.r[5],[.0,.064,.018])
    cap=u.tool.point([.0,u.c.shaft,.0])
    normal=u.tool.direction(EZ)
    delta=cap+normal*np.clip(dot(normal,mid-cap),-u.c.face,u.c.face)[:,None]-mid
    # Smooth expansion of a clearance envelope in the travel plane.
    radial=length(delta[:,1:])
    need=np.sqrt(np.maximum(.0,.14**2-radial**2))-hand*delta[:,0]
    need=np.where(radial<.14,np.clip(need,.0,.123),.0)
    u.clearance=np.zeros(len(mid))
    if not np.any(need>.0007)or not u.c.contact:return
    travel=length(u.expected-u.target)
    weight=smoother(travel,.027,.166)
    outer=maximum_filter1d(need,11,mode='nearest')
    offset=.118*np.tanh(smooth(outer,.057*HZ)/.118)
    offset*=weight*u.c.contact
    u.clearance=offset
    move=V(hand*offset,.0,.0)
    u.tool.center+=move
    u.expected+=move
