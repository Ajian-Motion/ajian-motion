from mallet import *
from am import grip12
from bar_grasp import _bend_plane,_continuous_normal
def hit_hand(a,u,pole):
    params=getattr(u,'fit',{})
    weight=params.get('pole',.0)
    s=u.s
    if weight<.001:
        a.hold(s,u.tool,on=1.,close=.954,kind='shaft',axis=EY,inward=-s*EX,pole=pole,axis_mode='power',radius=.014,name='握锤')
        return
    target=u.tool.center;shoulder=a.at(33 if s>0 else 7)
    along=u.tool.direction(EY);pad=u.tool.direction(-s*EX)
    gate=np.ones(len(target))
    free,rot=_bend_plane(s,shoulder,target,along,pad,pole,gate,a.heading)
    hint=unit(smooth((1.-weight)*free+weight*pole,.029*HZ))
    joint=target
    for i in range(5):
        up,fore,elbow,tip=grip12.aim_joint(shoulder,joint,hint,s,straight=.204,fold=2.355,fade=.012)
        tilt=grip12.limit(smooth(np.arcsin(dot(fore,along).clip(-.994,.994)),1.43),-.766,.766,.042)
        normal=_continuous_normal(s,along,pad,fore,gate)
        shape=grip12.shape_at(s,'shaft',.019,tilt)
        desire=grip12.align_shape(s,shape,along,normal)
        hand=grip12.wrist_cap(s,fore,desire,.382,.429,.215)
        joint=target-mv(hand,shape.origin)
    a.hold(s,target,on=1.,close=.968,kind='shaft',axis=along,inward=normal,
            pole=hint,axis_mode='directed',radius=.019,tilt=tilt,solver='classic',name='握锤')
