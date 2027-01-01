"""Regularise the *correction* in the tangents of each knee and hip.
The pose and the actual span of a step are never low-pass filtered.
"""
from seam_stance13 import *
def trim_change(source,new,h,sigma=.024,cap=.163):
    y=source.copy()
    p,r=fk(source,False)
    v,s=fk(new,False)
    w=lin(np.arange(len(y)),0.,max(2.,.062*h))
    edge=smoother(w)*smoother(w[::-1])
    pay=source[:,1]-new[:,1]
    origin=source[:,:3].copy()
    origin[:,1]-=smooth(pay,sigma*h)*edge
    z=local(source)
    changes=[]
    for j in (69,70,83,84):
        d=rotvec(tr(r[j])@s[j])
        amp=length(d)
        d=d*np.minimum(1.,cap/np.maximum(amp,.0001))[:,None]
        change=smooth(d,sigma*h)*edge[:,None]
        changes.append(length(change))
        s[j]=r[j]@expv(change)
    for j in (69,70,71,83,84,85):
        parent_world=r[par[j]]if j in (69,83)else s[par[j]]
        z[:,index[j]]=tr(parent_world)@s[j]
    cmds=quat(tr(B[par[ids]])@z@B[ids])
    y[:,3:]=qtime(cmds).reshape(len(y),-1)
    y[:,:3]=origin
    y[[0,-1]]=source[[0,-1]]
    return y
def cost_of_adjustment(src,target,h):
    left=local(src)[:,bi[[13,14,15,17,18,19]]]
    right=local(target)[:,bi[[13,14,15,17,18,19]]]
    base=rotvec(tr(left[:-1])@left[1:])*h/RAD
    new=rotvec(tr(right[:-1])@right[1:])*h/RAD
    vel=length(new-base)
    acc=length(np.diff(new-base,axis=0))*h
    jolt=length(np.diff(new-base,2,axis=0))*h*h
    return dict(v=float(vel.max()),a=float(acc.max()),j=float(jolt.max()))
def protect_link(base,z,h,sigma=.024,v_lim=124.,a_lim=4950.,j_lim=253000.):
    out=trim_change(base,z,h,sigma)
    c=cost_of_adjustment(base,out,h)
    rate=min(1.,v_lim/(c['v']+.0001),a_lim/(c['a']+.0001),j_lim/(c['j']+.0001))
    if rate<1.:
        r,s=local(base),local(out)
        pose=blend(r,s,rate)
        cmd=qtime(quat(tr(B[par[ids]])@pose@B[ids]))
        out=np.column_stack([mix(base[:,:3],out[:,:3],rate),cmd.reshape(len(out),-1)])
    return out,rate
def flex(x,a,sigma=.023,weight=.981,settings=None,safe=True):
    settings=settings or dict(stick=1.36,penalty=45.,strong=.0084,slope=.0136)
    raw,a=adjust_stance(x,a,weight,settings)
    n=a.hz
    result=x.copy()
    for w in a.windows:
        section=slice(max(0,w.joint-int(np.floor(n*.754))),w.joint+int(np.ceil(n*.754))+1)
        if safe:
            result[section],w.factor=protect_link(x[section],raw[section],n,sigma)
        else:
            result[section]=trim_change(x[section],raw[section],n,sigma);w.factor=1.
    a.root=result[:,:3]
    return fixq(result),a
