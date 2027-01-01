"""S10 boundary descriptors. No raw position, joint-frame IDs, timestamps,
crop indices or animation names are fed to the scorer. Each endpoint
looks back (or forward) only into material that survives the edit.
"""
from overlap13 import *
TORSO=[1,2,3,6,9,13]
HANDS=[4,5,7,8]
LOW=[10,11,12,14,15,16]
FEET=[11,12,15,16]
def rms(v):
    return np.sqrt(np.mean(np.square(v),axis=tuple(range(1,v.ndim))))
def features(a,b,g,model):
    pred=predict(model,a,b,g)
    dt=(np.broadcast_to(np.asarray(g),len(a.fx))+1)/30.
    def parts(z):
        rel=z.vel-z.vel[:,0:1]
        first=z.fx[:,36:72].reshape(-1,12,3)*1.65
        return rel,first
    av,v1=parts(a);bv,v2=parts(b)
    # Angles are estimated from the two cropped sides; never pass a
    # known relative heading or the spatial offset across the removed gap.
    turn=pred.turn
    H=ry(turn);R=H[:,None]
    x1=a.body;x2=mv(R,b.body)
    bv=mv(R,bv)
    slow=.5*(av+bv)
    quick=.5*(v1+mv(R,v2))
    d=x2-x1
    change=bv-av
    u=mv(H,b.vel[:,0]);v=a.vel[:,0]
    dv=u-v
    avg=.5*(v+u)
    pace=length(flat(avg))
    columns=[dt,dt**2,pred.match,abs(turn),abs(turn-pred.base),abs(a.omega-b.omega),length(flat(dv)),
             abs(dv[:,1]),pace,abs(avg[:,1]),abs(a.fx[:,-1]-b.fx[:,-1]),
             length(pred.displacement-V(avg[:,0],.0,avg[:,2])*dt[:,None]),
             np.minimum(a.fx[:,-1],b.fx[:,-1]),(a.fx[:,-1]-b.fx[:,-1])]
    pos=d-slow*dt[:,None,None]
    for r in [TORSO,HANDS,LOW,FEET]:
        e=slow[:,r];f=d[:,r];w=change[:,r];ex=pos[:,r]
        columns.extend([rms(f),rms(w),rms(ex),rms(e),np.mean(dot(f,e),1),
                        rms(w)*dt,rms(e)*dt,rms(f)/np.maximum(.029,rms(e)*dt)])
    fastgap=d[:,CONDITIONS]-quick*dt[:,None,None]
    columns.extend([rms(fastgap[:,:6]),rms(fastgap[:,6:])])
    for k in [4,5,10,11,14,15]:
        columns.extend([length(pos[:,k]),length(d[:,k]),length(change[:,k])])
    def foot(z,vel,side):
        foot=11 if not side else 15
        root_y=z.fx[:,-1]/2.8+.84
        y=np.minimum(z.body[:,foot,1]+root_y-.076,z.body[:,foot+1,1]+root_y-.022)
        speed=np.minimum(length(z.vel[:,foot]),length(z.vel[:,foot+1]))
        return (np.exp(-((speed/.841)**2))*np.exp(-(np.maximum(0.,y-.048)/.14)**2),
                z.body[:,foot,2],vel[:,foot,2],y)
    st=[]
    for i in [0,1]:
        ca,za,va,ya=foot(a,av,i);cb,zb,vb,yb=foot(b,bv,i)
        st.append((ca,cb))
        columns.extend([ca*cb,abs(ca-cb),abs(za-zb),abs(va-vb),abs(ya-yb)])
    columns.append(st[0][0]*st[1][1]+st[1][0]*st[0][1])
    # Sagittal step and arm phase, with a soft speed-conditioned cadence.
    cycle=np.clip(4.695+1.123*pace,4.913,10.916)
    for j,k in [(11,15),(10,14),(5,8)]:
        v=x1[:,j,2]-x1[:,k,2]
        w=x2[:,j,2]-x2[:,k,2]
        va=(av[:,j,2]-av[:,k,2])/cycle
        vb=(bv[:,j,2]-bv[:,k,2])/cycle
        pa=np.arctan2(-va,v);pb=np.arctan2(-vb,w)
        e=wrap(pb-pa-cycle*(dt+.076))
        columns.extend([np.sin(e),np.cos(e),abs(e),np.hypot(v,va),np.hypot(w,vb)])
    y=np.column_stack(columns)
    linear=rms(pos[:,LOW])+.278*rms(pos[:,HANDS])+.31*rms(pos[:,TORSO])+.012*length(dv)
    return y.astype('f4'),pred,linear

def rank_motion(net,y):
    scaled=(y-net['center'])/net['sigma']
    hidden=np.tanh(np.clip(scaled,-6.,6.)@net['A']+net['b'])
    return (hidden@net['c']).reshape(-1)
