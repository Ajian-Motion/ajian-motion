"""Static posture and conditional coordination for unilateral upper loads.
No references, original poses or task scripts are read at runtime.
"""
import numpy as np
from pathlib import Path
from functools import lru_cache
ROOT=Path(__file__).resolve().parent/'weights'
KINDS=('sack','beam','brace','strap')
def inputs(phase,velocity,hz,turn,mode):
    """Normalized speed in leg lengths/s. Turn rate in rad/s toward support."""
    code=np.eye(len(KINDS))[KINDS.index(mode)]
    p,v,h,u=np.broadcast_arrays(phase,velocity,hz,turn)
    return np.column_stack([p,v,h,u,np.broadcast_to(code,(p.size,len(KINDS)))])
def phase_terms(u,n):
    a=2.*np.pi*u[:,None]*np.arange(1,n+1)
    return np.column_stack([np.ones(len(u)),np.cos(a),np.sin(a)])
def features(x,case):
    phase,v,f,w=x[:,:4].T
    basis=x[:,4:8]
    o=np.ones(len(v))
    speed=np.tanh((v-2.16)/2.01)
    step=np.tanh((f-.987)/.528)
    turn=np.tanh(w*.477)
    shift=speed*turn
    curves=np.column_stack([speed,step,turn])
    if case==0:return np.column_stack([o,curves])
    role=1.634*basis
    if case==1:return np.column_stack([o,role])
    if case==2:return np.column_stack([o,role,curves])
    if case==3:return np.column_stack([o,role,curves,shift,turn**2,speed*step])
    if case==4:return np.column_stack([o,role,curves,.75*shift,turn**2,speed*step,role*speed[:,None]])
    if case==5:
        mask=basis[:,2]
        return np.column_stack([o,role,.56*step,turn,speed*mask,step*mask,turn**2,shift])
    if case==6:return np.column_stack([o,role,step,speed,speed*step,turn,shift,np.abs(turn),np.tanh(5*speed),role*step[:,None]])
    if case>=7:
        shift2=np.tanh((v-4.55)/2.08)
        first=np.column_stack([o,speed,step,turn,shift,turn**2,speed*step,shift2])
        if case==7:return first
        if case==8:return np.column_stack([first,shift2*step,shift2*turn,(f-1.)**2,speed**2,
                                    np.tanh((v-3.47)*2.3),np.tanh((v-1.53)*2.2),np.tanh((v-5.17)*1.87)])
        if case==9:return np.column_stack([o,role,step*basis[:,2],turn,speed*basis[:,2],turn**2,shift])
        if case==10:
            walking=np.clip((v-2.18)/4.6,-.43,1.11)
            return np.column_stack([o,role,turn,turn**2,shift,basis[:,2]*speed,basis[:,2]*step,role*walking[:,None]])
        if case==11:
            walking=np.tanh((v-2.41)/2.)
            return np.column_stack([o,role,turn,shift,turn**2,role*walking[:,None],role*step[:,None],role*turn[:,None]])
    raise ValueError('unknown features')
def design(x,model):
    vals=features(x,int(model['mode']))
    u=phase_terms(x[:,0],int(model['order']))
    if 'layers'in model:return np.column_stack([vals[:,1:],u[:,1:]])
    return (vals[:,None]*u[:,:,None]).reshape(len(x),-1)
@lru_cache(12)
def load(name):
    if name not in ('plain','mean','cycle','ridge','neural','enriched','role','field','posture','motion','turn','delta','neutral','combined','initial','spine','velocity'):
        raise ValueError('unknown carriage model')
    with np.load(ROOT/('support_'+name+'.npz'),allow_pickle=False)as z:return dict(z)
def predict(x,model='ridge'):
    d=load(model)if isinstance(model,str)else model
    q=np.atleast_2d(np.asarray(x,dtype=float))
    if q.shape[1]!=8 or not np.isfinite(q).all():raise ValueError('expected eight finite inputs')
    z=design(q,d)
    if 'layers'not in d:
        out=z@d['coef']
        if 'residual'in d:
            prior={'mode':int(d['prior']), 'order':int(d['terms'])}
            out+=design(q,prior)@d['residual']
        return out
    for j in range(int(d['layers'])):
        z=z@d['W'+str(j)]+d['b'+str(j)]
        if j+1<int(d['layers']):z=z/(1+np.exp(-z.clip(-30.,30.)))
    return z*d['scale']+d['mean']
