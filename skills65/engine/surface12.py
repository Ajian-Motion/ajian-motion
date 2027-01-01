"""Local terrain fields for the locomotion model and its viewers.
The procedural courses are new designs. An estimated reference ground,
when used, is reconstructed from measured supports and labelled separately.
"""
from phase12 import *
from kin12 import smoother
class Surface:
    def __init__(self,p):
        self.p=p
        self.cross=p.camber
        self.profile=p.profile
        self.rough=p.rough
        self.rocks=p.ridges
        self.g=p.seed
        self.len=p.distance
        self.lane=p.lane
        self.curves={}
        for label,nodes in [('h',self.profile),('x',self.lane),('s',self.cross)]:
            if len(nodes):
                a=np.asarray(nodes,float)
                assert np.all(np.diff(a[:,0])>0.)
                self.curves[label]=PchipInterpolator(a[:,0],a[:,1])
        rng=np.random.default_rng(p.seed+2001)
        self.parameters=rng.uniform(-PI,PI,5)
    def channel(self,key,z):
        if key not in self.curves:return np.asarray(z)*0.
        f=self.curves[key]
        return f(np.clip(z,f.x[0],f.x[-1]))
    def center(self,z):return self.channel('x',z)
    def __call__(self,x,z):
        x,z=np.broadcast_arrays(x,z)
        middle=self.center(z)
        cross=self.channel('s',z)
        # Camber reaches the specified gradient within the walking lane.
        y=self.channel('h',z)+.66*cross*np.tanh((x-middle)/.66)
        if self.rough:
            a,b,c,d,e=self.parameters
            z0=z+.044*np.sin(x*5.7+d)
            k=self.rough*ease(z,.15,1.12)*(1-ease(z,self.len-1.32,self.len-.13))
            y+=k*(.453*np.sin(3.58*z+1.92*x+a)+.34*np.sin(7.06*z0-4.23*x+b)
                  +.29*np.sin(10.23*x+3.1*z0+c)*np.cos(4.21*z0+d)
                  +.13*np.sin(11.69*z0+6.82*x+e))
        for rx,rz,wx,wz,v in self.rocks:
            dist=((x-rx)/wx)**2+((z-rz)/wz)**2
            y+=v*np.exp(-.78*dist**1.38)
        return y
    def points(self,p):return self(p[...,0],p[...,2])
    def slopes(self,x,z,span=.065):
        dx=(self(x+span,z)-self(x-span,z))/(2.*span)
        dz=(self(x,z+span)-self(x,z-span))/(2.*span)
        return dx,dz
    def local(self,p,angle,span=.066):
        dx,dz=self.slopes(p[...,0],p[...,2],span)
        s=np.sin(angle);c=np.cos(angle)
        return dz*c+dx*s,dx*c-dz*s
    def scene(self):
        z0=-1.175
        z1=self.len+1.44
        x=self.center(np.linspace(0.,self.len,240))
        return mesh_grid(self,(np.min(x)-1.18,np.max(x)+1.18,z0,z1))
def mesh_grid(grid,bounds,spacing=.051,title='地面'):
    x0,x1,z0,z1=bounds
    nx,nz=min(180,int(np.ceil((x1-x0)/spacing))),min(470,int(np.ceil((z1-z0)/spacing)))
    dx=(x1-x0)/nx;dz=(z1-z0)/nz
    xx,zz=np.meshgrid(np.linspace(x0,x1,nx+1),np.linspace(z0,z1,nz+1))
    a=grid(xx,zz)
    assert np.isfinite(a).all()
    return dict(kind='relief',name=title,x0=float(x0),z0=float(z0),nx=nx,nz=nz,dx=dx,dz=dz,
                heights=np.rint(a.reshape(-1)*1000.).astype(int).tolist())

def foot_slope(world,x,z,angle):
    # Regression on the supporting area avoids tracking a tiny crack or ridge
    # underneath a single toe as a large ankle tilt.
    fw=np.array([-.047,-.047,.020,.020,.102,.102,.137,.137])
    lr=np.array([-.026,.026]*4)
    angle=np.asarray(angle)
    c,s=np.cos(angle)[...,None],np.sin(angle)[...,None]
    vx=np.asarray(x)[...,None]+c*lr+s*fw;vz=np.asarray(z)[...,None]-s*lr+c*fw
    y=world(vx,vz)
    dm=y-y.mean(axis=-1,keepdims=True)
    axes=fw-fw.mean()
    forward=dm@axes/(axes@axes);cross=dm@lr/(lr@lr)
    err=dm-forward[...,None]*axes-cross[...,None]*lr
    return forward,cross,np.max(abs(err),axis=-1)
def angles(world,anchor,yaw):
    long,side,noise=foot_slope(world,anchor[...,0],anchor[...,2],yaw)
    return -.462*np.tanh(np.arctan(long)/.475),.282*np.tanh(np.arctan(side)/.295),noise

def toe_patches(p,toe,roll=0.,fine=True):
    """Heel/ball/forefoot vectors relative to ankle, before horizontal heading."""
    p,toe,roll=np.broadcast_arrays(p,toe,roll)
    n=len(p)
    # AC02's heel and toe joints have a slight horizontal offset.
    heel=xyz(p,0,roll)
    fore=xyz(toe,0,roll)
    front=mv(heel,V(0.,-.05370,.09666))
    y=-.0742
    points=[mv(heel,np.array([0.,y,-.025])),mv(heel,np.array([0.,y,.04])),
         front+mv(fore,np.array([0.,-.0195,.001])),front+mv(fore,np.array([0.,-.0152,.055]))]
    if fine:
        for bias in [-.027,.027]:
            points.append(points[0]+mv(heel,V(bias,0.,0.)))
            points.append(points[2]+mv(fore,V(bias,0.,0.)))
    return np.stack(points,axis=1)
def need_y(world,ank,yaw,p,toe,roll,fine=True):
    p=mv(ry(yaw)[:,None],toe_patches(p,toe,roll,fine))
    ground=world(ank[:,0,None]+p[:,:,0],ank[:,2,None]+p[:,:,2])
    height=ground-p[:,:,1]
    # Small clearance at rough contacts; the soft maximum remains smooth
    # at a change of the supporting patch from heel to toe.
    return .0016*np.logaddexp.reduce(height/.0016,axis=-1)+.00064
