/* Whole-body physics for the portable skeleton. Pure functions. No file, clock or network access.
   In: a body with weight, when each part of the soles touches the floor, and a rough movement.
   Out: the nearest movement that gravity, the floor and the muscles can produce.

   A cubic spline holds the movement. Each frame sees three neighbouring poses and its own floor forces.
   The forces are solved away frame by frame, which leaves one banded system for the whole movement. */
'use strict';
const Physics=(()=>{
 const F64=n=>new Float64Array(n);

 // Rotation by a vector, and the axes about which each of its components turns the frame.
 function turn(x,y,z,R,J){
  const s=x*x+y*y+z*z,t=Math.sqrt(s);
  let a,b,c;
  if(t<1e-3){a=1-s/6;b=.5-s/24;c=1/6-s/120}
  else{a=Math.sin(t)/t;b=(1-Math.cos(t))/s;c=(1-a)/s}
  const d=1-b*s;
  R[0]=d+b*x*x;R[1]=b*x*y-a*z;R[2]=b*x*z+a*y;
  R[3]=b*x*y+a*z;R[4]=d+b*y*y;R[5]=b*y*z-a*x;
  R[6]=b*x*z-a*y;R[7]=b*y*z+a*x;R[8]=d+b*z*z;
  J[0]=a+c*x*x;J[1]=c*x*y-b*z;J[2]=c*x*z+b*y;
  J[3]=c*x*y+b*z;J[4]=a+c*y*y;J[5]=c*y*z-b*x;
  J[6]=c*x*z-b*y;J[7]=c*y*z+b*x;J[8]=a+c*z*z
 }
 // out[o..] = A[a..] B[b..], three by three
 function times(A,a,B,b,out,o){
  for(let i=0;i<9;i+=3){
   const x=A[a+i],y=A[a+i+1],z=A[a+i+2];
   out[o+i]=x*B[b]+y*B[b+3]+z*B[b+6];
   out[o+i+1]=x*B[b+1]+y*B[b+4]+z*B[b+7];
   out[o+i+2]=x*B[b+2]+y*B[b+5]+z*B[b+8]
  }
 }

 // Uniform cubic spline with a control pose every third frame. Four neighbours shape each frame.
 function spline(n,every=3){
  const spans=Math.max(1,Math.ceil((n-1)/every)),size=spans+3,start=new Int32Array(n),weight=F64(4*n);
  for(let t=0;t<n;t++){
   const x=t*spans/(n-1),i=Math.min(spans-1,Math.floor(x+1e-9)),w=[1,0,0,0];
   const knot=k=>Math.max(0,Math.min(spans,k-3));
   for(let d=1;d<4;d++){
    let saved=0;
    for(let r=0;r<d;r++){
     const hi=knot(i+3+r+1),lo=knot(i+3+1-d+r),v=w[r]/(hi-lo);
     w[r]=saved+(hi-x)*v;saved=(x-lo)*v
    }
    w[d]=saved
   }
   start[t]=i;for(let k=0;k<4;k++)weight[4*t+k]=w[k]
  }
  return {size,start,weight}
 }
 function ring(n,every=3){
  const size=Math.floor((n-1)/every)+4,start=new Int32Array(n),weight=F64(4*n);
  for(let t=0;t<n;t++){
   const i=Math.floor(t/every),u=t/every-i,v=1-u;
   start[t]=i;weight.set([v*v*v/6,(3*u*u*u-6*u*u+4)/6,(3*v*v*v-6*v*v+4)/6,u*u*u/6],4*t)
  }
  return {size,start,weight}
 }
 function evaluate(basis,c,width,out){
  const n=basis.start.length;
  for(let t=0;t<n;t++){
   const s=basis.start[t]*width,o=t*width,w=basis.weight,a=w[4*t],b=w[4*t+1],d=w[4*t+2],e=w[4*t+3];
   for(let k=0;k<width;k++)out[o+k]=a*c[s+k]+b*c[s+width+k]+d*c[s+2*width+k]+e*c[s+3*width+k]
  }
  return out
 }

 // Cholesky of a matrix whose every block of nz unknowns meets only itself and the four blocks before it.
 // Block p keeps nz rows of 5nz numbers: columns from block p-4 up to p. Three rows meet three rows at a time.
 function factor(B,nz,p,reach=4){
  const w=(reach+1)*nz,R=p*nz*w,q0=Math.max(0,p-reach);
  for(let a=0;a<nz;a+=3){
   const i0=R+a*w,i1=i0+w,i2=i1+w;
   for(let q=q0;q<=p;q++){
    const Q=q*nz*w,move=(p-q)*nz,own=(q-p+reach)*nz,from=(q0-p+reach)*nz;     // column c of row i sits at c, of row j at c+move
    for(let b=0;b<(q<p?nz:a+1);b+=3){
     const j0=Q+b*w+move,j1=j0+w,j2=j1+w,c=own+b;
     let s00=B[i0+c],s01=B[i0+c+1],s02=B[i0+c+2],s10=B[i1+c],s11=B[i1+c+1],s12=B[i1+c+2],s20=B[i2+c],s21=B[i2+c+1],s22=B[i2+c+2];
     for(let k=from;k<c;k++){
      const x0=B[i0+k],x1=B[i1+k],x2=B[i2+k],y0=B[j0+k],y1=B[j1+k],y2=B[j2+k];
      s00-=x0*y0;s01-=x0*y1;s02-=x0*y2;s10-=x1*y0;s11-=x1*y1;s12-=x1*y2;s20-=x2*y0;s21-=x2*y1;s22-=x2*y2
     }
     if(q<p||b<a){
      const d0=1/B[j0+c],l10=B[j1+c],d1=1/B[j1+c+1],l20=B[j2+c],l21=B[j2+c+1],d2=1/B[j2+c+2];
      s00*=d0;s10*=d0;s20*=d0;s01=(s01-s00*l10)*d1;s11=(s11-s10*l10)*d1;s21=(s21-s20*l10)*d1;
      B[i0+c]=s00;B[i1+c]=s10;B[i2+c]=s20;B[i0+c+1]=s01;B[i1+c+1]=s11;B[i2+c+1]=s21;
      B[i0+c+2]=(s02-s00*l20-s01*l21)*d2;B[i1+c+2]=(s12-s10*l20-s11*l21)*d2;B[i2+c+2]=(s22-s20*l20-s21*l21)*d2
     }else{
      if(!(s00>0))return false;
      s00=Math.sqrt(s00);s10/=s00;s20/=s00;s11-=s10*s10;if(!(s11>0))return false;
      s11=Math.sqrt(s11);s21=(s21-s20*s10)/s11;s22-=s20*s20+s21*s21;if(!(s22>0))return false;
      B[i0+c]=s00;B[i1+c]=s10;B[i1+c+1]=s11;B[i2+c]=s20;B[i2+c+1]=s21;B[i2+c+2]=Math.sqrt(s22)
     }
    }
   }
  }
  return true
 }
 function forward(B,nz,blocks,x,reach=4){
  const w=(reach+1)*nz;
  for(let p=0;p<blocks;p++)for(let a=0;a<nz;a++){
   const r=(p*nz+a)*w,o=(p-reach)*nz,end=reach*nz+a;let s=x[p*nz+a];
   for(let k=Math.max(0,-o);k<end;k++)s-=B[r+k]*x[o+k];
   x[p*nz+a]=s/B[r+end]
  }
 }
 function backward(B,nz,blocks,x,reach=4){
  const w=(reach+1)*nz;
  for(let p=blocks-1;p>=0;p--)for(let a=nz-1;a>=0;a--){
   const r=(p*nz+a)*w,o=(p-reach)*nz,end=reach*nz+a,v=x[p*nz+a]/=B[r+end];
   for(let k=Math.max(0,-o);k<end;k++)x[o+k]-=B[r+k]*v
  }
 }

 function create(body){
  const nj=body.parent.length,nc=body.contacts.length,parent=body.parent,offset=F64(3*nj);
  const first=new Int32Array(nj),count=Int32Array.from(body.freedom),mass=F64(nj),limit=F64(nj);
  const stance=Float64Array.from(body.stance.flat()),hinge=body.hinge;
  let nd=0;
  for(let j=0;j<nj;j++){
   first[j]=nd;nd+=count[j];limit[j]=body.strength[j];
   for(let k=0;k<3;k++)offset[3*j+k]=body.offset[j][k]
  }
  const carries=(a,b)=>{for(;b>=0;b=parent[b])if(a===b)return true;return false};
  const chain=j=>{const out=[];for(;j>=0;j=parent[j])out.unshift(j);return out};
  const segments=body.segments.map(s=>({j:s.joint,m:s.mass,f:Float64Array.from(s.first),S:Float64Array.from(s.second)}));
  for(const s of segments)for(let j=s.j;j>=0;j=parent[j])mass[j]+=s.m;
  const spot=body.contacts.map(c=>({j:c.joint,o:c.offset,path:chain(c.joint)}));
  const low=F64(nd).fill(-1e9),high=F64(nd).fill(1e9);
  for(let k=6;k<nd;k++){low[k]=body.low[k-6];high[k]=body.high[k-6]}
  const limbs=body.capsules.map(c=>({j:c.joint,a:c.ends[0],b:c.ends[1],r:c.radius})),pairs=body.apart,tip=F64(6*limbs.length);
  // For the effort at joint j: every joint whose movement matters, and the deeper of the two.
  const related=Array.from({length:nj},(_,j)=>{
   const out=[];
   for(let i=0;i<nj;i++){if(carries(i,j))out.push([i,j]);else if(carries(j,i))out.push([i,i])}
   return out
  });

  // Left and right share one set of unknowns when the move is symmetric.
  function reduction(mirror){
   const into=new Int32Array(nd).fill(-1),sign=F64(nd),name=body.names;
   let nz=0;
   if(!mirror){for(let k=0;k<nd;k++){into[k]=k;sign[k]=1}return {into,sign,nz:nd,twin:null}}
   const other=j=>{
    const s=name[j],t=s.startsWith('left')?'right'+s.slice(4):s.startsWith('right')?'left'+s.slice(5):s;
    return name.indexOf(t)
   };
   for(const k of [1,2,3]){into[k]=nz++;sign[k]=1}
   for(let j=1;j<nj;j++){
    const o=other(j),a=first[j],b=first[o];
    if(o===j){into[a]=nz++;sign[a]=1;continue}
    if(name[j].startsWith('right'))continue;
    for(let k=0;k<count[j];k++){into[a+k]=into[b+k]=nz++;sign[a+k]=1;sign[b+k]=k?-1:1}
   }
   return {into,sign,nz,twin:other}
  }

  const state=n=>({n,P:F64(n*nj*3),R:F64(n*nj*9),A:F64(n*nd*3),MC:F64(n*nj*3),K0:F64(n*nj*9),K1:F64(n*nj*9),C:F64(n*nc*3)});

  // Joints, turning axes, sole points, and for the part of the body beyond each joint its first moment MC
  // and the products of position with position in the same (K0) and in the next frame (K1).
  const E=F64(9),J=F64(9),RS=F64(9);
  function place(S,q,ref){
   const {n,P,R,A,MC,K0,K1,C}=S;
   MC.fill(0);K0.fill(0);K1.fill(0);
   for(let t=0;t<n;t++){
    for(let j=0;j<nj;j++){
     const v=t*nj+j,p=3*v,h=t*nj+parent[j];
     let k=t*nd+first[j],M=R,m=9*h;
     if(j){
      const x=offset[3*j],y=offset[3*j+1],z=offset[3*j+2];
      for(let i=0;i<3;i++)P[p+i]=P[3*h+i]+R[m+3*i]*x+R[m+3*i+1]*y+R[m+3*i+2]*z
     }else{
      P[p]=q[k];P[p+1]=q[k+1];P[p+2]=q[k+2];
      A[3*k]=A[3*k+4]=A[3*k+8]=1;k+=3;M=ref;m=9*t
     }
     // From the parent's frame: turn away from the stance, then the stance itself.
     if(count[j]===1){
      const [x,y,z]=hinge[j],a=q[k];
      turn(a*x,a*y,a*z,E,J);times(M,m,E,0,RS,0);times(RS,0,stance,9*j,R,9*v);
      for(let i=0;i<3;i++)A[3*k+i]=M[m+3*i]*x+M[m+3*i+1]*y+M[m+3*i+2]*z
     }else{
      turn(q[k],q[k+1],q[k+2],E,J);times(M,m,E,0,RS,0);times(RS,0,stance,9*j,R,9*v);
      for(let i=0;i<3;i++){
       const a=M[m+3*i],b=M[m+3*i+1],d=M[m+3*i+2];
       for(let l=0;l<3;l++)A[3*(k+l)+i]=a*J[l]+b*J[3+l]+d*J[6+l]
      }
     }
    }
    for(let c=0;c<nc;c++){
     const v=t*nj+spot[c].j,r=9*v,[x,y,z]=spot[c].o;
     for(let i=0;i<3;i++)C[3*(t*nc+c)+i]=P[3*v+i]+R[r+3*i]*x+R[r+3*i+1]*y+R[r+3*i+2]*z
    }
   }
   for(const {j,m,f,S:Q} of segments)for(let t=0;t<n;t++){
    const v=t*nj+j,p=3*v,r=9*v,px=P[p],py=P[p+1],pz=P[p+2];
    const x=R[r]*f[0]+R[r+1]*f[1]+R[r+2]*f[2],y=R[r+3]*f[0]+R[r+4]*f[1]+R[r+5]*f[2],z=R[r+6]*f[0]+R[r+7]*f[1]+R[r+8]*f[2];
    MC[p]+=m*px+x;MC[p+1]+=m*py+y;MC[p+2]+=m*pz+z;
    times(R,r,Q,0,RS,0);
    for(let ahead=0;ahead<2;ahead++){
     if(t+ahead>=n)break;
     const w=v+ahead*nj,b=9*w,K=ahead?K1:K0;
     for(let i=0;i<3;i++){
      const g=R[b+3*i],h=R[b+3*i+1],l=R[b+3*i+2],o=P[3*w+i],u=m*o+g*f[0]+h*f[1]+l*f[2];
      K[r+i]+=px*u+x*o+RS[0]*g+RS[1]*h+RS[2]*l;
      K[r+3+i]+=py*u+y*o+RS[3]*g+RS[4]*h+RS[5]*l;
      K[r+6+i]+=pz*u+z*o+RS[6]*g+RS[7]*h+RS[8]*l
     }
    }
   }
   for(let t=0;t<n;t++)for(let j=nj-1;j>0;j--){
    const v=t*nj+j,h=t*nj+parent[j];
    for(let i=0;i<3;i++)MC[3*h+i]+=MC[3*v+i];
    for(let i=0;i<9;i++){K0[9*h+i]+=K0[9*v+i];K1[9*h+i]+=K1[9*v+i]}
   }
  }

  // How long each frame lasts (gap to the next one), and the weights of its three neighbours in an acceleration.
  // With one length for all, these are exactly 1/dt/dt and 1, -2, 1.
  function timing(plan){
   const {n,dt,gravity,clock}=plan;
   if(plan.time)return plan.time;
   const time=plan.time={gravity,gap:F64(n).fill(dt),mid:F64(n).fill(dt),al:F64(n).fill(1/(dt*dt*gravity)),fore:F64(n).fill(1),back:F64(n).fill(1)};
   if(clock)for(let t=0;t<n;t++)tick(time,t,clock[Math.min(t,n-2)],clock[Math.max(0,t-1)]);
   return time
  }
  function tick(time,t,h,p){
   time.gap[t]=h;time.mid[t]=.5*(h+p);time.al[t]=1/(h*p*time.gravity);time.fore[t]=2*p/(h+p);time.back[t]=2*h/(h+p)
  }
  // Clocks as unknowns: the logarithm of a frame's length runs straight from node to node. plan.pace holds the nodes x,
  // which of them are free, and for each frame the node before it and the share of the next one. -1: a length that stays.
  function dress(plan,x){
   const {n,clock,pace:{node,share,length}}=plan,time=timing(plan);
   for(let t=0;t<n-1;t++)clock[t]=node[t]<0?length[t]:Math.exp(x[node[t]]+(x[node[t]+1]-x[node[t]])*share[t]);
   for(let t=0;t<n;t++)tick(time,t,clock[Math.min(t,n-2)],clock[Math.max(0,t-1)])
  }

  // What the part beyond each joint needs from that joint in frame t: a force, and moments about the origin.
  // Units: body weights and metres. The first entry is what the whole body still lacks once the floor has pushed.
  const need=F64(3*nj),moment=F64(9*nj),effort=F64(3*nj),hit=F64(3);
  function dynamics(S,plan,F,t){
   const {P,MC,K0,K1,C}=S,time=timing(plan),al=time.al[t],fore=time.fore[t],back=time.back[t];
   for(let j=0;j<nj;j++){
    const v=t*nj+j,p=3*v,k=9*v,b=9*(v-nj),g=9*j;
    for(let i=0;i<3;i++)need[3*j+i]=al*(fore*MC[p+3*nj+i]+back*MC[p-3*nj+i]-2*MC[p+i]);
    need[3*j+1]+=mass[j];
    for(let i=0;i<3;i++)for(let l=0;l<3;l++)moment[g+3*i+l]=al*(fore*K1[k+3*i+l]+back*K1[b+3*l+i]-2*K0[k+3*i+l]);
    moment[g+1]+=MC[p];moment[g+4]+=MC[p+1];moment[g+7]+=MC[p+2]
   }
   for(let c=0;c<nc;c++){
    if(!plan.on[t*nc+c])continue;
    const o=3*(t*nc+c),x=F[o],y=F[o+1],z=F[o+2];
    for(let j=spot[c].j;j>=0;j=parent[j]){
     need[3*j]-=x;need[3*j+1]-=y;need[3*j+2]-=z;
     for(let i=0;i<3;i++){const u=C[o+i];moment[9*j+3*i]-=u*x;moment[9*j+3*i+1]-=u*y;moment[9*j+3*i+2]-=u*z}
    }
   }
   if(plan.push){
    const {impulse,j:joint,o}=plan.push,x=impulse[3*t]/time.mid[t],y=impulse[3*t+1]/time.mid[t],z=impulse[3*t+2]/time.mid[t];
    if(x||y||z){
     const v=t*nj+joint,r=9*v;
     for(let i=0;i<3;i++)hit[i]=P[3*v+i]+S.R[r+3*i]*o[0]+S.R[r+3*i+1]*o[1]+S.R[r+3*i+2]*o[2];
     for(let j=joint;j>=0;j=parent[j]){
      need[3*j]-=x;need[3*j+1]-=y;need[3*j+2]-=z;
      for(let i=0;i<3;i++){const u=hit[i];moment[9*j+3*i]-=u*x;moment[9*j+3*i+1]-=u*y;moment[9*j+3*i+2]-=u*z}
     }
    }
   }
   for(let j=0;j<nj;j++){
    const g=9*j,p=3*(j?t*nj+j:t*nj),at=j?P:MC;    // the whole body turns about its mass centre
    const x=at[p],y=at[p+1],z=at[p+2],fx=need[3*j],fy=need[3*j+1],fz=need[3*j+2];
    effort[3*j]=moment[g+5]-moment[g+7]-(y*fz-z*fy);
    effort[3*j+1]=moment[g+6]-moment[g+2]-(z*fx-x*fz);
    effort[3*j+2]=moment[g+1]-moment[g+3]-(x*fy-y*fx)
   }
  }

  const fast=F64(nd).fill(1e9);
  for(let j=1;j<nj;j++)for(let k=0;k<count[j];k++)fast[first[j]+k]=body.speed[j];
  // Arms are light and would whip about at next to no cost, so their paths are held smoother than the rest.
  const stiff=F64(nd).fill(2e-3);
  body.names.forEach((name,j)=>{if(/Arm|Shoulder|Hand/.test(name))stiff.fill(.5,first[j],first[j]+count[j])});
  // Weights of the soft requests. The laws of motion have their own weight, which grows as the solve goes on.
  const soft={effort:.05,strain:80,floor:3e4,grip:400,clear:3e3,range:600,push:3e3,even:.1,ease:1e-5,apart:2e4,rush:1,close:1e-8};
  const MU=.9;
  // How far a sole's force lies outside the friction cone, squared. Smooth everywhere, also where a sole is unloaded.
  function outside(x,y,z){
   const f=Math.sqrt(x*x+z*z),slip=f-MU*y;
   return slip<=0?0:MU*f<=-y?(1+MU*MU)*(f*f+y*y):slip*slip
  }
  const at=(S,t,j,o,out)=>{
   const v=t*nj+j,r=9*v;
   for(let i=0;i<3;i++)out[i]=S.P[3*v+i]+S.R[r+3*i]*o[0]+S.R[r+3*i+1]*o[1]+S.R[r+3*i+2]*o[2]
  };
  const X=F64(3),Y=F64(3);
  // Both ends of every limb in frame t, then the nearest points X and Y of two limbs. Returns how deep they overlap.
  function limbsAt(S,t){
   limbs.forEach((c,i)=>{at(S,t,c.j,c.a,X);at(S,t,c.j,c.b,Y);for(let k=0;k<3;k++){tip[6*i+k]=X[k];tip[6*i+3+k]=Y[k]}})
  }
  function overlap(i,k){
   const o=6*i,p=6*k,ux=tip[o+3]-tip[o],uy=tip[o+4]-tip[o+1],uz=tip[o+5]-tip[o+2],vx=tip[p+3]-tip[p],vy=tip[p+4]-tip[p+1],vz=tip[p+5]-tip[p+2];
   const wx=tip[o]-tip[p],wy=tip[o+1]-tip[p+1],wz=tip[o+2]-tip[p+2],a=ux*ux+uy*uy+uz*uz,e=vx*vx+vy*vy+vz*vz,b=ux*vx+uy*vy+uz*vz;
   const c=ux*wx+uy*wy+uz*wz,f=vx*wx+vy*wy+vz*wz,d=a*e-b*b;
   let s=d>1e-9*a*e?Math.max(0,Math.min(1,(b*f-c*e)/d)):.5,v=(b*s+f)/e;
   if(v<0){v=0;s=Math.max(0,Math.min(1,-c/a))}else if(v>1){v=1;s=Math.max(0,Math.min(1,(b-c)/a))}
   X[0]=tip[o]+s*ux;X[1]=tip[o+1]+s*uy;X[2]=tip[o+2]+s*uz;Y[0]=tip[p]+v*vx;Y[1]=tip[p+1]+v*vy;Y[2]=tip[p+2]+v*vz;
   return limbs[i].r+limbs[k].r-Math.sqrt((X[0]-Y[0])**2+(X[1]-Y[1])**2+(X[2]-Y[2])**2+1e-8)
  }

  const ONE=F64(nj).fill(1),carried=F64(3);
  // Something in the frame of a joint, as the world sees it now, and back.
  const outward=(R,r,e,o)=>{for(let i=0;i<3;i++)carried[i]=R[r+3*i]*e[o]+R[r+3*i+1]*e[o+1]+R[r+3*i+2]*e[o+2];return carried};
  // What the joints exert in frame t, each in its own frame. Needs dynamics() of the frame.
  function pull(S,t,out,o=0){for(let j=0;j<nj;j++)for(let i=0,r=9*(t*nj+j);i<3;i++)out[o+3*j+i]=S.R[r+i]*effort[3*j]+S.R[r+3+i]*effort[3*j+1]+S.R[r+6+i]*effort[3*j+2]}
  function cost(S,q,F,plan,W){
   let total=0;for(let t=1;t<plan.n-1;t++)total+=costAt(S,q,F,plan,W,t);
   return .5*total
  }
  function costAt(S,q,F,plan,W,t){
   const {on,floor,rest,restW,key,keyW,still,clock,aim,brake,muscle,price=ONE}=plan,{P,C}=S,time=timing(plan);
   dynamics(S,plan,F,t);
   const dt=time.gap[t],mid=time.mid[t],pause=clock?Math.sqrt(dt*mid):dt,fore=time.fore[t],back=time.back[t];
   let e=0;
   for(let i=0;i<3;i++){const a=need[i],b=effort[i];e+=W*(a*a+3*b*b)}
   for(let j=1;j<nj;j++){
    const s=plan.gravity/limit[j],x=s*effort[3*j],y=s*effort[3*j+1],z=s*effort[3*j+2],m=x*x+y*y+z*z,over=Math.sqrt(m+1e-8)-1;
    if(muscle&&muscle[6*j]){
     const r=9*(t*nj+j),R=S.R;
     for(let k=0;k<3;k++){const u=R[r+k]*x+R[r+3+k]*y+R[r+6+k]*z;e+=soft.effort*muscle[6*j+2*k+(u<0?1:0)]*u*u}
    }else e+=soft.effort*price[j]*m;
    if(over>0)e+=soft.strain*over*over;
    if(aim&&aim.w[t]){const v=t*nj+j,held=outward(S.R,9*v,aim.e,3*v);for(let i=0;i<3;i++){const u=s*(effort[3*j+i]-held[i]);e+=aim.w[t]*u*u}}
   }
   for(let c=0;c<nc;c++){
    const o=3*(t*nc+c),h=C[o+1]-floor[t*nc+c];
    if(on[t*nc+c]){
     e+=soft.floor*h*h;
     e+=soft.push*outside(F[o],F[o+1],F[o+2]);
     for(let i=0;i<3;i++)e+=soft.even*F[o+i]*F[o+i];
     if(on[(t+1)*nc+c])for(let i=0;i<3;i++){const u=(C[o+3*nc+i]-C[o+i])/pause;e+=soft.grip*u*u}
    }else{
     if(h<0)e+=soft.floor*h*h;
     if(brake&&brake[t*nc+c])for(let i=0;i<3;i+=2){const u=(C[o+3*nc+i]-C[o+i])/pause;e+=brake[t*nc+c]*u*u}
    }
   }
   for(let j=0;j<nj;j++){const h=plan.clear[j]-P[3*(t*nj+j)+1];if(h>0)e+=soft.clear*h*h}
   limbsAt(S,t);
   for(const [i,k] of pairs){const d=overlap(i,k);if(d>0)e+=soft.apart*d*d}
   for(const p of plan.holds){
    const w=p.w[t];if(!w)continue;
    at(S,t,p.a,p.ao,X);at(S,t,p.b,p.bo,Y);
    e+=w*((X[0]-Y[0])**2+(X[1]-Y[1])**2+(X[2]-Y[2])**2)
   }
   if(plan.ties)for(const p of plan.ties){const u=q[t*nd+p.a]-p.by[t]*q[t*nd+p.b]-p.base[t];e+=p.w[t]*u*u}
   e*=mid;
   const hush=still[t]*still[t]/dt,ease=clock?soft.ease*mid*(time.al[t]*plan.gravity)**2:soft.ease/(dt*dt*dt);
   for(let k=0,o=t*nd;k<nd;k++,o++){
    const v=q[o],u=q[o+nd]-v,a=fore*u-back*v+back*q[o-nd],r=v-rest[k],g=v-key[o],hi=v-high[k],lo=low[k]-v,rush=Math.abs(u)-fast[k]*dt;
    e+=hush*u*u+ease*a*a+restW[k]*mid*r*r+keyW[o]*g*g;
    if(rush>0)e+=soft.rush/dt*rush*rush;
    if(hi>0)e+=soft.range*mid*hi*hi;else if(lo>0)e+=soft.range*mid*lo*lo
   }
   if(plan.wish)for(let i=0;i<2;i++){const o=3*t*nj+2*i,u=S.MC[o+3*nj]-S.MC[o]-plan.wish.v[2*t+i]*dt;e+=plan.wish.w[t]/dt*u*u}
   return e
  }

  // Third differences of the control poses, a light hand on wobble between frames. pace: how fast time runs there.
  const D3=[-1,3,-3,1];
  function paces(plan,out){
   const {clock,n}=plan;out.fill(plan.loop?(1/60/plan.dt)**5:1);
   if(clock)for(let p=0;p<out.length;p++)out[p]=(1/60/length(plan,p))**5;
   return out
  }
  const length=({clock,n},p)=>(clock[Math.min(3*p,n-2)]+clock[Math.min(3*p+1,n-2)]+clock[Math.min(3*p+2,n-2)])/3;

  // One solve. Yields often, so a page can keep drawing while it runs.
  function* solve(plan,guess,{stages=[[30,8],[1000,10],[30000,40]],enough=1e-3,forces=null,control=null,watch=null,slope=false}={}){
   const {n,on,floor,ref,loop,ends,aim,clock,pace:clocks}=plan,{into,sign,nz:real}=reduction(plan.mirror),nz=3*Math.ceil(real/3),T3=3*nz,time=timing(plan),{gap,mid,al,fore,back}=time;
   const tied=loop||ends,basis=tied?ring(n):spline(n),nk=basis.size,blocks=loop?loop.blocks:ends?ends.last-ends.first+1:nk,reach=loop?blocks-1:4,W5=(reach+1)*nz,m=blocks*nz;
   // In a loop the control poses beyond the last are the first ones again, seen in a mirror and further along.
   // Between two fixed ends the first poses are given, and so are the last, except that they may slide along the floor.
   const home=new Int32Array(nk*nz),sense=F64(nk*nz).fill(1),lead0=ends?ends.first:0;
   for(let p=0;p<nk;p++)for(let a=0;a<nz;a++){
    const w=loop?Math.floor(p/blocks):0;let k=a,s=1;
    for(let i=0;i<w;i++){s*=loop.sign[k];k=loop.twin[k]}
    home[p*nz+a]=(p-w*blocks)*nz+k;sense[p*nz+a]=s;
    if(ends)home[p*nz+a]=p<ends.first?-1:p<ends.last?(p-ends.first)*nz+a:ends.free.includes(a)?(ends.last-ends.first)*nz+a:-1
   }
   const unroll=c=>{
    if(loop)for(let p=blocks;p<nk;p++)for(let k=0;k<nd;k++)c[p*nd+k]=loop.sign[k]*c[(p-blocks)*nd+loop.twin[k]]+loop.shift[k];
    if(ends){
     const {first:a,last:b,base,free}=ends;c.set(base.subarray(0,a*nd));
     for(let p=b;p<nk;p++)for(let k=0;k<nd;k++)if(!free.includes(k))c[p*nd+k]=base[p*nd+k];else if(p>b)c[p*nd+k]=c[b*nd+k]+base[p*nd+k]-base[b*nd+k]
    }
    return c
   };
   const c=F64(nk*nd),trial=F64(nk*nd),q=F64(n*nd),q1=F64(n*nd),F=F64(3*n*nc),F1=F64(3*n*nc);
   const B=F64(m*W5),work=F64(m*W5),diagonal=F64(m),g=F64(m),step=F64(m),dz=F64(n*nz),dF=F64(3*n*nc),part=F64(3*nc);
   let S=state(n),S1=state(n);
   const wide=F64(nk*nz);
   // Free clocks: their place among the unknowns, the border D they add to the banded system, and their own corner E.
   const x=clocks?Float64Array.from(clocks.x):F64(0),x1=x.slice(),seat=Int32Array.from(x,(_,i)=>clocks.free[i]?clocks.free.slice(0,i).reduce((a,b)=>a+b,0):-1),all=seat.reduce((a,b)=>Math.max(a,b+1),0);let nx=all;
   const D=Array.from({length:all},()=>F64(m)),Z=Array.from({length:all},()=>F64(m)),E=F64(all*all),E1=F64(all*all),gx=F64(all),dx=F64(all),dh=F64(n),cq=F64(2*T3),cf=F64(6*nc),cc=F64(3),cg=F64(2),bend2=[0,1].map(()=>({need:F64(3),effort:F64(3*nj)}));
   if(clocks)dress(plan,x);
   // How the length of frame t follows the clocks, as pairs of seat and slope.
   const reins=t=>{const i=clocks.node[t],u=clocks.share[t],h=clock[t];return i<0?[]:[[seat[i],h*(1-u)],[seat[i+1],h*u]].filter(([k,v])=>k>=0&&v)};
   if(control)c.set(control.subarray(0,Math.min(control.length,c.length)));else fit(basis,guess,c);unroll(c);evaluate(basis,c,nd,q);place(S,q,ref);
   for(let t=0;t<n;t++){
    let k=0;for(let i=0;i<nc;i++)k+=on[t*nc+i];
    for(let i=0;i<nc;i++)if(on[t*nc+i]){if(forces)for(let l=0;l<3;l++)F[3*(t*nc+i)+l]=forces[3*(t*nc+i)+l];else F[3*(t*nc+i)+1]=1/k}
   }
   // Local system of one frame: earlier, same and later pose, then the forces on the soles that are down.
   const Aqq=F64(T3*T3),bq=F64(T3),NF=3*nc,AqF=F64(NF*T3),AFF=F64(NF*NF),bF=F64(NF),slot=new Int32Array(NF);
   const kept=Array.from({length:n},()=>null),half=F64(15*nz*nz);
   // Columns of each joint's effort among the unknowns.
   const columns=related.map(list=>{
    const seen=new Set();
    for(const [i] of list)for(let k=first[i];k<first[i]+count[i];k++)if(into[k]>=0)seen.add(into[k]);
    const cols=Int32Array.from(seen).sort(),where=new Int32Array(nz).fill(-1);
    cols.forEach((z,i)=>where[z]=i);
    return {cols,where}
   });
   const small=F64(NF*NF),beyond=new Int32Array(NF),loaded=[...new Set(spot.flatMap(s=>s.path))];
   const G=F64(3*T3),H=F64(3*T3),index=new Int32Array(T3),line=F64(T3),used=new Int32Array(T3),row=F64(nz),M1=F64(9),M2=F64(9),arm=F64(9),way=F64(2*T3);
   // Adds scale * rows' rows to the local matrix.
   function gather(rows,right,size){
    for(let a=0;a<size;a++){
     const x=rows[a],y=rows[T3+a],z=rows[2*T3+a];
     if(x===0&&y===0&&z===0)continue;
     const o=index[a]*T3;
     for(let b=a;b<size;b++)Aqq[o+index[b]]+=x*right[b]+y*right[T3+b]+z*right[2*T3+b]
    }
   }
   // r: what the row lacks. rh and rp: how that changes with the length of this frame and of the one before, beyond
   // what holds for every request that is weighted with time.
   function single(size,r,rh=0,rp=0){
    if(rh||rp){for(let a=0;a<size;a++){cq[used[a]]+=line[a]*rh;cq[T3+used[a]]+=line[a]*rp}cc[0]+=rh*rh;cc[1]+=rh*rp;cc[2]+=rp*rp}
    for(let a=0;a<size;a++){
     const x=line[a],i=used[a];bq[i]+=x*r;
     for(let b=a;b<size;b++)Aqq[i*T3+used[b]]+=x*line[b]
    }
   }
   // How a point fixed to joint j moves along (x,y,z) with each unknown of frame t.
   function along(t,j,px,py,pz,x,y,z,scale){
    const {P,A}=S;
    for(const i of chain0[j]){
     let k=first[i];const v=3*(t*nj+i);
     if(!i){
      if(into[0]>=0)row[into[0]]+=scale*x;
      row[into[1]]+=scale*y;row[into[2]]+=scale*z;k=3
     }
     const ax=px-P[v],ay=py-P[v+1],az=pz-P[v+2],mx=ay*z-az*y,my=az*x-ax*z,mz=ax*y-ay*x;
     for(const end=first[i]+count[i];k<end;k++){
      const s=into[k];if(s<0)continue;
      const u=3*(t*nd+k);row[s]+=scale*sign[k]*(A[u]*mx+A[u+1]*my+A[u+2]*mz)
     }
    }
   }
   const take=(slice,size)=>{for(let k=0;k<nz;k++)if(row[k]!==0){line[size]=row[k];used[size++]=slice*nz+k;row[k]=0}return size};

   const touching=t=>{let nf=0;for(let i=0;i<nc;i++)if(on[t*nc+i])for(let l=0;l<3;l++)slot[nf++]=3*(t*nc+i)+l;return nf};
   // How a unit force on a sole changes what a joint (pass 0) or the whole body (pass 1) lacks: columns of arm.
   function lever(C,u,ox,oy,oz,pass){
    if(pass){arm.fill(0);arm[0]=arm[4]=arm[8]=-1;return}
    const x=C[u]-ox,y=C[u+1]-oy,z=C[u+2]-oz;
    arm[0]=arm[4]=arm[8]=0;arm[1]=z;arm[2]=-y;arm[3]=-z;arm[5]=x;arm[6]=y;arm[7]=-x
   }
   // Weights and weighted lacks of three rows: a law for the whole body, a request at every other joint.
   const hold=F64(9),{muscle,wish,price:fee=ONE}=plan;let frame=0,turned=S.R,dt=plan.dt,aimed=0;
   function weigh(j,W,pass){
    if(j&&muscle&&muscle[6*j]){
     const s=plan.gravity/limit[j],x=s*effort[3*j],y=s*effort[3*j+1],z=s*effort[3*j+2],size=Math.sqrt(x*x+y*y+z*z+1e-8),over=Math.max(0,size-1),pay=soft.strain*over/size,k=over>0?soft.strain/(size*size*size):0,r=frame+9*j;
     let a=pay+k*x*x,b=k*x*y,c=k*x*z,d=pay+k*y*y,e=k*y*z,f=pay+k*z*z,l0=pay*x,l1=pay*y,l2=pay*z;
     for(let i=0;i<3;i++){const p=turned[r+i],q=turned[r+3+i],v=turned[r+6+i],u=p*x+q*y+v*z,w=soft.effort*muscle[6*j+2*i+(u<0?1:0)];a+=w*p*p;b+=w*p*q;c+=w*p*v;d+=w*q*q;e+=w*q*v;f+=w*v*v;l0+=w*u*p;l1+=w*u*q;l2+=w*u*v}
     const h=dt*s*s,g=dt*s;hold[0]=h*a;hold[1]=h*b;hold[2]=h*c;hold[3]=h*d;hold[4]=h*e;hold[5]=h*f;hold[6]=g*l0;hold[7]=g*l1;hold[8]=g*l2
    }else if(j){
     const s=plan.gravity/limit[j],x=s*effort[3*j],y=s*effort[3*j+1],z=s*effort[3*j+2],size=Math.sqrt(x*x+y*y+z*z+1e-8),over=Math.max(0,size-1);
     const pay=soft.effort*fee[j]+soft.strain*over/size,e=dt*s*s*pay,k=over>0?dt*s*s*soft.strain/(size*size*size):0,l=dt*s*pay;
     hold[0]=e+k*x*x;hold[1]=k*x*y;hold[2]=k*x*z;hold[3]=e+k*y*y;hold[4]=k*y*z;hold[5]=e+k*z*z;hold[6]=l*x;hold[7]=l*y;hold[8]=l*z
    }else{
     const w=(pass?1:3)*W*dt,lacks=pass?need:effort;
     hold[0]=hold[3]=hold[5]=w;hold[1]=hold[2]=hold[4]=0;
     for(let i=0;i<3;i++)hold[6+i]=w*lacks[i]
    }
    if(j&&aimed){
     const s=plan.gravity/limit[j],w=aimed*dt*s*s,held=outward(turned,frame+9*j,aim.e,frame/3+3*j);
     hold[0]+=w;hold[3]+=w;hold[5]+=w;for(let i=0;i<3;i++)hold[6+i]+=w*(effort[3*j+i]-held[i])
    }
   }
   const enterFrame=(S,t)=>{frame=9*t*nj;turned=S.R;dt=mid[t];aimed=aim?aim.w[t]:0};
   // The forces of one frame on their own: their matrix AFF and slope bF. Needs dynamics() of the frame.
   function burden(S,F,t,W,nf){
    const {P,C,MC}=S;enterFrame(S,t);
    AFF.fill(0,0,nf*nf);bF.fill(0,0,nf);
    for(const j of loaded)for(let pass=0;pass<(j?1:2);pass++){
     const v=3*t*nj+3*j,at=j?P:MC,ox=at[v],oy=at[v+1],oz=at[v+2];
     let m=0;
     for(let k=0;k<nf;k+=3)if(!j||carries(j,spot[(slot[k]/3|0)-t*nc].j))beyond[m++]=k;
     if(!m)continue;
     weigh(j,W,pass);
     const [w0,w1,w2,w3,w4,w5,rx,ry,rz]=hold;
     for(let a=0;a<m;a++){
      const k=beyond[a];lever(C,slot[k],ox,oy,oz,pass);
      for(let l=0;l<3;l++){
       const x=arm[l],y=arm[3+l],z=arm[6+l],o=(k+l)*nf,wx=w0*x+w1*y+w2*z,wy=w1*x+w3*y+w4*z,wz=w2*x+w4*y+w5*z;
       bF[k+l]+=x*rx+y*ry+z*rz;
       for(let b=0;b<=a;b++){
        const r=beyond[b],u=slot[r];
        if(pass){AFF[o+r]-=wx;AFF[o+r+1]-=wy;AFF[o+r+2]-=wz}
        else{const X=C[u]-ox,Y=C[u+1]-oy,Z=C[u+2]-oz;AFF[o+r]+=Y*wz-Z*wy;AFF[o+r+1]+=Z*wx-X*wz;AFF[o+r+2]+=X*wy-Y*wx}
       }
      }
     }
    }
    // Soles push and never pull, inside the friction cone.
    for(let k=0;k<nf;k+=3){
     const o=slot[k],x=F[o],y=F[o+1],z=F[o+2],f=Math.sqrt(x*x+z*z),slip=f-MU*y,e=soft.push*dt,away=MU*f<=-y?e*(1+MU*MU):0;
     for(let l=0;l<3;l++){AFF[(k+l)*nf+k+l]+=soft.even*dt+(slip>0?away:0);bF[k+l]+=(soft.even*dt+(slip>0?away:0))*F[o+l]}
     if(slip>0&&!away){
      const d=[x/f,-MU,z/f],c=e*slip/f,h=[-d[2],0,d[0]];
      for(let l=0;l<3;l++){bF[k+l]+=e*slip*d[l];for(let r=0;r<=l;r++)AFF[(k+l)*nf+k+r]+=e*d[l]*d[r]+c*h[l]*h[r]}
     }
    }
   }
   // Lower triangle of AFF to its Cholesky factor in L.
   function split(L,nf){
    for(let i=0;i<nf;i++)for(let j=0;j<=i;j++){
     let s=AFF[i*nf+j]+(i===j?1e-7:0);
     for(let k=0;k<j;k++)s-=L[i*nf+k]*L[j*nf+k];
     L[i*nf+j]=i===j?Math.sqrt(s):s/L[j*nf+j]
    }
   }
   // The best forces for a given pose: a small convex problem in every frame, solved to the end.
   // Newton steps with an exact line search, because the limits on strength, push and friction have corners.
   const need0=F64(3),effort0=F64(3*nj),dNeed=F64(3),dEffort=F64(3*nj);
   function* settle(S,F,W){
    for(let t=1;t<n-1;t++){
     if(t%16===0)yield null;
     const nf=touching(t);if(!nf)continue;
     dynamics(S,plan,F,t);
     for(let it=0;it<60;it++){
      burden(S,F,t,W,nf);split(small,nf);
      let gain=0;
      for(let i=0;i<nf;i++){let s=-bF[i];for(let k=0;k<i;k++)s-=small[i*nf+k]*part[k];part[i]=s/small[i*nf+i];gain+=part[i]*part[i]}
      if(gain<soft.close)break;
      for(let i=nf-1;i>=0;i--){let s=part[i];for(let k=i+1;k<nf;k++)s-=small[k*nf+i]*part[k];part[i]=s/small[i*nf+i]}
      need0.set(need.subarray(0,3));effort0.set(effort);
      for(let i=0;i<nf;i++)F[slot[i]]+=part[i];
      dynamics(S,plan,F,t);
      for(let i=0;i<3;i++)dNeed[i]=need[i]-need0[i];
      for(let i=0;i<3*nj;i++)dEffort[i]=effort[i]-effort0[i];
      let share=1,high=slopeAt(1,F,W,nf);
      if(high>1e-3*gain){
       let lo=0,hi=1,low=-gain;
       for(let k=0;k<12;k++){
        share=k%3===2?.5*(lo+hi):lo+(hi-lo)*Math.max(.05,Math.min(.95,-low/(high-low)));
        const v=slopeAt(share,F,W,nf);
        if(v>0){hi=share;high=v}else{lo=share;low=v}
        if(Math.abs(v)<1e-3*gain)break
       }
       for(let i=0;i<nf;i++)F[slot[i]]-=(1-share)*part[i];
       for(let i=0;i<3;i++)need[i]=need0[i]+share*dNeed[i];
       for(let i=0;i<3*nj;i++)effort[i]=effort0[i]+share*dEffort[i]
      }
     }
    }
   }
   // Slope of one frame's cost along its force step. F already holds the full step.
   function slopeAt(u,F,W,nf){
    let e=0;
    for(let i=0;i<3;i++)e+=W*((need0[i]+u*dNeed[i])*dNeed[i]+3*(effort0[i]+u*dEffort[i])*dEffort[i]);
    for(const j of loaded){
     if(!j)continue;
     const s=plan.gravity/limit[j],own=muscle&&muscle[6*j];let m=1e-8,v=0;
     for(let i=3*j;i<3*j+3;i++){const x=s*(effort0[i]+u*dEffort[i]);m+=x*x;v+=x*s*dEffort[i]}
     const size=Math.sqrt(m),extra=size>1?soft.strain*(size-1)/size:0;
     if(own){
      const r=frame+9*j;e+=extra*v;
      for(let i=0;i<3;i++){let a=0,b=0;for(let l=0;l<3;l++){const p=s*turned[r+3*l+i];a+=p*(effort0[3*j+l]+u*dEffort[3*j+l]);b+=p*dEffort[3*j+l]}e+=soft.effort*muscle[6*j+2*i+(a<0?1:0)]*a*b}
     }else e+=(soft.effort*fee[j]+extra)*v;
     if(aimed){const held=outward(turned,frame+9*j,aim.e,frame/3+3*j);for(let i=0;i<3;i++)e+=aimed*s*s*(effort0[3*j+i]+u*dEffort[3*j+i]-held[i])*dEffort[3*j+i]}
    }
    for(let k=0;k<nf;k+=3){
     const o=slot[k],back=1-u,dx=part[k],dy=part[k+1],dz=part[k+2],x=F[o]-back*dx,y=F[o+1]-back*dy,z=F[o+2]-back*dz;
     e+=soft.even*(x*dx+y*dy+z*dz);
     const f=Math.sqrt(x*x+z*z),slip=f-MU*y;
     if(slip>0)e+=soft.push*(MU*f<=-y?(1+MU*MU)*(x*dx+y*dy+z*dz):slip*((x*dx+z*dz)/f-MU*dy))
    }
    return e*dt
   }

   // How the cost of a frame, and what its joints lack, change with its own length and with the one before. By small nudges.
   function nudge(t,W){
    const h=clock[t],p=clock[t-1],d=3e-6*h,at=(a,b)=>{tick(time,t,h+a*d,p+b*d);return .5*costAt(S,q,F,plan,W,t)};
    for(let k=0;k<2;k++){
     const {need:n1,effort:e1}=bend2[k],up=at(1-k,k);n1.set(need.subarray(0,3));e1.set(effort);
     const down=at(k-1,-k);for(let i=0;i<3;i++)n1[i]=(n1[i]-need[i])/(2*d);for(let i=0;i<3*nj;i++)e1[i]=(e1[i]-effort[i])/(2*d);
     cg[k]=(up-down)/(2*d)
    }
    tick(time,t,h,p);cc.fill(0);worthy=.5*costAt(S,q,F,plan,W,t)
   }
   let worthy=0;
   let paced=false;
   function assemble(t,W){
    const {P,A,MC,K0,K1,C}=S;
    paced=nx>0&&(clocks.node[t]>=0||clocks.node[t-1]>=0);if(paced){nudge(t,W);cq.fill(0);cf.fill(0)}
    dynamics(S,plan,F,t);enterFrame(S,t);
    Aqq.fill(0);bq.fill(0);
    const ahead=al[t]*fore[t],behind=al[t]*back[t],here=-2*al[t],h=gap[t];
    const nf=touching(t);
    AqF.fill(0,0,nf*T3);way.fill(0);
    for(let j=0;j<nj;j++){
     const {cols,where}=columns[j],d=cols.length,size=3*d,passes=j?1:2;
     for(let s=0;s<3;s++)for(let a=0;a<d;a++)index[s*d+a]=s*nz+cols[a];
     const v=t*nj+j,o=j?3*v:3*(t*nj),hub=j?P:MC,ox=hub[o],oy=hub[o+1],oz=hub[o+2],fx=need[0],fy=need[1],fz=need[2];
     for(let r=0;r<3;r++)G.fill(0,r*T3,r*T3+size);
     if(!j)for(let r=0;r<3;r++)H.fill(0,r*T3,r*T3+size);
     for(const [i,deep] of related[j]){
      const ii=t*nj+i,dd=t*nj+deep,mm=mass[deep],own=deep===j&&j>0;
      for(let s=-1;s<2;s++){
       // W: products of every point beyond, about joint j now, with itself about joint i in slice s
       const h=3*(ii+s*nj),px=P[h],py=P[h+1],pz=P[h+2],now=3*dd,then=3*(dd+s*nj),k=9*(s>0?dd:dd+s*nj);
       const cx=MC[now]-mm*ox,cy=MC[now+1]-mm*oy,cz=MC[now+2]-mm*oz;
       const sx=MC[then],sy=MC[then+1],sz=MC[then+2],K=s?K1:K0;
       const w0=(s<0?K[k]:K[k])-ox*sx-cx*px,w4=K[k+4]-oy*sy-cy*py,w8=K[k+8]-oz*sz-cz*pz;
       const w1=(s<0?K[k+3]:K[k+1])-ox*sy-cx*py,w2=(s<0?K[k+6]:K[k+2])-ox*sz-cx*pz;
       const w3=(s<0?K[k+1]:K[k+3])-oy*sx-cy*px,w5=(s<0?K[k+7]:K[k+5])-oy*sz-cy*pz;
       const w6=(s<0?K[k+2]:K[k+6])-oz*sx-cz*px,w7=(s<0?K[k+5]:K[k+7])-oz*sy-cz*py;
       const f=s>0?ahead:s?behind:here;
       M1[0]=f*(w4+w8);M1[1]=-f*w3;M1[2]=-f*w6;
       M1[3]=-f*w1;M1[4]=f*(w0+w8);M1[5]=-f*w7;
       M1[6]=-f*w2;M1[7]=-f*w5;M1[8]=f*(w0+w4);
       if(!s){
        // The arm of today's forces turns as well.
        const g9=9*deep,n3=3*deep,ux=own?ox:px,uy=own?oy:py,uz=own?oz:pz,ex=need[n3],ey=need[n3+1],ez=need[n3+2];
        const v0=moment[g9]-ux*ex,v4=moment[g9+4]-uy*ey,v8=moment[g9+8]-uz*ez;
        M1[0]-=v4+v8;M1[1]+=moment[g9+1]-ux*ey;M1[2]+=moment[g9+2]-ux*ez;
        M1[3]+=moment[g9+3]-uy*ex;M1[4]-=v0+v8;M1[5]+=moment[g9+5]-uy*ez;
        M1[6]+=moment[g9+6]-uz*ex;M1[7]+=moment[g9+7]-uz*ey;M1[8]-=v0+v4
       }
       const bx=sx-mm*px,by=sy-mm*py,bz=sz-mm*pz,col=(s+1)*d;
       let kk=first[i];
       if(!i){
        // Moving the whole body in a straight line.
        const lx=f*cx,ly=f*cy,lz=f*cz;
        if(j){
         let z=into[0];
         if(z>=0){z=col+where[z];G[T3+z]+=lz;G[2*T3+z]-=ly}
         z=col+where[into[1]];G[z]-=lz;G[2*T3+z]+=lx;
         z=col+where[into[2]];G[z]+=ly;G[T3+z]-=lx
        }else{
         if(into[0]>=0)H[col+where[into[0]]]+=f;
         H[T3+col+where[into[1]]]+=f;H[2*T3+col+where[into[2]]]+=f;if(wish&&s>=0){way[index[col+where[into[0]]]]+=s||-1;way[T3+index[col+where[into[2]]]]+=s||-1}
        }
        kk=3
       }
       for(const end=first[i]+count[i];kk<end;kk++){
        const zz=into[kk];if(zz<0)continue;
        const u=3*((t+s)*nd+kk),e=sign[kk],ax=e*A[u],ay=e*A[u+1],az=e*A[u+2],z=col+where[zz];
        let gx=M1[0]*ax+M1[1]*ay+M1[2]*az,gy=M1[3]*ax+M1[4]*ay+M1[5]*az,gz=M1[6]*ax+M1[7]*ay+M1[8]*az;
        if(!j){
         const mx=ay*bz-az*by,my=az*bx-ax*bz,mz=ax*by-ay*bx;     // how the mass centre moves
         H[z]+=f*mx;H[T3+z]+=f*my;H[2*T3+z]+=f*mz;if(wish&&s>=0){way[index[z]]+=(s||-1)*mx;way[T3+index[z]]+=(s||-1)*mz}
         if(!s){gx-=my*fz-mz*fy;gy-=mz*fx-mx*fz;gz-=mx*fy-my*fx}
        }
        G[z]+=gx;G[T3+z]+=gy;G[2*T3+z]+=gz
       }
      }
     }
     if(j&&(aimed||muscle&&muscle[6*j])){                       // these are measured in the frame of the joint, which turns
      const x=effort[3*j],y=effort[3*j+1],z=effort[3*j+2];
      for(const i of chain0[j])for(let kk=first[i]+(i?0:3);kk<first[i]+count[i];kk++){
       const zz=into[kk];if(zz<0)continue;
       const u=3*(t*nd+kk),e=sign[kk],ax=e*A[u],ay=e*A[u+1],az=e*A[u+2],c=d+where[zz];
       G[c]+=y*az-z*ay;G[T3+c]+=z*ax-x*az;G[2*T3+c]+=x*ay-y*ax
      }
     }
     for(let pass=0;pass<passes;pass++){
      const Q=pass?H:G;
      weigh(j,W,pass);
      const [w0,w1,w2,w3,w4,w5,rx,ry,rz]=hold;
      const V=j?H:weighed;
      for(let a=0;a<size;a++){
       const x=Q[a],y=Q[T3+a],z=Q[2*T3+a];
       V[a]=w0*x+w1*y+w2*z;V[T3+a]=w1*x+w3*y+w4*z;V[2*T3+a]=w2*x+w4*y+w5*z;
       bq[index[a]]+=x*rx+y*ry+z*rz
      }
      gather(Q,V,size);
      if(paced)for(let k=0;k<2;k++){
       const e=pass?bend2[k].need:bend2[k].effort,g=pass?bend2[1].need:bend2[1].effort,o=pass?0:3*j,e0=e[o],e1=e[o+1],e2=e[o+2],c=k*T3;
       for(let a=0;a<size;a++)cq[c+index[a]]+=V[a]*e0+V[T3+a]*e1+V[2*T3+a]*e2;
       const v0=w0*e0+w1*e1+w2*e2,v1=w1*e0+w3*e1+w4*e2,v2=w2*e0+w4*e1+w5*e2;
       cc[2*k]+=v0*e0+v1*e1+v2*e2;if(!k)cc[1]+=v0*g[o]+v1*g[o+1]+v2*g[o+2]
      }
      // The same rows as seen by the forces on the soles beyond this joint.
      for(let k=0;k<nf;k+=3){
       const i=slot[k]/3|0;
       if(j&&!carries(j,spot[i-t*nc].j))continue;
       lever(C,3*i,ox,oy,oz,pass);
       for(let l=0;l<3;l++){
        const x=arm[l],y=arm[3+l],z=arm[6+l],o=(k+l)*T3;
        const wx=w0*x+w1*y+w2*z,wy=w1*x+w3*y+w4*z,wz=w2*x+w4*y+w5*z;
        if(paced)for(let v=0;v<2;v++){const e=pass?bend2[v].need:bend2[v].effort,r=pass?0:3*j;cf[v*NF+k+l]+=wx*e[r]+wy*e[r+1]+wz*e[r+2]}
        for(let a=0;a<size;a++)AqF[o+index[a]]+=wx*Q[a]+wy*Q[T3+a]+wz*Q[2*T3+a]
       }
      }
     }
    }
    burden(S,F,t,W,nf);
    if(wish)for(let k=0;k<2;k++){
     const s=Math.sqrt(wish.w[t]/h),o=3*t*nj+2*k,r=s*(MC[o+3*nj]-MC[o]-wish.v[2*t+k]*h),r0=r/(4*dt);let size=0;
     for(let i=nz;i<T3;i++)if(way[k*T3+i]!==0){line[size]=s*way[k*T3+i];used[size++]=i}
     single(size,r,paced?-r/(2*h)-s*wish.v[2*t+k]-r0:0,paced?-r0:0)
    }
    // Soles: rest on the floor, stay put, push and never pull, keep inside the friction cone.
    for(let i=0;i<nc;i++){
     const o=3*(t*nc+i),up=C[o+1]-floor[t*nc+i],down=on[t*nc+i];
     if(down||up<0){along(t,spot[i].j,C[o],C[o+1],C[o+2],0,1,0,Math.sqrt(soft.floor*dt));single(take(1,0),Math.sqrt(soft.floor*dt)*up)}
     // brake: how much a sole point about to land minds moving along the floor.
     const firm=down&&on[(t+1)*nc+i],mind=firm?soft.grip:!down&&plan.brake?plan.brake[t*nc+i]:0;
     if(mind)for(let l=0;l<3;l+=firm?1:2){
      const s=Math.sqrt(mind/h),u=o+3*nc;
      along(t,spot[i].j,C[o],C[o+1],C[o+2],+(l===0),+(l===1),+(l===2),-s);
      const size=take(1,0);
      along(t+1,spot[i].j,C[u],C[u+1],C[u+2],+(l===0),+(l===1),+(l===2),s);
      const r=s*(C[u+l]-C[o+l]),r0=r/(4*dt);single(take(2,size),r,paced?-r/(2*h)-r0:0,paced?-r0:0)
     }
    }
    for(let j=0;j<nj;j++){
     const v=3*(t*nj+j),up=plan.clear[j]-P[v+1];
     if(up>0){const s=Math.sqrt(soft.clear*dt);along(t,j,P[v],P[v+1],P[v+2],0,-1,0,s);single(take(1,0),s*up)}
    }
    limbsAt(S,t);
    for(const [i,k] of pairs){
     const deep=overlap(i,k);if(deep<=0)continue;
     const x=X[0]-Y[0],y=X[1]-Y[1],z=X[2]-Y[2],s=Math.sqrt(soft.apart*dt),d=s/Math.sqrt(x*x+y*y+z*z+1e-8);
     along(t,limbs[i].j,X[0],X[1],X[2],x,y,z,-d);along(t,limbs[k].j,Y[0],Y[1],Y[2],x,y,z,d);
     single(take(1,0),s*deep)
    }
    for(const p of plan.holds){
     if(!p.w[t])continue;
     at(S,t,p.a,p.ao,X);at(S,t,p.b,p.bo,Y);
     const s=Math.sqrt(p.w[t]*dt);
     for(let l=0;l<3;l++){
      along(t,p.a,X[0],X[1],X[2],+(l===0),+(l===1),+(l===2),s);along(t,p.b,Y[0],Y[1],Y[2],+(l===0),+(l===1),+(l===2),-s);
      single(take(1,0),s*(X[l]-Y[l]))
     }
    }
    if(plan.ties)for(const p of plan.ties){
     if(!p.w[t])continue;const s=Math.sqrt(p.w[t]*dt);if(into[p.a]>=0)row[into[p.a]]+=s*sign[p.a];if(into[p.b]>=0)row[into[p.b]]-=s*p.by[t]*sign[p.b];
     single(take(1,0),s*(q[t*nd+p.a]-p.by[t]*q[t*nd+p.b]-p.base[t]))
    }
    // Each unknown on its own: range, rest, key poses, stillness, ease and top speed.
    const calm=plan.still[t]*plan.still[t]/h,ease=plan.clock?soft.ease*dt*(al[t]*plan.gravity)**2:soft.ease/(dt*dt*dt),up=fore[t],un=back[t];
    for(let k=0,o=t*nd;k<nd;k++,o++){
     const z=into[k];if(z<0)continue;
     const v=q[o],u=q[o+nd]-v,a=up*u-un*v+un*q[o-nd],s=sign[k],i=z,j=nz+z,l=2*nz+z;
     let d=plan.restW[k]*dt+plan.keyW[o],b=plan.restW[k]*dt*(v-plan.rest[k])+plan.keyW[o]*(v-plan.key[o]);
     if(v>high[k]){d+=soft.range*dt;b+=soft.range*dt*(v-high[k])}
     else if(v<low[k]){d+=soft.range*dt;b+=soft.range*dt*(v-low[k])}
     const rush=Math.abs(u)-fast[k]*h,brake=rush>0?soft.rush/h:0,hush=calm+brake,pull=calm*u+brake*Math.sign(u)*rush;
     Aqq[j*T3+j]+=d+hush+4*ease;Aqq[l*T3+l]+=hush+ease*up*up;Aqq[i*T3+i]+=ease*un*un;
     Aqq[j*T3+l]-=hush+2*ease*up;Aqq[i*T3+j]-=2*ease*un;Aqq[i*T3+l]+=ease*up*un;
     bq[j]+=s*(b-pull-2*ease*a);bq[l]+=s*(pull+ease*up*a);bq[i]+=s*ease*un*a
    }
    if(paced)border(t,nf);
    return nf
   }
   // The rest of the two extra columns and their corner: every weight that grows with time, and the light hand on
   // acceleration. All of it as squares of first changes, or the clocks would look far stiffer than they are.
   function border(t,nf){
    const h=clock[t],p=clock[t-1],s=h+p,w=1/(4*dt),e=soft.ease*dt;
    for(let k=0;k<2;k++){for(let i=0;i<T3;i++)cq[k*T3+i]+=w*bq[i];for(let i=0;i<nf;i++)cf[k*NF+i]+=w*bF[i]}
    cc[0]+=2*w*cg[0]-2*w*w*worthy;cc[1]+=w*(cg[0]+cg[1])-2*w*w*worthy;cc[2]+=2*w*cg[1]-2*w*w*worthy;
    const A0=2/(p*s),A1=-2/(h*p),A2=2/(h*s),by=[[-2/(p*s*s),2/(h*h*p),-2*(2*h+p)/(h*h*s*s)],[-2*(h+2*p)/(p*p*s*s),2/(h*p*p),-2/(h*s*s)]];
    for(let k=0;k<nd;k++){
     const z=into[k];if(z<0)continue;
     const o=t*nd+k,u=q[o-nd],v=q[o],y=q[o+nd],a=A0*u+A1*v+A2*y;
     const b=by.map(b=>b[0]*u+b[1]*v+b[2]*y);
     for(let c=0;c<2;c++){const f=c*T3+z,g=e*sign[k]*b[c];cq[f]+=g*A0;cq[f+nz]+=g*A1;cq[f+2*nz]+=g*A2}
     cc[0]+=e*b[0]*b[0];cc[1]+=e*b[0]*b[1];cc[2]+=e*b[1]*b[1]
    }
   }
   const weighed=F64(3*T3);

   const enter=(i,j,v,twice)=>{if(i<j){const k=i;i=j;j=k}const p=Math.floor(i/nz),q=Math.floor(j/nz);B[i*W5+(q-p+reach)*nz+j-q*nz]+=twice?2*v:v};
   // Solve the forces of a frame away, then hand what is left to the control poses around it.
   function reduce(t,nf){
    let keep=kept[t];
    if(nf){
     if(!keep||keep.nf!==nf)keep=kept[t]={nf,L:F64(nf*nf),Y:F64(T3*nf),y:F64(nf),c:F64(2*nf),slot:slot.slice(0,nf)};
     const {L,Y,y,c}=keep;c.fill(0);
     split(L,nf);
     for(let i=0;i<nf;i++){let s=bF[i];for(let k=0;k<i;k++)s-=L[i*nf+k]*y[k];y[i]=s/L[i*nf+i]}
     if(paced){
      for(let v=0;v<2;v++)for(let i=0,o=v*nf;i<nf;i++){let s=cf[v*NF+i];for(let k=0;k<i;k++)s-=L[i*nf+k]*c[o+k];c[o+i]=s/L[i*nf+i];cg[v]-=c[o+i]*y[i]}
      for(let i=0;i<nf;i++){cc[0]-=c[i]*c[i];cc[1]-=c[i]*c[nf+i];cc[2]-=c[nf+i]*c[nf+i]}
     }
     for(let a=0;a<T3;a+=3){
      const o=a*nf,o1=o+nf,o2=o1+nf;let b0=0,b1=0,b2=0;
      for(let i=0;i<nf;i++){
       const l=i*nf,d=1/L[l+i];let s=AqF[i*T3+a],s1=AqF[i*T3+a+1],s2=AqF[i*T3+a+2];
       for(let k=0;k<i;k++){const v=L[l+k];s-=v*Y[o+k];s1-=v*Y[o1+k];s2-=v*Y[o2+k]}
       Y[o+i]=s*=d;Y[o1+i]=s1*=d;Y[o2+i]=s2*=d;b0+=s*y[i];b1+=s1*y[i];b2+=s2*y[i]
      }
      bq[a]-=b0;bq[a+1]-=b1;bq[a+2]-=b2;
      for(let b=0;b<=a;b+=3){
       const r=b*nf,r1=r+nf,r2=r1+nf;
       let s00=0,s01=0,s02=0,s10=0,s11=0,s12=0,s20=0,s21=0,s22=0;
       for(let i=0;i<nf;i++){
        const x0=Y[o+i],x1=Y[o1+i],x2=Y[o2+i],y0=Y[r+i],y1=Y[r1+i],y2=Y[r2+i];
        s00+=x0*y0;s01+=x0*y1;s02+=x0*y2;s10+=x1*y0;s11+=x1*y1;s12+=x1*y2;s20+=x2*y0;s21+=x2*y1;s22+=x2*y2
       }
       const u=b*T3+a,u1=u+T3,u2=u1+T3;                 // the upper half is the one in use
       Aqq[u]-=s00;Aqq[u1]-=s01;Aqq[u2]-=s02;Aqq[u+1]-=s10;Aqq[u1+1]-=s11;Aqq[u2+1]-=s12;Aqq[u+2]-=s20;Aqq[u1+2]-=s21;Aqq[u2+2]-=s22
      }
     }
     if(paced)for(let a=0;a<T3;a++){let s=0,r=0;for(let i=0,o=a*nf;i<nf;i++){s+=Y[o+i]*c[i];r+=Y[o+i]*c[nf+i]}cq[a]-=s;cq[T3+a]-=r}
    }else kept[t]=null;
    if(paced)frameBorder(t);
    for(let a=0;a<T3;a++)for(let b=a+1;b<T3;b++)Aqq[b*T3+a]=Aqq[a*T3+b];
    const s0=basis.start[t-1],w=(s,p)=>{const i=p-(basis.start[t-1+s]-s0);return i<0||i>3?0:basis.weight[4*(t-1+s)+i]};
    const zz=nz*nz;
    for(let s=0;s<3;s++)for(let p=0;p<5;p++){
     const e0=w(0,p),e1=w(1,p),e2=w(2,p);let o=(s*5+p)*zz;
     for(let a=0;a<nz;a++){
      const u=(s*nz+a)*T3,u1=u+nz,u2=u1+nz;
      for(let b=0;b<nz;b++)half[o++]=e0*Aqq[u+b]+e1*Aqq[u1+b]+e2*Aqq[u2+b]
     }
    }
    for(let p=0;p<5;p++){
     const e0=w(0,p),e1=w(1,p),e2=w(2,p);if(!e0&&!e1&&!e2)continue;
     const plain=i=>!tied||ends&&i>=ends.first&&i<ends.last,at=s0+p-lead0;
     if(!plain(s0+p)){
      for(let a=0;a<nz;a++){
       const u=(s0+p)*nz+a,i=home[u],s=sense[u];if(i<0)continue;g[i]+=s*(e0*bq[a]+e1*bq[nz+a]+e2*bq[2*nz+a]);
       for(let r=0;r<=p;r++){
        const o=r*zz+a*nz,o1=o+5*zz,o2=o1+5*zz,end=r===p?a+1:nz;
        for(let b=0;b<end;b++){const v=(s0+r)*nz+b,j=home[v];if(j>=0)enter(i,j,s*sense[v]*(e0*half[o+b]+e1*half[o1+b]+e2*half[o2+b]),i===j&&(r!==p||a!==b))}
       }
      }
      continue
     }
     for(let a=0;a<nz;a++)g[at*nz+a]+=e0*bq[a]+e1*bq[nz+a]+e2*bq[2*nz+a];
     for(let r=0;r<=p;r++){
      if(!plain(s0+r))continue;
      for(let a=0;a<nz;a++){
       const u=(at*nz+a)*W5+(r-p+reach)*nz,o=r*zz+a*nz,o1=o+5*zz,o2=o1+5*zz,end=r===p?a+1:nz;
       for(let b=0;b<end;b++)B[u+b]+=e0*half[o+b]+e1*half[o1+b]+e2*half[o2+b]
      }
     }
    }
   }
   // From one frame to the border of the whole system.
   function frameBorder(t){
    const own=[reins(t),reins(t-1)],s0=basis.start[t-1];
    for(let v=0;v<2;v++)for(const [k,by] of own[v]){
     gx[k]+=by*cg[v];
     for(let u=0;u<2;u++)for(const [l,too] of own[u])E[k*nx+l]+=by*too*cc[u+v];
     for(let s=0;s<3;s++)for(let i=0;i<4;i++){
      const p=(basis.start[t-1+s]+i)*nz,e=by*basis.weight[4*(t-1+s)+i];if(!e)continue;
      for(let a=0;a<nz;a++){const j=home[p+a];if(j>=0)D[k][j]+=e*sense[p+a]*cq[v*T3+s*nz+a]}
     }
    }
   }
   // How the forces of every frame follow a change of pose, and of its length.
   function follow(){
    dF.fill(0);dh.fill(0);
    if(nx)for(let t=0;t<n-1;t++)for(const [k,by] of reins(t))dh[t]+=by*dx[k];
    for(let t=1;t<n-1;t++){
     const keep=kept[t];if(!keep)continue;
     const {nf,L,Y,y,c,slot:into2}=keep;
     for(let i=0;i<nf;i++){let s=y[i]+c[i]*dh[t]+c[nf+i]*dh[t-1];for(let a=0;a<T3;a++)s+=Y[a*nf+i]*dz[(t-1)*nz+a];part[i]=-s}
     for(let i=nf-1;i>=0;i--){let s=part[i];for(let k=i+1;k<nf;k++)s-=L[k*nf+i]*part[k];part[i]=s/L[i*nf+i];dF[into2[i]]=part[i]}
    }
   }
   const pace=paces(plan,F64(loop?blocks:nk-3)),rounds=pace.length;
   // What is not counted frame by frame: wobble, and between two ends the seconds and metres spent.
   function shaky(c,x){
    let e=0;
    for(let p=0;p<rounds;p++)for(let k=0;k<nd;k++){let s=0;for(let i=0;i<4;i++)s+=D3[i]*c[(p+i)*nd+k];e+=pace[p]*stiff[k]*s*s}
    e*=.5;
    if(ends)ends.free.forEach((k,i)=>e-=ends.worth[i]*c[ends.last*nd+k]);
    if(clocks){for(let t=0;t<n-1;t++)e-=clocks.rate*clock[t];for(let i=1;i<x.length;i++)e+=clocks.calm*(x[i]-x[i-1])**2;for(let i=0;i<x.length;i++)e+=HOLD*excess(x[i]-clocks.usual[i])**2}
    return e
   }
   function bend(){
    for(let i=0;i<m;i++)if(i%nz>=real)B[i*W5+reach*nz+i%nz]=1;             // idle places that round nz up to a multiple of three
    if(ends){
     const z=(ends.last-ends.first)*nz;for(let k=0;k<nz;k++)if(!ends.free.includes(k))B[(z+k)*W5+reach*nz+k]=1;
     ends.free.forEach((k,i)=>g[z+k]-=ends.worth[i])
    }
    if(nx){
     for(let t=0;t<n-1;t++){const own=reins(t);for(const [k,by] of own)gx[k]-=clocks.rate*by}
     for(let i=1;i<x.length;i++){
      const a=seat[i-1],b=seat[i],d=2*clocks.calm*(x[i]-x[i-1]);
      if(a>=0){gx[a]-=d;E[a*nx+a]+=2*clocks.calm}if(b>=0){gx[b]+=d;E[b*nx+b]+=2*clocks.calm}if(a>=0&&b>=0){E[a*nx+b]-=2*clocks.calm;E[b*nx+a]-=2*clocks.calm}
     }
     x.forEach((v,i)=>{const a=seat[i],d=a<0?0:excess(v-clocks.usual[i]);if(d){gx[a]+=2*HOLD*d;E[a*nx+a]+=2*HOLD}});
     // Wobble weighs more where time runs fast.
     for(let p=0;p<rounds;p++){
      const h=length(plan,p),by=F64(nx);let e=0;for(let t=3*p;t<3*p+3;t++)for(const [k,v] of reins(Math.min(t,n-2)))by[k]+=v/3;
      if(!by.some(v=>v))continue;
      for(let k=0;k<nd;k++){
       let s=0;for(let i=0;i<4;i++)s+=D3[i]*c[(p+i)*nd+k];const w=pace[p]*stiff[k];e+=.5*w*s*s;
       for(let i=0;i<4;i++){const u=(p+i)*nz+k;if(home[u]>=0)for(let l=0;l<nx;l++)if(by[l])D[l][home[u]]-=2.5/h*by[l]*w*D3[i]*s*sense[u]}
      }
      for(let a=0;a<nx;a++){gx[a]-=5/h*e*by[a];for(let b=0;b<nx;b++)E[a*nx+b]+=12.5/h/h*e*by[a]*by[b]}
     }
    }
    for(let p=0;p<rounds;p++)for(let k=0;k<nd;k++){
     const z=into[k];if(z<0)continue;
     let s=0;for(let i=0;i<4;i++)s+=D3[i]*c[(p+i)*nd+k];
     if(tied){
      const w=pace[p]*stiff[k];
      for(let i=0;i<4;i++){
       const u=(p+i)*nz+k;if(home[u]<0)continue;g[home[u]]+=w*D3[i]*s*sense[u];
       for(let j=0;j<=i;j++){const v=(p+j)*nz+k;if(home[v]>=0)enter(home[u],home[v],w*D3[i]*D3[j]*sense[u]*sense[v],i!==j&&home[u]===home[v])}
      }
      continue
     }
     for(let i=0;i<4;i++){
      const r=(p+i)*nz+z;g[r]+=stiff[k]*D3[i]*s*sign[k];
      for(let j=0;j<=i;j++)B[r*W5+(j-i+4)*nz+z]+=stiff[k]*D3[i]*D3[j]
     }
    }
   }
   // What still comes from nowhere. Then the fastest any sole point slides that bears a tenth of the weight, in metres a
   // second, and the deepest one below the floor, in metres.
   const lack=()=>{
    let f=0,m2=0,slide=0,dip=0;
    for(let t=1;t<n-1;t++){
     dynamics(S,plan,F,t);for(let i=0;i<3;i++){f+=need[i]**2;m2+=effort[i]**2}
     for(let c=0;c<nc;c++){const i=t*nc+c,o=3*i;dip=Math.max(dip,-S.C[o+1]);if(on[i]&&on[i+nc]&&F[o+1]>.1&&F[o+3*nc+1]>.1)slide=Math.max(slide,Math.hypot(S.C[o+3*nc]-S.C[o],S.C[o+3*nc+2]-S.C[o+2])/gap[t])}
    }
    return {force:Math.sqrt(f/(n-2)),twist:Math.sqrt(m2/(n-2)),slide,dip}
   };

   // The clocks, once the poses are solved away: a small full system. Takes their part out of step as well.
   function corner(lam){
    for(let k=0;k<nx;k++){Z[k].set(D[k]);forward(work,nz,blocks,Z[k],reach)}
    for(let a=0;a<nx;a++){
     let s=-gx[a];for(let i=0;i<m;i++)s-=Z[a][i]*step[i];dx[a]=s;
     for(let b=0;b<=a;b++){let v=E[a*nx+b];for(let i=0;i<m;i++)v-=Z[a][i]*Z[b][i];E1[a*nx+b]=a===b?Math.max(v,0)*(1+lam)+STIFF:v}
    }
    for(let a=0;a<nx;a++)for(let b=0;b<=a;b++){
     let s=E1[a*nx+b];for(let k=0;k<b;k++)s-=E1[a*nx+k]*E1[b*nx+k];
     if(a===b){if(!(s>1e-9))return false;E1[a*nx+a]=Math.sqrt(s)}else E1[a*nx+b]=s/E1[b*nx+b]
    }
    for(let a=0;a<nx;a++){let s=dx[a];for(let k=0;k<a;k++)s-=E1[a*nx+k]*dx[k];dx[a]=s/E1[a*nx+a]}
    for(let a=nx-1;a>=0;a--){let s=dx[a];for(let k=a+1;k<nx;k++)s-=E1[k*nx+a]*dx[k];dx[a]=s/E1[a*nx+a]}
    for(let k=0;k<nx;k++)for(let i=0;i<m;i++)step[i]-=Z[k][i]*dx[k];
    return true
   }

   // Clocks stay between about half and twice their usual pace, and change by no more than a sixth in one go. STIFF: a
   // little resistance of their own. EASY: a small step only means the end if the solver was not held back.
   const HOLD=5,WIDE=.6,LEAP=.15,STIFF=.5,EASY=1e-3,excess=d=>d>WIDE?d-WIDE:d<-WIDE?d+WIDE:0;
   let patience=3;let steps=0,best=null;
   for(let stage=0;stage<stages.length;stage++){
    const [W,most,frozen]=stages[stage],last=stage===stages.length-1;nx=frozen?0:all;
    let lam=1e-3;
    yield* settle(S,F,W);
    for(let it=0;it<most;it++){
     const paid=cost(S,q,F,plan,W),e0=paid+shaky(c,x);
     let e1=e0,share=1,hope=0,done=false;
     B.fill(0);g.fill(0);for(const d of D)d.fill(0);E.fill(0);gx.fill(0);
     for(let t=1;t<n-1;t++){reduce(t,assemble(t,W));if(t%6===0)yield null}
     bend();
     for(let i=0;i<m;i++)diagonal[i]=B[i*W5+reach*nz+i%nz];
     for(let attempt=0;attempt<6&&!done;attempt++){
      work.set(B);
      for(let i=0;i<m;i++)work[i*W5+reach*nz+i%nz]=diagonal[i]+lam*(diagonal[i]+1e-3);
      let good=true;
      for(let p=0;p<blocks&&good;p++){good=factor(work,nz,p,reach);if(p%4===3)yield null}
      if(good){
       for(let i=0;i<m;i++)step[i]=-g[i];
       forward(work,nz,blocks,step,reach);
       if(nx&&!corner(lam)){lam=Math.max(lam*8,1e-5);continue}
       backward(work,nz,blocks,step,reach);
       hope=0;for(let i=0;i<m;i++)hope-=.5*g[i]*step[i];for(let i=0;i<nx;i++)hope-=.5*gx[i]*dx[i];
       if(tied){for(let u=0;u<nk*nz;u++)wide[u]=home[u]<0?0:sense[u]*step[home[u]];evaluate(basis,wide,nz,dz)}else evaluate(basis,step,nz,dz);follow();
       let top=1e-9;
       for(let t=0;t<n;t++)for(let k=3;k<nd;k++)if(into[k]>=0)top=Math.max(top,Math.abs(dz[t*nz+into[k]]));
       share=Math.min(1,.5/top);if(nx)for(const v of dx)share=Math.min(share,LEAP/Math.max(1e-9,Math.abs(v)));
       for(let shorter=0;shorter<2;shorter++,share*=.4){
        trial.set(c);
        for(let p=0;p<blocks;p++)for(let k=0;k<nd;k++)if(into[k]>=0)trial[(p+lead0)*nd+k]+=share*sign[k]*step[p*nz+into[k]];
        unroll(trial);
        for(let i=0;i<F.length;i++)F1[i]=F[i]+share*dF[i];
        if(nx){for(let i=0;i<x.length;i++)x1[i]=x[i]+(seat[i]<0?0:share*dx[seat[i]]);dress(plan,x1);paces(plan,pace)}
        evaluate(basis,trial,nd,q1);place(S1,q1,ref);yield* settle(S1,F1,W);yield null;
        e1=cost(S1,q1,F1,plan,W)+shaky(trial,x1);
        if(e1<e0){done=true;break}
        if(nx){dress(plan,x);paces(plan,pace)}
       }
      }
      if(!done)lam=Math.max(lam*8,1e-5)
     }
     if(!done){if(tied&&last&&patience-->0&&lam>1){lam=EASY;continue}break}
     c.set(trial);q.set(q1);F.set(F1);x.set(x1);[S,S1]=[S1,S];steps++;
     // Hold the next step back when this one brought much less than promised.
     lam=Math.max(share<.3||e0-e1<.2*share*hope?lam*4:lam/3,1e-8);
     if(watch){const news={stage,steps,cost:e1,...lack()};if(watch(news,q,F)===false){best=news;break}}
     yield steps;
     if(Math.max(e0-e1,share*hope)<(last?enough:4e-3)*(tied?paid:e0)){if(!tied||!last||lam<EASY||patience--<=0)break;lam=EASY/2}
    }
    if(best)break
   }
   const made={q:q.slice(),forces:F.slice(),control:c.slice(),pace:x.slice(),steps,cost:cost(S,q,F,plan,stages.at(-1)[0])+shaky(c,x),...lack()};
   if(!slope)return made;
   // For the tests: the cost, and how it changes with every control pose once the forces have followed.
   const W=stages.at(-1)[0];nx=all;g.fill(0);gx.fill(0);
   for(let t=1;t<n-1;t++)reduce(t,assemble(t,W));
   bend();
   const told=new Set(),lead=Array.from(into,(z,k)=>z>=0&&sign[k]>0&&!told.has(z)&&!!told.add(z));    // both sides may share an unknown
   return {...made,cost:cost(S,q,F,plan,W)+shaky(c,x),paceSlope:Float64Array.from(seat,k=>k<0?0:gx[k]),slope:Float64Array.from(c,(_,i)=>{const p=(i-i%nd)/nd-lead0;return lead[i%nd]&&p>=0&&p<blocks?g[p*nz+into[i%nd]]:0})}
  }

  // Least-squares control poses for a sampled movement. Conjugate gradients on a tiny, well-behaved system.
  function fit(basis,q,c){
   const nk=basis.size,n=basis.start.length,D2=[1,-2,1],b=F64(nk),x=F64(nk),r=F64(nk),d=F64(nk),e=F64(nk);
   const apply=(x,out)=>{
    out.fill(0);
    for(let t=0;t<n;t++){let s=0;for(let i=0;i<4;i++)s+=basis.weight[4*t+i]*x[basis.start[t]+i];for(let i=0;i<4;i++)out[basis.start[t]+i]+=basis.weight[4*t+i]*s}
    for(let p=0;p+2<nk;p++){let s=0;for(let i=0;i<3;i++)s+=D2[i]*x[p+i];for(let i=0;i<3;i++)out[p+i]+=1e-4*D2[i]*s}
   };
   for(let k=0;k<nd;k++){
    b.fill(0);
    for(let t=0;t<n;t++)for(let i=0;i<4;i++)b[basis.start[t]+i]+=basis.weight[4*t+i]*q[t*nd+k];
    x.fill(0);r.set(b);d.set(b);
    let old=0;for(let i=0;i<nk;i++)old+=r[i]*r[i];
    for(let it=0;it<3*nk&&old>1e-24;it++){
     apply(d,e);let v=0;for(let i=0;i<nk;i++)v+=d[i]*e[i];
     const a=old/v;let now=0;for(let i=0;i<nk;i++){x[i]+=a*d[i];r[i]-=a*e[i];now+=r[i]*r[i]}
     for(let i=0;i<nk;i++)d[i]=r[i]+now/old*d[i];old=now
    }
    for(let p=0;p<nk;p++)c[p*nd+k]=x[p]
   }
  }
  const chain0=Array.from({length:nj},(_,j)=>chain(j));
  return {nd,nj,nc,first,count,mass,low,high,fast,body,state,place,dynamics,need,effort,limit,pull,cost,solve,dress,timing,fit,spline,ring,reduction,spot,carries,soft,stiff,MU}
 }
 return {create,turn,spline,ring,evaluate}
})();
if(typeof module!=='undefined'&&module.exports)module.exports=Physics;
