/* physics.js at ten times the speed. The heavy loops run in WebAssembly, see kernel.c. What happens when is decided here,
   step for step as in physics.js, which stays the text to read and the one to compare with. */
'use strict';
const Kernel=(()=>{
 const F64=n=>new Float64Array(n);
 // Numbers of the arrays in kernel.c, in the order of address() and body().
 const NAMES='ref,level,rest,restw,key,keyw,still,hover,brake,muscle,price,aimw,aime,impulse,wishv,wishw,gap,mid,al,fore,back,weight,holdw,holdo,tieby,tiebase,tiew,sign,sense,share,clock,start,into,home,node,seat,holdj,tiej,on,q0,q1,F0,F1,g,step,border,corner,cornerg,dz,dF,dh,B,work,P,R,MC,C'.split(',');
 const AT=Object.fromEntries(NAMES.map((n,i)=>[n,i])),PARTS='parent,first,count,segj,touch,limbj,pairs,offset,stance,hinge,mass,limit,segm,segf,segs,spot,limb,low,high,fast,soft,nj,nd,nc,ns,nl,np'.split(',');
 const HOLD=5,WIDE=.6,LEAP=.15,STIFF=.5,EASY=1e-3,D3=[-1,3,-3,1],excess=d=>d>WIDE?d-WIDE:d<-WIDE?d+WIDE:0;

 // engine: what Physics.create() made. module: the compiled kernel.
 function create(engine,module){
  const {body,nj,nd,nc,first,count,low,high,limit,mass,soft,stiff,fast,MU}=engine,idle=[];
  function instance(){
   const {exports:x}=new WebAssembly.Instance(module,{}),at=Object.fromEntries(PARTS.map((n,i)=>[n,x.body(i)]));
   const I=(k,v)=>new Int32Array(x.memory.buffer,at[k],v.length).set(v),D=(k,v)=>new Float64Array(x.memory.buffer,at[k],v.length).set(v);
   I('parent',body.parent);I('first',first);I('count',count);I('segj',body.segments.map(s=>s.joint));I('touch',body.contacts.map(c=>c.joint));I('limbj',body.capsules.map(c=>c.joint));I('pairs',body.apart.flat());
   D('offset',body.offset.flat());D('stance',body.stance.flat());D('hinge',body.hinge.flatMap(h=>h?[...h]:[0,0,0]));D('mass',mass);D('limit',limit);
   D('segm',body.segments.map(s=>s.mass));D('segf',body.segments.flatMap(s=>[...s.first]));D('segs',body.segments.flatMap(s=>[...s.second.flat()]));D('spot',body.contacts.flatMap(c=>[...c.offset]));
   D('limb',body.capsules.flatMap(c=>[...c.ends[0],...c.ends[1],c.radius]));D('low',low);D('high',high);D('fast',fast);
   [['nj',nj],['nd',nd],['nc',nc],['ns',body.segments.length],['nl',body.capsules.length],['np',body.apart.length]].forEach(([k,v])=>I(k,[v]));
   x.known();return {x,at}
  }
  const length=({clock,n},p)=>(clock[Math.min(3*p,n-2)]+clock[Math.min(3*p+1,n-2)]+clock[Math.min(3*p+2,n-2)])/3;

  // Only some of the body may move away from the guess. loose: a 1 for each of these numbers.
  const loosen=loose=>{let nz=0;const into=Int32Array.from(loose,v=>v?nz++:-1);return {into,sign:F64(nd).fill(1),nz}};
  // The same as solve() in physics.js, with the same arguments and the same answer.
  // One more: loose, see above.
  function* solve(plan,guess,{stages=[[30,8],[1000,10],[30000,40]],enough=1e-3,forces=null,control=null,watch=null,loose=null}={}){
   const {n,ref,loop,ends,pace:clocks,holds,push,aim,wish,brake,muscle,price}=plan,ties=plan.ties||[],{into,sign,nz:real}=loose?loosen(loose):engine.reduction(plan.mirror),nz=3*Math.ceil(real/3);
   const tied=loop||ends,basis=tied?engine.ring(n):engine.spline(n),nk=basis.size,blocks=loop?loop.blocks:ends?ends.last-ends.first+1:nk,reach=loop?blocks-1:4,W5=(reach+1)*nz,m=blocks*nz,lead0=ends?ends.first:0;
   const home=new Int32Array(nk*nz),sense=F64(nk*nz).fill(1),place=ends&&ends.free.map(k=>into[k]);
   for(let p=0;p<nk;p++)for(let a=0;a<nz;a++){
    const w=loop?Math.floor(p/blocks):0;let k=a,s=1;
    for(let i=0;i<w;i++){s*=loop.sign[k];k=loop.twin[k]}
    home[p*nz+a]=(p-w*blocks)*nz+k;sense[p*nz+a]=s;
    if(ends)home[p*nz+a]=p<ends.first?-1:p<ends.last?(p-ends.first)*nz+a:place.includes(a)?(ends.last-ends.first)*nz+a:-1
   }
   const unroll=c=>{
    if(loop)for(let p=blocks;p<nk;p++)for(let k=0;k<nd;k++)c[p*nd+k]=loop.sign[k]*c[(p-blocks)*nd+loop.twin[k]]+loop.shift[k];
    if(ends){
     const {first:a,last:b,base,free}=ends;c.set(base.subarray(0,a*nd));
     for(let p=b;p<nk;p++)for(let k=0;k<nd;k++)if(!free.includes(k))c[p*nd+k]=base[p*nd+k];else if(p>b)c[p*nd+k]=c[b*nd+k]+base[p*nd+k]-base[b*nd+k]
    }
    return c
   };
   const x=clocks?Float64Array.from(clocks.x):F64(0),x1=x.slice(),seat=Int32Array.from(x,(_,i)=>clocks.free[i]?clocks.free.slice(0,i).reduce((a,b)=>a+b,0):-1),all=seat.reduce((a,b)=>Math.max(a,b+1),0);
   const time=engine.timing(plan);
   // A place to work, and views of its memory.
   const me=idle.pop()||instance(),{x:k,at}=me,size=k.prepare(n,nk,nz,blocks,reach,holds.length,ties.length,all);
   const room=bytes=>{const more=bytes-k.memory.buffer.byteLength;if(more>0)k.memory.grow(Math.ceil(more/65536))};room(size+4e6);
   const adr=name=>k.address(AT[name]),f=(name,len)=>new Float64Array(k.memory.buffer,adr(name),len),ints=(name,len)=>new Int32Array(k.memory.buffer,adr(name),len);
   ints('into',nd).set(into);ints('home',nk*nz).set(home);ints('start',n).set(basis.start);ints('seat',seat.length).set(seat);room(k.arrange());
   f('sign',nd).set(sign);f('sense',nk*nz).set(sense);f('weight',4*n).set(basis.weight);f('ref',9*n).set(ref);f('level',n*nc).set(plan.floor);new Uint8Array(k.memory.buffer,adr('on'),n*nc).set(plan.on);
   f('rest',nd).set(plan.rest);f('restw',nd).set(plan.restW);f('key',n*nd).set(plan.key);f('keyw',n*nd).set(plan.keyW);f('still',n).set(plan.still);f('hover',nj).set(plan.clear);
   if(brake)f('brake',n*nc).set(brake);if(muscle)f('muscle',6*nj).set(muscle);f('price',nj).set(price||F64(nj).fill(1));
   if(aim){f('aimw',n).set(aim.w);f('aime',3*n*nj).set(aim.e)}if(push)f('impulse',3*n).set(push.impulse);if(wish){f('wishv',2*n).set(wish.v);f('wishw',n).set(wish.w)}
   holds.forEach((h,i)=>{ints('holdj',2*holds.length).set([h.a,h.b],2*i);f('holdo',6*holds.length).set([...h.ao,...h.bo],6*i);f('holdw',n*holds.length).set(h.w,n*i)});
   ties.forEach((h,i)=>{ints('tiej',2*ties.length).set([h.a,h.b],2*i);f('tieby',n*ties.length).set(h.by,n*i);f('tiebase',n*ties.length).set(h.base,n*i);f('tiew',n*ties.length).set(h.w,n*i)});
   if(clocks){ints('node',n).set(clocks.node);f('share',n).set(clocks.share)}
   new Float64Array(k.memory.buffer,at.soft,13).set([soft.effort,soft.strain,soft.floor,soft.grip,soft.clear,soft.range,soft.push,soft.even,soft.ease,soft.apart,soft.rush,soft.close,MU]);
   k.options(plan.gravity,plan.clock?1:0,brake?1:0,muscle?1:0,aim?1:0,wish?1:0,push?1:0,push?push.j:0,...(push?push.o:[0,0,0]),loop?0:lead0,loop?0:ends?ends.last:nk,lead0);
   // The clocks of the plan, here and in the kernel.
   const clockAt=plan.clock?f('clock',n):null,tell=()=>{for(const name of ['gap','mid','al','fore','back'])f(name,n).set(time[name])};
   const dress=x=>{const {node,share,length}=clocks,c=plan.clock;for(let t=0;t<n-1;t++)clockAt[t]=c[t]=node[t]<0?length[t]:Math.exp(x[node[t]]+(x[node[t]+1]-x[node[t]])*share[t]);k.ticks()};
   if(clocks)dress(x);else{tell();if(clockAt)clockAt.set(plan.clock)}
   const c=F64(nk*nd),trial=F64(nk*nd),B=f('B',m*W5),g=f('g',m),step=f('step',m),wide=F64(nk*nz),spread=ints('start',n);let q=()=>f('q0',n*nd),nx=all;
   // Control poses to frames, through a corner of the kernel's memory that is free just then.
   const lay=(c,width,out)=>{const o=out.length/width;for(let t=0;t<o;t++){const s=basis.start[t]*width,w=basis.weight,a=w[4*t],b=w[4*t+1],d=w[4*t+2],e=w[4*t+3];for(let i=0,j=t*width;i<width;i++)out[j+i]=a*c[s+i]+b*c[s+width+i]+d*c[s+2*width+i]+e*c[s+3*width+i]}};
   if(control)c.set(control.subarray(0,Math.min(control.length,c.length)));else engine.fit(basis,guess,c);unroll(c);lay(c,nd,q());k.place(0);
   const F=f('F0',3*n*nc).fill(0);
   for(let t=0;t<n;t++){
    let s=0;for(let i=0;i<nc;i++)s+=plan.on[t*nc+i];
    for(let i=0;i<nc;i++)if(plan.on[t*nc+i]){if(forces)for(let l=0;l<3;l++)F[3*(t*nc+i)+l]=forces[3*(t*nc+i)+l];else F[3*(t*nc+i)+1]=1/s}
   }
   const rounds=loop?blocks:nk-3,pace=F64(rounds),border=f('border',all*m),E=f('corner',all*all),gx=f('cornerg',all),dx=F64(all),E1=F64(all*all),Z=Array.from({length:all},()=>F64(m)),dh=f('dh',n);
   const paces=()=>{pace.fill(plan.loop?(1/60/plan.dt)**5:1);if(plan.clock)for(let p=0;p<rounds;p++)pace[p]=(1/60/length(plan,p))**5};paces();
   const reins=t=>{const i=clocks.node[t],u=clocks.share[t],h=plan.clock[t];return i<0?[]:[[seat[i],h*(1-u)],[seat[i+1],h*u]].filter(([k,v])=>k>=0&&v)};
   function shaky(c,x){
    let e=0;
    for(let p=0;p<rounds;p++)for(let k=0,o=p*nd;k<nd;k++,o++){const s=3*(c[o+nd]-c[o+2*nd])+c[o+3*nd]-c[o];e+=pace[p]*stiff[k]*s*s}
    e*=.5;
    if(ends)ends.free.forEach((k,i)=>e-=ends.worth[i]*c[ends.last*nd+k]);
    if(clocks){for(let t=0;t<n-1;t++)e-=clocks.rate*plan.clock[t];for(let i=1;i<x.length;i++)e+=clocks.calm*(x[i]-x[i-1])**2;for(let i=0;i<x.length;i++)e+=HOLD*excess(x[i]-clocks.usual[i])**2}
    return e
   }
   const enter=(i,j,v,twice)=>{if(i<j){const k=i;i=j;j=k}const p=Math.floor(i/nz),q=Math.floor(j/nz);B[i*W5+(q-p+reach)*nz+j-q*nz]+=twice?2*v:v};
   function bend(){
    for(let i=0;i<m;i++)if(i%nz>=real)B[i*W5+reach*nz+i%nz]=1;
    if(ends){
     const z=(ends.last-ends.first)*nz;for(let a=0;a<nz;a++)if(!place.includes(a))B[(z+a)*W5+reach*nz+a]=1;
     place.forEach((a,i)=>{if(a>=0)g[z+a]-=ends.worth[i]})
    }
    if(nx){
     for(let t=0;t<n-1;t++)for(const [k,by] of reins(t))gx[k]-=clocks.rate*by;
     for(let i=1;i<x.length;i++){
      const a=seat[i-1],b=seat[i],d=2*clocks.calm*(x[i]-x[i-1]);
      if(a>=0){gx[a]-=d;E[a*nx+a]+=2*clocks.calm}if(b>=0){gx[b]+=d;E[b*nx+b]+=2*clocks.calm}if(a>=0&&b>=0){E[a*nx+b]-=2*clocks.calm;E[b*nx+a]-=2*clocks.calm}
     }
     x.forEach((v,i)=>{const a=seat[i],d=a<0?0:excess(v-clocks.usual[i]);if(d){gx[a]+=2*HOLD*d;E[a*nx+a]+=2*HOLD}});
     for(let p=0;p<rounds;p++){
      const h=length(plan,p),by=F64(nx);let e=0;for(let t=3*p;t<3*p+3;t++)for(const [k,v] of reins(Math.min(t,n-2)))by[k]+=v/3;
      if(!by.some(v=>v))continue;
      for(let k=0;k<nd;k++){
       const z=into[k];let s=0;for(let i=0;i<4;i++)s+=D3[i]*c[(p+i)*nd+k];const w=pace[p]*stiff[k];e+=.5*w*s*s;
       if(z>=0)for(let i=0;i<4;i++){const u=(p+i)*nz+z;if(home[u]>=0)for(let l=0;l<nx;l++)if(by[l])border[l*m+home[u]]-=2.5/h*by[l]*w*D3[i]*s*sense[u]}
      }
      for(let a=0;a<nx;a++){gx[a]-=5/h*e*by[a];for(let b=0;b<nx;b++)E[a*nx+b]+=12.5/h/h*e*by[a]*by[b]}
     }
    }
    for(let p=0;p<rounds;p++)for(let k=0;k<nd;k++){
     const z=into[k];if(z<0)continue;
     const o=p*nd+k,s=3*(c[o+nd]-c[o+2*nd])+c[o+3*nd]-c[o];
     if(tied){
      const w=pace[p]*stiff[k];
      for(let i=0;i<4;i++){
       const u=(p+i)*nz+z;if(home[u]<0)continue;g[home[u]]+=w*D3[i]*s*sense[u];
       for(let j=0;j<=i;j++){const v=(p+j)*nz+z;if(home[v]>=0)enter(home[u],home[v],w*D3[i]*D3[j]*sense[u]*sense[v],i!==j&&home[u]===home[v])}
      }
      continue
     }
     for(let i=0;i<4;i++){
      const r=(p+i)*nz+z;g[r]+=stiff[k]*D3[i]*s*sign[k];
      for(let j=0;j<=i;j++)B[r*W5+(j-i+4)*nz+z]+=stiff[k]*D3[i]*D3[j]
     }
    }
   }
   function corner(lam){
    for(let a=0;a<nx;a++){step1.set(border.subarray(a*m,(a+1)*m));k.forward(at1);Z[a].set(step1)}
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
    for(let a=0;a<nx;a++)for(let i=0;i<m;i++)step[i]-=Z[a][i]*dx[a];
    return true
   }
   const atStep=adr('step'),dz=f('dz',n*nz),step1=dz.subarray(0,m),at1=adr('dz');      // dz has at least as many places as step, and is free then
   const settle=function*(trial,W){for(let t=1;t<n-1;t+=16){yield null;k.settle(trial,W,t,Math.min(n-1,t+16))}};
   const lack=()=>{const [force,twist,slide,dip]=new Float64Array(k.memory.buffer,k.lack(),4);return {force,twist,slide,dip}};

   let patience=3,steps=0,best=null;
   for(let stage=0;stage<stages.length;stage++){
    const [W,most,frozen]=stages[stage],last=stage===stages.length-1;nx=frozen?0:all;
    let lam=1e-3,paid=0;
    yield* settle(0,W);paid=k.cost(0,W);if(!Number.isFinite(paid+shaky(c,x)))throw lost();
    for(let it=0;it<most;it++){
     const e0=paid+shaky(c,x);let e1=e0,paid1=0,share=1,hope=0,done=false;
     k.begin(nx);for(let t=1;t<n-1;t+=12){if(!k.assemble(W,t,Math.min(n-1,t+12)))throw lost();yield null}
     k.finish();bend();
     for(let attempt=0;attempt<6&&!done;attempt++){
      k.damp(lam);let good=true;
      for(let p=0;p<blocks&&good;p++){good=!!k.factor(p);if(p%8===7)yield null}
      if(good){
       for(let i=0;i<m;i++)step[i]=-g[i];
       k.forward(atStep);
       if(nx&&!corner(lam)){lam=Math.max(lam*8,1e-5);continue}
       k.backward(atStep);
       hope=0;for(let i=0;i<m;i++)hope-=.5*g[i]*step[i];for(let i=0;i<nx;i++)hope-=.5*gx[i]*dx[i];
       if(tied)for(let u=0;u<nk*nz;u++)wide[u]=home[u]<0?0:sense[u]*step[home[u]];
       lay(tied?wide:step.slice(),nz,dz);if(nx){dh.fill(0);for(let t=0;t<n-1;t++)for(const [k,by] of reins(t))dh[t]+=by*dx[k]}k.follow();
       let top=1e-9;
       for(let t=0;t<n;t++)for(let i=3;i<nd;i++)if(into[i]>=0)top=Math.max(top,Math.abs(dz[t*nz+into[i]]));
       share=Math.min(1,.5/top);if(nx)for(const v of dx)share=Math.min(share,LEAP/Math.max(1e-9,Math.abs(v)));
       for(let shorter=0;shorter<2;shorter++,share*=.4){
        trial.set(c);
        for(let p=0;p<blocks;p++)for(let i=0;i<nd;i++)if(into[i]>=0)trial[(p+lead0)*nd+i]+=share*sign[i]*step[p*nz+into[i]];
        unroll(trial);
        const F0=f('F0',3*n*nc),F1=f('F1',3*n*nc),dF=f('dF',3*n*nc);for(let i=0;i<F0.length;i++)F1[i]=F0[i]+share*dF[i];
        if(nx){for(let i=0;i<x.length;i++)x1[i]=x[i]+(seat[i]<0?0:share*dx[seat[i]]);dress(x1);paces()}
        lay(trial,nd,f('q1',n*nd));k.place(1);yield* settle(1,W);yield null;
        paid1=k.cost(1,W);e1=paid1+shaky(trial,x1);
        if(e1<e0){done=true;break}
        if(nx){dress(x);paces()}
       }
      }
      if(!done)lam=Math.max(lam*8,1e-5)
     }
     if(!done){if(tied&&last&&patience-->0&&lam>1){lam=EASY;continue}break}
     c.set(trial);x.set(x1);k.swap();steps++;
     lam=Math.max(share<.3||e0-e1<.2*share*hope?lam*4:lam/3,1e-8);
     if(watch){const news={stage,steps,cost:e1,...lack()};if(watch(news,q().slice(),f('F0',3*n*nc).slice())===false){best=news;break}}
     yield steps;
     const before=paid;paid=paid1;
     if(Math.max(e0-e1,share*hope)<(last?enough:4e-3)*(tied?before:e0)){if(!tied||!last||lam<EASY||patience--<=0)break;lam=EASY/2}
    }
    if(best)break
   }
   const made={q:q().slice(),forces:f('F0',3*n*nc).slice(),control:c.slice(),pace:x.slice(),steps,cost:k.cost(0,stages.at(-1)[0])+shaky(c,x),...lack()};
   if(clocks)engine.dress(plan,x);    // whoever asks the readable code about this plan later needs its clocks
   idle.push(me);return made
  }
  // Slopes for the tests come from the readable solver.
  const plain=engine.solve;
  return {solve:(plan,guess,options)=>(options?.slope?plain:solve)(plan,guess,options),instance}
 }
 const lost=()=>Error('The plan or the first guess holds something that is not a number');
 const load=bytes=>new WebAssembly.Module(bytes);
 // The layers of a small network, [weights, bias] by name. What comes back works out one of them, or some of its rows.
 function layers(module,all){
  const {exports:k}=new WebAssembly.Instance(module,{}),at={};let top=k.room(),wide=0,long=0;const place=n=>{const o=top;top+=4*n+15&~15;return o};
  for(const [name,[W,b]] of Object.entries(all)){const cols=W.length/b.length;at[name]={W:place(W.length),b:place(b.length),cols,rows:b.length};wide=Math.max(wide,cols);long=Math.max(long,b.length)}
  const X=place(wide),Y=place(long),more=top-k.memory.buffer.byteLength;if(more>0)k.memory.grow(Math.ceil(more/65536));
  const view=(o,n)=>new Float32Array(k.memory.buffer,o,n);for(const [name,[W,b]] of Object.entries(all)){view(at[name].W,W.length).set(W);view(at[name].b,b.length).set(b)}
  const x=view(X,wide),y=view(Y,long);
  return (name,input,bend=true,from=0,rows=at[name].rows)=>{const {W,b,cols}=at[name];x.set(input);k.layer(W+4*from*cols,b+4*from,X,Y,rows,cols,bend?1:0);return y.slice(0,rows)}
 }
 /* The compiled kernel, made once. null in a browser without WebAssembly, or whose WebAssembly is too old for it: then
    physics.js does the work itself. In the page, build_viewer.py writes the file into KERNEL. */
 let kept;
 function ready(){
  if(kept!==undefined)return kept;
  const bytes=typeof KERNEL==='undefined'?require('node:fs').readFileSync(require('node:path').join(__dirname,'kernel.wasm')):Uint8Array.from(atob(KERNEL),c=>c.charCodeAt(0));
  try{kept=load(bytes)}catch{kept=null}
  return kept
 }
 return {create,load,ready,layers}
})();
if(typeof module!=='undefined'&&module.exports)module.exports=Kernel;
