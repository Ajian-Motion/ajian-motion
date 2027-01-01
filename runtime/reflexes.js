/* Reflexes: what the body does at once. A small network has seen tens of thousands of solved reactions, see
   learning/reflex_teacher.js. For every way the body could step it tells what that way would cost, and for the cheapest
   one every control pose and the pace. The solver then needs two or three steps to make it lawful instead of thirty. */
'use strict';
const Reflexes=(()=>{
 const F32=n=>new Float32Array(n),F64=n=>new Float64Array(n),FALLS=12,FADE=8,LINES=18,clamp=(v,a,b)=>Math.max(a,Math.min(b,v)),smooth=u=>u<=0?0:u>=1?1:u*u*(3-2*u);
 const KINDS=['stand','walk','run'],Native=typeof Kernel==='undefined'?require('./kernel.js'):Kernel;

 // The weights: one byte each, and a scale for every row of a layer. reflex_student.py wrote them.
 function read({layers,numbers,weights,poses}){
  const raw=v=>typeof atob==='function'?Uint8Array.from(atob(v),c=>c.charCodeAt(0)):Uint8Array.from(Buffer.from(v,'base64')),all=new Float32Array(raw(numbers).buffer),bytes=new Int8Array(raw(weights).buffer);
  let at=0,from=0;const take=n=>all.subarray(at,at+=n),cols=layers[0][2],rest=layers.reduce((s,[,rows])=>s-2*rows,all.length),width=(rest-2*cols)/2;
  const net={poses,mean:take(cols),size:take(cols),toldMean:take(width),toldSize:take(width),layers:{}};
  for(const [name,rows,cols] of layers){
   const scale=take(rows),W=F32(rows*cols);for(let i=0;i<W.length;i++)W[i]=bytes[from+i]*scale[(i-i%cols)/cols];
   from+=W.length;net.layers[name]=[W,take(rows)]
  }
  return net
 }
 // y = W x + b, and the smooth corner behind it, for some rows of one layer. kernel.c does the same, only sooner.
 const plain=layers=>(name,x,bend=true,from=0,rows=layers[name][1].length)=>{
  const [W,b]=layers[name],n=x.length,y=F32(rows);
  for(let i=0;i<rows;i++){
   let s0=0,s1=0,s2=0,s3=0,o=(from+i)*n,k=0;for(;k+4<=n;k+=4,o+=4){s0+=W[o]*x[k];s1+=W[o+1]*x[k+1];s2+=W[o+2]*x[k+2];s3+=W[o+3]*x[k+3]}for(;k<n;k++,o++)s0+=W[o]*x[k];
   const v=s0+s1+s2+s3+b[from+i];y[i]=bend?.5*(v+Math.sqrt(v*v+1)):v
  }
  return y
 };

 // kit: what Steps.create() made. file: the weights.
 function create(kit,file,module=Native.ready()){
  const {engine:{nd},twin,sign}=kit,net=read(file),layer=module?Native.layers(module,net.layers):plain(net.layers);
  /* What the network hears about one way, always as if the right foot were the next to land. Places and directions are
     seen from where the hips are, the way the body faces. */
  function hear(job){
   const line=job.zero===undefined?{...job,...kit.outline(job)}:job,{a,b,from,to,falls,felt,zero,goal,final,soon,last,n,turn=0}=line;
   const seen=[...falls.filter(f=>f.on[0]<=to),...(b.kind==='stand'?[]:b.falls(to+1,to+48).filter(f=>f.on[0]>to))].filter(f=>f.off[2]>from-30).slice(0,FALLS);
   const next=seen.filter(f=>Math.min(...f.on)>from).sort((p,q)=>p.i-q.i)[0],beat=next?(24*next.i-from)/3:0;
   const ahead=seen.filter(f=>f.on[0]>from).sort((p,q)=>p.on[0]-q.on[0])[0],flip=ahead?!ahead.right:(felt?.side||0)<0;
   const facing=a.heading(from),c=Math.cos(facing),s=Math.sin(facing),own=F64(nd),origin=F64(nd),other=flip?-1:1;a.pose(3+zero/3,origin);
   const look=(m,p,out)=>{
    m.pose(p+zero/3,own);const x=own[0]-origin[0],z=own[2]-origin[2];own[0]=c*x-s*z;own[2]=s*x+c*z;
    if(flip)for(let k=0;k<nd;k++)out[k]=sign[k]*own[twin[k]];else out.set(own);return out
   };
   const A=[0,1,2,3,6,9].map(p=>look(a,p,F64(nd))),G=Array.from({length:last+1},(_,p)=>p<2?null:look(goal,p,F64(nd))),h0=a.h(zero+Math.min(9,n-2));
   const x=[],is=m=>x.push(...KINDS.map(k=>+(m.kind===k))),rest=other*(final-facing);
   x.push(...A[3]);for(const p of [3,2,1])for(let k=0;k<nd;k++)x.push((A[p][k]-A[p-1][k])/(3*h0));for(const p of [4,5])for(let k=0;k<nd;k++)x.push(A[p][k]-A[3][k]);
   is(a);x.push(a.speed,+(a.to===undefined&&a.kind==='stand'),h0*50);is(b);x.push(b.speed,b.h(to)*50,rest,Math.cos(rest),Math.sin(rest));
   x.push(felt?1:0,other*(felt?.side||0),felt?.front||0,felt?.up||0,soon/24,(to-from)/24,seen.filter(f=>f.on[0]>from).length/4);
   for(let i=0;i<LINES;i++)x.push(+(i===clamp(Math.floor(beat),0,LINES-1)));
   x.push(other*(a.heading(zero+18)-facing),other*(a.heading(zero+27)-facing),rest-other*turn);
   for(const side of [true,false]){const mine=seen.filter(f=>f.right!==flip===side);for(let i=0;i<2;i++)if(mine[i])x.push(1,...[...mine[i].on,...mine[i].off].map(t=>clamp(t-from,-48,48)/24));else x.push(0,0,0,0,0,0,0)}
   return {...line,x,A,G,beat,flip,other,facing,origin,rest}
  }
  // The crude guess, see crude() in reflex_student.py
  function crude({A,G,last,other,facing,heading,zero,rest}){
   const out=[A[0],A[1],A[2],A[3]],off=F64(nd),rate=F64(nd);for(let k=0;k<nd;k++){off[k]=A[3][k]-G[3][k];rate[k]=A[3][k]-A[2][k]-G[3][k]+G[2][k]}
   for(let p=4;p<=last;p++){
    const u=clamp((p-3)/FADE,0,1),stay=1-smooth(u),drift=FADE*(u-2*u*u+u*u*u),c=F64(nd);for(let k=0;k<nd;k++)c[k]=G[p][k]+off[k]*stay+rate[k]*drift;
    const way=other*(heading(zero+3*p)-facing)-rest,cos=Math.cos(way),sin=Math.sin(way),gx=G[p][0]-G[p-1][0],gz=G[p][2]-G[p-1][2];
    c[0]=out[p-1][0]+stay*(A[3][0]-A[2][0])+(1-stay)*(cos*gx+sin*gz);c[2]=out[p-1][2]+stay*(A[3][2]-A[2][2])+(1-stay)*(cos*gz-sin*gx);out.push(c)
   }
   return out
  }
  function think(x){
   const v=F32(x.length);for(let i=0;i<v.length;i++)v[i]=clamp((x[i]-net.mean[i])/net.size[i],-6,6);
   const add=(a,b)=>{for(let i=0;i<a.length;i++)a[i]+=b[i];return a};
   let y=layer('one',v);y=add(layer('two',y),y);return add(layer('three',y),y)
  }
  const price=y=>2*Math.sinh(layer('cost',y,false)[0]);
  // Every way with what it would cost, the cheapest first
  function weigh(ways,job){
   return ways.map(w=>{const heard=hear({...job,...w}),thought=think(heard.x);return {...w,heard,thought,price:price(thought)}}).sort((p,q)=>p.price-q.price)
  }
  // For bridge(): writes control poses and pace over its first guess.
  const instinct=({heard,thought})=>(job,control,pace)=>{
   const {last,beat,flip,facing,origin,soon,end}=heard,c=crude(heard),cos=Math.cos(facing),sin=Math.sin(facing);
   const mix=layer('mix',thought),W=net.toldSize.length,slow=F64(last+1),row=F64(nd);
   for(let p=4;p<=last;p++){
    const line=clamp(p-3-beat+17,0,net.poses-1),d=layer('shapes',mix,false,line*W,W);
    for(let k=0;k<W;k++)d[k]=d[k]*net.toldSize[k]+net.toldMean[k];slow[p]=d[W-1];
    for(let k=0;k<nd;k++)c[p][k]+=d[k];
    if(flip)for(let k=0;k<nd;k++)row[k]=sign[k]*c[p][twin[k]];else row.set(c[p]);
    const x=row[0],z=row[2];row[0]=origin[0]+cos*x+sin*z;row[2]=origin[2]+cos*z-sin*x;
    if(p<last)control.set(row,p*nd);else{control[p*nd]=row[0];control[p*nd+2]=row[2]}
   }
   const parts=pace.usual.length-1,gap=(end-soon)/parts;
   pace.x=pace.usual.map((v,i)=>{if(!pace.free[i])return v;const p=clamp((soon+i*gap-.5)/3,4,last),q=Math.min(last-1,Math.floor(p));return v+slow[q]+(p-q)*(slow[q+1]-slow[q])})
  };
  // Whoever only steers is best off with the movement under way, bent a little.
  const steers=({a,b,push})=>!push&&!!a.after&&a.after.kind===b.kind&&a.after.speed===b.speed;
  // For choose(): a full solve that begins with the answer of the network takes half the time.
  const hint=job=>{const heard=steers(job)?null:hear(job);return {instinct:heard&&instinct({heard,thought:think(heard.x)}),stages:[[1000,3,true],[30000,60]]}};
  // Legs and hips can mend what the network got wrong. The rest of the body moves as the network says.
  const {names,parent}=kit.engine.body,{first,count}=kit.engine,legs=new Uint8Array(nd);names.forEach((n,j)=>{if(!j||/Leg|Foot|Toes/.test(n))legs.fill(1,first[j],first[j]+count[j])});
  /* Takes the way the network likes best and mends it until hardly any force comes from nowhere and no planted foot
     slides. It begins with what the network says, or whoever only steers with the movement under way. If that fails,
     the other guess gets its turn, then the next way. The same answer as choose() in steps.js.
     hurry: what every second costs until it does what it was told. Nobody hurries to recover from a shove.
     tries: how many of these to go through at most. */
  function* react(a,b,from,{turn=0,push=null,delay=.1,least=2,most=6,enough=.01,hold=.1,depth=.004,hurry=0,tries=3,loose=legs,tell=null}={}){
   const job={a,b,turn,push,delay},cost=w=>w.price+(push?0:hurry*(w.to-from)*b.h(w.to)),ranked=weigh(kit.ways(a,b,from,{turn,push}),job).sort((p,q)=>cost(p)-cost(q));
   const tried=ranked.map(w=>({way:w.name,cost:cost(w)})),[first,second]=ranked;
   const own=steers(job),lack=r=>Math.max(r.lacks.force/enough,r.lacks.slide/hold,r.lacks.dip/depth);let best=null,steps=0;
   for(const [one,learnt] of [[first,!own],[first,own],[second,true]].slice(0,tries)){
    if(!one)continue;
    const {heard,thought,price,...way}=one,r=yield* kit.bridge({...job,...way,instinct:learnt?instinct({heard,thought}):null,loose,stages:[[30000,most]],watch:s=>s.steps<least||s.force>enough||s.slide>hold||s.dip>depth});
    steps+=r.answer.steps;if(!best||lack(r)<lack(best))best={...r,name:way.name,lead:way.lead};
    if(tell)tell(best);if(lack(best)<2)break
   }
   return {...best,tried,steps,quick:true}
  }
  return {hear,crude,think,weigh,instinct,hint,react}
 }
 return {create,read}
})();
if(typeof module!=='undefined'&&module.exports)module.exports=Reflexes;
