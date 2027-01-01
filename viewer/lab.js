/* The live side of the physics moves. A slider asks for a move, the expert of that skill answers at once, and the
   solver works between two pictures until gravity, the floor and the muscles agree. Orders for the legs go to a few
   helpers in threads of their own, one for each way the body could step. Nothing leaves the page. */
const MoveLab=(()=>{
 const {add,rotate}=Geometry,page=document.currentScript;

 // The helpers. Their program is the solver as it stands in this page. Without threads the page does the work itself.
 function hire(body,gaits,news,fail){
  const code=page.text.split('/*SOLVER*/')[1]+`
   let hear;const {port1,port2}=new MessageChannel();
   onmessage=({data})=>{if(data.body)hear=Steps.member(Steps.create(data.body),Steps.gaits(data.gaits),m=>postMessage(m),f=>{port1.onmessage=f;port2.postMessage(0)});else hear(data)}`;
  const url=URL.createObjectURL(new Blob([code],{type:'text/javascript'})),crew=Array.from({length:Math.max(1,Math.min(4,(navigator.hardwareConcurrency||4)-1))},()=>new Worker(url));
  for(const w of crew){
   w.onerror=fail;w.postMessage({body,gaits});
   w.onmessage=({data})=>{for(const o of crew)if(o!==w)o.postMessage(data);news(data)}
  }
  return crew
 }

 function create({body,experts:file,gaits,reflexes}){
  const maker=Moves.create(body),experts=Moves.experts(file),{engine}=maker;
  let made=null,run=null,news=null,walker=null,crew,fresh=null,journey=null;
  // Orders for the legs. Whoever can help gets the same journey and passes on what it finds.
  function staff(){
   if(!walker){const kit=Steps.create(body);walker={kit,table:Steps.gaits(gaits),known:Steps.memory(),react:Reflexes.create(kit,reflexes).react}}
   if(crew===undefined)try{
    crew=hire(body,gaits,({key,answer})=>walker.known.tell(key,answer),()=>{for(const w of crew||[])w.terminate();crew=null;if(run&&journey)travel(journey,true)})
   }catch{crew=null}
   return walker
  }
  const send=recipe=>{for(const [number,w] of (crew||[]).entries())w.postMessage({recipe,number,of:crew.length})};
  // At first by reflex, then better and better. What comes back is shown by work(). at once: the reflex is the answer.
  function travel(recipe,solving,atOnce){
   const {kit,table,known,react}=staff();journey=recipe;fresh=null;
   if(atOnce){run=null;send(null);return kit.run(kit.perform(recipe,{gaits:table,rough:true,react,team:known}))}
   run=kit.perform(recipe,{gaits:table,rough:!solving,react:solving?react:null,show:solving?make=>{fresh=make}:null,team:crew?{...known,mine:()=>false}:known});
   send(solving?recipe:null);
   return null
  }
  // One move from a slider. The answer of the expert comes first, then the movement settles.
  function* solve(solving){
   const {plan,guess,start,known}=made,first=yield* engine.solve(plan,start,{stages:[[30000,0]]});
   news=first;yield null;
   if(!solving)return first;
   return yield* maker.settle(plan,guess,known?start:null,{watch:({force,twist},q,forces)=>{news={q,forces,force,twist}}})
  }
  return {
   knows:skill=>experts.knows(skill),
   // layer: the written poses alone, the answer of the expert, or the solved movement
   ask(recipe,layer,atOnce){
    made=null;if(recipe.orders)return travel(recipe,layer==='physics',atOnce);
    const {plan,guess}=maker.plan(recipe),known=layer!=='poses'&&!!recipe.skill&&experts.knows(recipe.skill)&&Moves.familiar(recipe);
    made={plan,guess,known,start:known?maker.recall(experts,plan):guess};news=null;
    run=solve(layer==='physics');
    return {...maker.clip(plan,{q:made.start,forces:null,force:null,twist:null}),solving:true}
   },
   // Works for a few milliseconds. Returns a clip when there is something new to show.
   work(budget){
    if(!run)return null;
    const end=performance.now()+budget;
    if(!made){
     do{
      const step=run.next();
      if(step.done){run=null;return step.value}
      if(step.value==='wait')break
     }while(performance.now()<end);
     const make=fresh;fresh=null;return make&&{...make(),solving:true}
    }
    do{
     const step=run.next();
     if(step.done){run=null;return maker.clip(made.plan,step.value)}
    }while(!news&&performance.now()<end);
    if(!news)return null;
    const clip=maker.clip(made.plan,news);news=null;
    return {...clip,solving:true}
   },
   stop(){run=null;send(null)},
   // Somebody may want this journey soon.
   prepare(recipe){staff();send(recipe)},
   get busy(){return !!run},
   // Path of the mass centre, from the poses alone, so that a file from anywhere gets one too.
   weigh(poses,skeleton){
    return poses.map(row=>{
     const {P,R}=skeleton(row),c=[0,0,0];
     for(const {joint,mass,first} of body.segments){
      const j=body.joints[joint],v=add(P[j].map(x=>x*mass),rotate(R[j],first));
      for(let i=0;i<3;i++)c[i]+=v[i]
     }
     return c
    })
   }
  }
 }

 // An arrow on the picture, w wide.
 const WARM='#c9602f',DARK='#165447',COLD='#2f62a8';
 function dart(c,[x,y],[u,v],w,color=COLD){
  const n=Math.hypot(u-x,v-y);if(n<2)return;
  const a=(u-x)/n,b=(v-y)/n,h=Math.min(n*.6,3.1*w);
  c.save();c.lineCap=c.lineJoin='round';c.strokeStyle=c.fillStyle=color;c.lineWidth=w;
  c.beginPath();c.moveTo(x,y);c.lineTo(u-a*h*.8,v-b*h*.8);c.stroke();
  c.beginPath();c.moveTo(u,v);c.lineTo(u-a*h-b*h*.52,v-b*h+a*h*.52);c.lineTo(u-a*h+b*h*.52,v-b*h-a*h*.52);c.closePath();c.fill();
  c.restore()
 }
 // The path of the mass centre, an arrow for the push of the floor under each foot, and one for every shove.
 function paint(c,point,pix,clip,path,fraction){
  const last=clip.poses.length-1,now=Math.min(last,Math.round(fraction*last)),dot=(p,r,color)=>{
   const [x,y]=point(p);c.fillStyle=color;c.beginPath();c.arc(x,y,r*pix,0,2*Math.PI);c.fill()
  };
  const arrow=(from,to,w,color)=>dart(c,point(from),point(to),w,color);
  c.save();
  for(let i=0;i<=last;i+=3){
   const flying=clip.floor&&!clip.floor[i][1]&&!clip.floor[i][7];
   dot(path[i],flying?.0105:.007,flying?'#c9602fd0':'#1654475c')
  }
  if(clip.floor)for(const o of [0,6]){
   const f=clip.floor[now].slice(o,o+3),at=clip.floor[now].slice(o+3,o+6);
   if(f[1]<.02)continue;
   const scale=.3*Math.min(1,5/Math.hypot(...f));          // an unfinished movement may ask for far more
   arrow(at,at.map((p,i)=>p+scale*f[i]),.022*pix,WARM);dot(at,.017,WARM)
  }
  // A shove is over in a moment, so its arrow stays a little longer and fades.
  const pictures=last/clip.duration;
  for(const {from,rows} of clip.shoves||[]){
   const k=now-from,gone=(k-rows.length)/pictures/.45;
   if(k<0||gone>=1)continue;
   const most=rows.reduce((a,b)=>Math.hypot(...b.slice(0,3))>Math.hypot(...a.slice(0,3))?b:a),at=rows[Math.min(k,rows.length-1)].slice(3);
   c.globalAlpha=gone>0?1-gone:1;arrow(at.map((p,i)=>p-.55*most[i]),at,.034*pix,COLD);c.globalAlpha=1
  }
  // The usual sign for a mass centre: a quartered disc.
  const [x,y]=point(path[now]),r=.036*pix;
  c.beginPath();c.arc(x,y,r,0,2*Math.PI);c.fillStyle='#fffaf1';c.fill();
  c.fillStyle=DARK;
  for(const s of [0,Math.PI]){c.beginPath();c.moveTo(x,y);c.arc(x,y,r,s,s+Math.PI/2);c.closePath();c.fill()}
  c.beginPath();c.arc(x,y,r,0,2*Math.PI);c.strokeStyle=DARK;c.lineWidth=.009*pix;c.stroke();
  c.restore()
 }
 return {create,paint,dart}
})();
