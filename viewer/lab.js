/* The live side of the physics moves. A slider asks for a move, the expert of that skill answers at once, and the
   solver works between two pictures until gravity, the floor and the muscles agree. Nothing leaves the page. */
const MoveLab=(()=>{
 const {add,rotate}=Geometry;

 function create({body,experts:file}){
  const maker=Moves.create(body),experts=Moves.experts(file),{engine}=maker;
  let made=null,run=null,news=null;
  // First what the shown movement lacks, then one better movement after another.
  function* solve(solving){
   const {plan,guess,start,known}=made,first=yield* engine.solve(plan,start,{stages:[[30000,0]]});
   news=first;yield null;
   if(!solving)return first;
   return yield* maker.settle(plan,guess,known?start:null,{watch:({force,twist},q,forces)=>{news={q,forces,force,twist}}})
  }
  return {
   knows:skill=>experts.knows(skill),
   // layer: the written poses alone, the answer of the expert, or the solved movement
   ask(recipe,layer){
    const {plan,guess}=maker.plan(recipe),known=layer!=='poses'&&!!recipe.skill&&experts.knows(recipe.skill)&&Moves.familiar(recipe);
    made={plan,guess,known,start:known?maker.recall(experts,plan):guess};news=null;
    run=solve(layer==='physics');
    return {...maker.clip(plan,{q:made.start,forces:null,force:null,twist:null}),solving:true}
   },
   // Works for a few milliseconds. Returns a clip when there is something new to show.
   work(budget){
    if(!run)return null;
    const end=performance.now()+budget;
    do{
     const step=run.next();
     if(step.done){run=null;return maker.clip(made.plan,step.value)}
    }while(!news&&performance.now()<end);
    if(!news)return null;
    const clip=maker.clip(made.plan,news);news=null;
    return {...clip,solving:true}
   },
   stop(){run=null},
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

 // The path of the mass centre, and an arrow for the push of the floor under each foot.
 const WARM='#c9602f',DARK='#165447';
 function paint(c,point,pix,clip,path,fraction){
  const last=clip.poses.length-1,now=Math.min(last,Math.round(fraction*last)),dot=(p,r,color)=>{
   const [x,y]=point(p);c.fillStyle=color;c.beginPath();c.arc(x,y,r*pix,0,2*Math.PI);c.fill()
  };
  c.save();c.lineCap=c.lineJoin='round';
  for(let i=0;i<=last;i+=3){
   const flying=clip.floor&&!clip.floor[i][1]&&!clip.floor[i][7];
   dot(path[i],flying?.0105:.007,flying?'#c9602fd0':'#1654475c')
  }
  if(clip.floor)for(const o of [0,6]){
   const f=clip.floor[now].slice(o,o+3),at=clip.floor[now].slice(o+3,o+6);
   if(f[1]<.02)continue;
   const scale=.3*Math.min(1,5/Math.hypot(...f));          // an unfinished movement may ask for far more
   const [x,y]=point(at),[u,v]=point(at.map((p,i)=>p+scale*f[i])),n=Math.hypot(u-x,v-y);
   if(n<2)continue;
   const w=.022*pix,a=(u-x)/n,b=(v-y)/n,h=Math.min(n*.6,3.1*w);
   c.strokeStyle=c.fillStyle=WARM;c.lineWidth=w;
   c.beginPath();c.moveTo(x,y);c.lineTo(u-a*h*.8,v-b*h*.8);c.stroke();
   c.beginPath();c.moveTo(u,v);c.lineTo(u-a*h-b*h*.52,v-b*h+a*h*.52);c.lineTo(u-a*h+b*h*.52,v-b*h-a*h*.52);c.closePath();c.fill();
   dot(at,.017,WARM)
  }
  // The usual sign for a mass centre: a quartered disc.
  const [x,y]=point(path[now]),r=.036*pix;
  c.beginPath();c.arc(x,y,r,0,2*Math.PI);c.fillStyle='#fffaf1';c.fill();
  c.fillStyle=DARK;
  for(const s of [0,Math.PI]){c.beginPath();c.moveTo(x,y);c.arc(x,y,r,s,s+Math.PI/2);c.closePath();c.fill()}
  c.beginPath();c.arc(x,y,r,0,2*Math.PI);c.strokeStyle=DARK;c.lineWidth=.009*pix;c.stroke();
  c.restore()
 }
 return {create,paint}
})();
