/* Puts the pose of a body on a character of three.js.

     const wear = AjianLive.three(bones)      once, while it stands upright at rest with its soles at a height of 0
     wear(one)                                for every picture

   bones: its bones under the names of VRM, such as {hips, spine, leftUpperArm}. Those it does not have are left out, but
   hips it needs. It may rest with its arms in any pose, its bones may point anywhere and there may be others in between.
   wear.size: how much taller it is than the body. It also goes as much faster, or its feet would slide. */
'use strict';
const Wear=({names,parents,rest})=>{
 // Turns are quaternions (x, y, z, w) as everywhere in the kit.
 const unit=v=>{const n=Math.hypot(...v);return v.map(x=>x/n)},minus=(a,b)=>a.map((v,i)=>v-b[i]),back=([x,y,z,w])=>[-x,-y,-z,w],STILL=[0,0,0,1];
 const times=([a,b,c,d],[e,f,g,h])=>[d*e+a*h+b*g-c*f,d*f-a*g+b*h+c*e,d*g+a*f-b*e+c*h,d*h-a*e-b*f-c*g],turn=(q,[x,y,z])=>times(times(q,[x,y,z,0]),back(q)).slice(0,3);
 // The shortest turn from one direction to another
 const aim=(a,b)=>{const [x,y,z]=unit(a),[u,v,w]=unit(b),d=x*u+y*v+z*w;return d<-.9999?[0,0,1,0]:unit([y*w-z*v,z*u-x*w,x*v-y*u,1+d])};
 // Three.js has x to the left of whoever looks along z, so it sees the kit in a mirror.
 const place=([x,y,z])=>[-x,y,z],mirror=([x,y,z,w])=>[x,-y,-z,w],home=rest.map(place);
 // The joint a limb points to. The trunk, the head and the feet point nowhere: they stand straight in every rest pose.
 const next=names.map((n,i)=>/^(hips|spine|chest|neck|head)$|Foot|Toes/.test(n)?-1:n.endsWith('Hand')?names.indexOf(n.replace('Hand','MiddleProximal')):parents.indexOf(i));

 // Where a bone is at rest and how it is turned, whatever its size
 function look(bone){
  if(!bone)return {at:[0,0,0],turn:STILL,size:1};
  const e=bone.matrixWorld.elements,size=Math.hypot(e[0],e[1],e[2]),[a,b,c,d,f,g,h,i,j]=[0,1,2,4,5,6,8,9,10].map(k=>e[k]/size);
  const q=a+f+j>0?[g-i,h-c,b-d,1+a+f+j]:a>f&&a>j?[1+a-f-j,b+d,c+h,g-i]:f>j?[b+d,1-a+f-j,g+i,h-c]:[c+h,g+i,1-a-f+j,b-d];
  return {at:[e[12],e[13],e[14]],turn:unit(q),size}
 }

 return function three(bones){
  if(!bones.hips)throw Error('A character needs its hips');
  let top=bones.hips;while(top.parent)top=top.parent;top.updateMatrixWorld?.(true);
  const at=names.map(n=>bones[n]?look(bones[n]):null),owner=new Map(names.map((n,i)=>[bones[n],i])),[left,right]=['leftUpperLeg','rightUpperLeg'].map(n=>at[names.indexOf(n)]?.at);
  // It may look anywhere. This turns it so that it looks along z.
  const away=left&&right?Math.atan2(right[2]-left[2],left[0]-right[0]):0,front=[0,-Math.sin(away/2),0,Math.cos(away/2)],size=at[0].at[1]/home[0][1],base=look(bones.hips.parent);
  const fixes=[],parts=[];
  names.forEach((n,i)=>{
   if(!at[i])return;
   // First its limb has to point as the body's own does at rest. The tip of a finger follows the joint before it.
   const k=next[i],aims=k>=0&&at[k];fixes[i]=aims?aim(turn(front,minus(at[k].at,at[i].at)),minus(home[k],home[i])):/Distal/.test(n)?fixes[parents[i]]||STILL:STILL;
   // Bones in between stay as they are at rest, seen from the last one that moves.
   let up=bones[n].parent;while(up&&!owner.has(up))up=up.parent;
   const held=look(bones[n].parent).turn;parts.push({i,bone:bones[n],own:times(times(fixes[i],front),at[i].turn),up:up?owner.get(up):-1,held:up?times(back(at[owner.get(up)].turn),held):held})
  });
  const row=new Float64Array(207),world=[],now=[];
  function wear(body){
   body.row(row);
   names.forEach((_,i)=>{const q=mirror(row.subarray(3+4*i,7+4*i));world[i]=i?times(world[parents[i]],q):q});
   for(const {i,bone,own,up,held} of parts){now[i]=times(world[i],own);bone.quaternion.set(...unit(times(back(up<0?held:times(now[up],held)),now[i])))}
   bones.hips.position.set(...turn(back(base.turn),minus(place(row).map(v=>v*size),base.at)).map(v=>v/base.size))
  }
  return Object.assign(wear,{size})
 }
};
