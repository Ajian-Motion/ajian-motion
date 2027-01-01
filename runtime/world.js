/* The door of ajian-live.js, the one file that build_live.py makes for games.

     const world = await AjianLive.start({threads: 1})      helpers that think, so that no picture waits for them
     const one = world.body({x: 0, z: 0, face: 0})          a player, see live.js
     const wear = AjianLive.three(bones)                    puts its pose on a character, see wear.js
     world.stop()

   solver: a function whose text is the whole solver, so that a helper can be made from it. files: what it needs to know. */
'use strict';
const World=(solver,files)=>{
 const parts=solver(),{Live}=parts,kit=parts.Steps.create(files.body),node=typeof window==='undefined'&&typeof require==='function'?require('node:worker_threads'):null;
 const begin=({Steps,Reflexes,Live},{body,gaits,reflexes},kit=Steps.create(body))=>()=>Live.mind(kit,Reflexes.create(kit,reflexes),Steps.gaits(gaits));
 // A helper says hello when it has practised a little. Where a page may have none, its own thread has to do.
 const hire=()=>new Promise(done=>{
  const own=()=>done({bodies:0,ask:Live.here(begin(parts,files,kit)()),stop(){}});
  const text=`const parts=(${solver})(),begin=${begin},open=(port,files)=>{const mind=begin(parts,files);parts.Live.warm(mind());parts.Live.serve(port,mind());port.postMessage('ready')};`;
  try{
   const helper=node?new node.Worker(text+'const {parentPort,workerData}=require("node:worker_threads");open(parentPort,workerData)',{eval:true,workerData:files}):new Worker(URL.createObjectURL(new Blob([text+'onmessage=e=>open(self,e.data)'],{type:'text/javascript'})));
   const ready=()=>{helper.unref?.();done({bodies:0,ask:Live.call(helper),stop(){helper.terminate()}})},fail=e=>{e.preventDefault?.();helper.terminate();own()};
   if(node){helper.once('message',ready);helper.once('error',fail)}else{helper.onmessage=ready;helper.onerror=fail;helper.postMessage(files)}
  }catch{own()}
 });
 let count=0;
 async function start({threads=1}={}){
  const team=await Promise.all(Array.from({length:threads},hire));
  return {
   // rank: who is answered first when many ask at once
   body(place={},{rank=0}={}){
    const helper=team.reduce((a,b)=>b.bodies<a.bodies?b:a),one=Live.player(kit,helper.ask,{id:++count,place,rank}),{leave}=one;
    helper.bodies++;one.leave=()=>{one.leave=()=>{};helper.bodies--;leave()};return one
   },
   stop(){for(const helper of team)helper.stop()}
  }
 }
 // joints: the names of the 21 joints of pose(). names, parents, rest: the 51 of row(), and where they are at rest.
 return {start,three:Wear(files),joints:files.body.names,names:files.names,parents:files.parents,rest:files.rest}
};
