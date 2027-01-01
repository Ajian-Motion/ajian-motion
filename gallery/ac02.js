/* Interactive preview for the official gallery. Public sources have no mesh.
   This module never records or implies acceptance of the full-kit agreement. */
(() => {
  'use strict';
  const {inv, qm, dot, unit} = Geometry;
  const rig = AjianLibrary.rig;
  const source = document.querySelector('meta[name="ajian-preview"]')?.content;
  const local = location.protocol === 'file:';
  const manifest = {size:47440117, sha256:'90b883a7c19a83b387c91a3711c36380bf691adeb1c0f318113a9c7605bd19b9'};
  function localFile() {
    return new Promise((resolve,reject) => {
      const s = document.createElement('script');
      s.onload = () => {
        const data = window.ajianPreviewFile;
        delete window.ajianPreviewFile;
        s.remove();
        if (!data) return reject(Error('Missing local preview data'));
        try {
          if (Uint8Array.fromBase64) return resolve(Uint8Array.fromBase64(data));
          const result = new Uint8Array(manifest.size);
          for (let start=0; start<data.length; start+=262144) {
            const part=atob(data.slice(start,start+262144));
            for (let i=0; i<part.length; i++) result[start*3/4+i]=part.charCodeAt(i);
          }
          resolve(result);
        } catch(e) { reject(e) }
      };
      s.onerror=()=>{s.remove();resolve(null)};
      s.src='../local/ajian-preview.js';
      document.head.append(s);
    });
  }
  async function unpack() {
    if(!local&&!source) return null;
    let raw;
    if(local) raw=await localFile();
    else {
      const url=new URL(source,location.href);
      if(url.origin!==location.origin) throw Error('Invalid character origin');
      const response=await fetch(url,{credentials:'same-origin',cache:'force-cache'});
      if(!response.ok) throw Error('Preview unavailable');
      if(!response.body)raw=new Uint8Array(await response.arrayBuffer());
      else{
        const reader=response.body.getReader();
        raw=new Uint8Array(manifest.size);
        let n=0,shown=-1;
        for(;;){
          const {value,done}=await reader.read();
          if(done)break;
          raw.set(value,n);n+=value.length;
          const percent=Math.floor(n*92/manifest.size);
          if(shown!==percent){
            window.dispatchEvent(new CustomEvent('ajian-progress',{detail:percent}));
            shown=percent;
          }
        }
        if(n!==manifest.size)throw Error('Incomplete preview asset');
      }
    }
    if(!raw)return null;
    if(!crypto.subtle || raw.length!==manifest.size)throw Error('AC02 requires HTTPS, localhost or a local file');
    const hash=Array.from(new Uint8Array(await crypto.subtle.digest('SHA-256',raw)),x=>x.toString(16).padStart(2,'0')).join('');
    if(hash!==manifest.sha256)throw Error('Invalid AC02 file');
    const {cfg,banks}=JSON.parse(new TextDecoder().decode(raw));raw=null;
    if (!rig.ids.every((j,i)=>cfg.rig.ids[i]===j&&cfg.rig.b[j][1]===rig.parent[j]))throw Error('AC02 rig mismatch');
    const assets={};
    for(const [name,chunks] of Object.entries(cfg.banks)){
      Object.assign(assets,await unbundle(banks[name],chunks));
      delete banks[name];
    }
    window.dispatchEvent(new CustomEvent('ajian-progress',{detail:100}));
    return {cfg,assets};
  }
  function actorView(gl,loaded){
    const {cfg,assets}=loaded;
    const bind=cfg.rig.b.map(row=>unit(row.slice(5)));
    cfg.clips={take:{frames:2,sec:1,props:{}}};
    assets.pose_take=new Float32Array(442);
    const engine=motionLab(cfg,assets);
    const paint=renderLab(gl,cfg,assets,engine);
    const stream=engine.streams.take;
    function set(track){
      // Convert the neutral local rotations to the character's bind basis.
      const arr=new Float32Array(221*track.poses.length);
      track.poses.forEach((row,n)=>{
        const base=221*n;
        arr.set(row.slice(0,3),base);
        rig.ids.forEach((j,i)=>{
          const k=3+4*i, dest=base+k;
          const q=unit(qm(inv(bind[rig.parent[j]]),qm(row.slice(k,k+4),bind[j])));
          if(n && dot(q,arr.subarray(dest-221,dest-217))<0)for(let a=0;a<4;a++)q[a]=-q[a];
          arr.set(q,dest);
        });
        arr.set([0,0,0,0,0,.025,.15,-1,-1,0,0,0,0,1],base+207);
      });
      Object.assign(stream,{frames:track.poses.length,sec:track.duration,arr});
    }
    return {set, draw(view,time){paint(engine.pose('take',time),view)}};
  }
  window.AjianPreview = {async create(gl) {
    if(!gl || !gl.createVertexArray)return null;
    const asset=await unpack();
    if(!asset)return null;
    return actorView(gl,asset);
  }};
})();
