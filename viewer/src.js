import * as THREE from 'three';
import {OrbitControls} from 'three/examples/jsm/controls/OrbitControls.js';
const Q=new URLSearchParams(location.search), name=Q.get('m')||'digitalhub', $=id=>document.getElementById(id);
const J=p=>fetch(`${name}/${p}`).then(r=>r.json()), Bn=p=>fetch(`${name}/${p}`).then(r=>r.arrayBuffer());
const COL={Walls:0xc9c5bd,Partitions:0xe3d3b8,Slabs:0xe2dfd8,Columns:0x8d8a84,Beams:0x8a97a6,Roof:0xb9b4aa,Coverings:0xdedad2,'Windows and glazing':0xa9c3cf,Doors:0xb08d62,Stairs:0xbab5ab,Ventilation:0x3f8fc4,Heating:0xd9822b,Sanitary:0x4c9a6a,Plumbing:0x4c9a6a};
const C={robot:0x1f5fbf,crew:0xe06c1f,todo:0x8b8b8b,sel:0xd62f6b};
const TITLES={digitalhub:'DigitalHub',clinic:'Medical-Dental Clinic',hospital:'West Riverside Hospital'};
const [M,R,vb,fb]=await Promise.all([J('model.json'),J('run.json'),Bn('v.bin'),Bn('f.bin')]);
const V=new Float32Array(vb),F=new Uint32Array(fb);
const cv=$('gl'), rn=new THREE.WebGLRenderer({canvas:cv,antialias:true,preserveDrawingBuffer:true}); rn.setPixelRatio(devicePixelRatio); rn.setClearColor(0xffffff);
const sc=new THREE.Scene(); sc.add(new THREE.HemisphereLight(0xffffff,0xb8b4ac,2.2)); const sun=new THREE.DirectionalLight(0xffffff,1.8); sun.position.set(-30,-50,80); sc.add(sun);
const cam=new THREE.PerspectiveCamera(32,1,.1,2000); cam.up.set(0,0,1); const oc=new OrbitControls(cam,cv);
const vattr=new THREE.BufferAttribute(V,3), meshes=[];
const groups={}; M.elements.forEach((e,i)=>{(groups[e.c+'|'+e.f]??=[]).push(i)});
for(const k in groups){ const [c,f]=k.split('|'); let n=0; groups[k].forEach(i=>n+=M.elements[i].m); const ix=new Uint32Array(n); let o=0; groups[k].forEach(i=>{const e=M.elements[i]; ix.set(F.subarray(e.o,e.o+e.m),o); o+=e.m});
 const g=new THREE.BufferGeometry(); g.setAttribute('position',vattr); g.setIndex(new THREE.BufferAttribute(ix,1)); g.boundingSphere=new THREE.Sphere(new THREE.Vector3(0,0,0),1e4);
 const m=new THREE.Mesh(g,new THREE.MeshLambertMaterial({color:COL[c],flatShading:true,side:2,transparent:true,opacity:1,polygonOffset:true,polygonOffsetFactor:1,polygonOffsetUnits:1})); m.userData={c,f:+f}; m.frustumCulled=false; sc.add(m); meshes.push(m);}
const byG={}; M.elements.forEach(e=>byG[e.g]=e);
let selMesh=null; function select(g){ if(selMesh){sc.remove(selMesh);selMesh=null} const e=byG[g]; if(!e)return null; const q=new THREE.BufferGeometry(); q.setAttribute('position',vattr); q.setIndex(new THREE.BufferAttribute(F.slice(e.o,e.o+e.m),1)); selMesh=new THREE.Mesh(q,new THREE.MeshLambertMaterial({color:C.sel,flatShading:true,side:2})); selMesh.frustumCulled=false; sc.add(selMesh); return e}
// work points
const n=R.anchors.length, pts=new THREE.InstancedMesh(new THREE.SphereGeometry(.17,12,8),new THREE.MeshBasicMaterial(),n), mt=new THREE.Matrix4(), col=new THREE.Color(); sc.add(pts); pts.frustumCulled=false;
const disc=new THREE.CircleGeometry(.9,40), ring=new THREE.RingGeometry(.84,.9,40); const stG=new THREE.Group(); sc.add(stG);
const planG=new THREE.Group(); sc.add(planG);
function circles(g,L,color,op){ L.forEach(s=>{ const a=new THREE.Mesh(disc,new THREE.MeshBasicMaterial({color,transparent:true,opacity:op,depthWrite:false})),b=new THREE.Mesh(ring,new THREE.MeshBasicMaterial({color})); for(const x of [a,b]){x.position.set(s.xyz[0],s.xyz[1],s.xyz[2]+.24); x.userData.f=s.xyz[2]; x.renderOrder=3; g.add(x)}})}
circles(stG,R.stations,C.robot,.22); circles(planG,R.plan,C.robot,.12);
// schematic robot and worker (the drilling crew is one worker)
const box=(x,y,z,c)=>{const m=new THREE.Mesh(new THREE.BoxGeometry(x,y,z),new THREE.MeshLambertMaterial({color:c})); return m};
const rob=new THREE.Group(); {const a=box(1.0,.6,.45,0x1f5fbf); a.position.z=.3; const b=box(.28,.28,1.5,0x16458c); b.position.z=1.2; rob.add(a,b);} const arm=new THREE.Mesh(new THREE.CylinderGeometry(.06,.06,1,10),new THREE.MeshLambertMaterial({color:0x16458c})); sc.add(rob,arm);
const env=new THREE.Mesh(new THREE.CylinderGeometry(.9,.9,1,48,1,true),new THREE.MeshBasicMaterial({color:C.robot,transparent:true,opacity:.16,side:2,depthWrite:false})); env.rotation.x=Math.PI/2; const envG=new THREE.Group(); envG.add(env); env.renderOrder=4; sc.add(envG);
const crew=new THREE.Group(); for(const dx of [0]){const b=new THREE.Mesh(new THREE.CapsuleGeometry(.2,.95,6,12),new THREE.MeshLambertMaterial({color:C.crew})); b.rotation.x=Math.PI/2; b.position.set(dx,0,.75); const h=new THREE.Mesh(new THREE.SphereGeometry(.17,14,10),new THREE.MeshLambertMaterial({color:0xf5c542})); h.position.set(dx,0,1.6); crew.add(b,h)} sc.add(crew);
const S={view:+(Q.get('v')||1),floor:Q.get('f')??'all',t:+(Q.get('t')||0),sel:Q.get('sel')||'',hide:new Set((Q.get('hide')||'').split(',').filter(Boolean))};
const tag=(c)=>`<i style="background:#${c.toString(16).padStart(6,'0')}"></i>`, hm=t=>`${Math.floor(t/60)} h ${String(Math.floor(t%60)).padStart(2,'0')} min`, num=x=>x.toLocaleString('en-US');
const fz=()=>S.floor==='all'?null:M.floors[+S.floor];
const TY={RELOCATE:'Relocate robot',ROBOT_WORK:'Robot drilling',CREW_WORK:'Crew drilling',REWORK:'Rework'};
function table(h,rows){return `<table><tr>${h.map(x=>`<th>${x}</th>`).join('')}</tr>${rows.map(r=>`<tr class="${r.cls||''}">${r.map(x=>`<td>${x}</td>`).join('')}</tr>`).join('')}</table>`}
function kv(o){return `<table class="kv">${o.map(([a,b])=>`<tr><td>${a}</td><td>${b}</td></tr>`).join('')}</table>`}
function draw(){
 const f=S.floor==='all'?null:+S.floor, z=fz(), v=S.view;
 document.querySelectorAll('nav b').forEach((b,i)=>b.className=i+1===v?'on':''); $('gantt').style.display=v===3?'block':'none';
 for(const m of meshes){const {c,f:mf}=m.userData; const svc=['Ventilation','Heating','Sanitary','Plumbing'].includes(c); let on=f===null||mf===f; if(f!==null&&c==='Roof')on=false; if(f!==null&&c==='Coverings')on=false; if(S.hide.has(c)||(v>1&&(c==='Partitions'||c==='Doors')))on=false; m.visible=on; const soft=v===1&&f===null&&!svc; m.material.opacity=soft?(['Roof','Slabs','Coverings'].includes(c)?.1:.2):(svc&&v>1?.55:1); m.material.depthWrite=!soft; m.renderOrder=soft?2:0; m.material.color.set(svc&&v>1?0x9fb0b8:COL[c])}
 const e=S.sel?select(S.sel):(select(''),null); if(selMesh)selMesh.visible=v<3;
 // state of the run
 const st=new Uint8Array(n); let now={}, last=null; const cnt=[0,0,0];
 if(v===3)for(const x of R.trace){ if(x.t==='ROBOT_WORK'||x.t==='CREW_WORK'){ const who=x.t==='ROBOT_WORK'?1:2; const k=x.e<=S.t?x.b.length:x.s<S.t?Math.floor(x.b.length*(S.t-x.s)/(x.e-x.s)):0; for(let i=0;i<k;i++)st[x.b[i]]=who} if(x.s<=S.t&&x.e>S.t)x.r.split('+').forEach(r=>now[r]=x)}
 st.forEach(x=>cnt[x]++);
 R.anchors.forEach((a,i)=>{const on=v>1&&(z===null||a[3]===z); mt.makeScale(on?1:0,on?1:0,on?1:0); mt.setPosition(a[0],a[1],a[2]-.1); pts.setMatrixAt(i,mt); col.set(v===2?(e&&a[5].includes(e.g)?C.sel:C.crew):[C.todo,C.robot,C.crew][st[i]]); pts.setColorAt(i,col)}); pts.instanceMatrix.needsUpdate=true; pts.instanceColor.needsUpdate=true; pts.material.needsUpdate=true;
 for(const [g,k] of [[stG,2],[planG,3]])g.children.forEach(x=>x.visible=v===k&&(z===null||x.userData.f===z));
 rob.visible=arm.visible=envG.visible=crew.visible=false;
 if(v===3){ const rn_=Object.keys(now).find(k=>k!=='crew'); let r=rn_?now[rn_]:null; if(!r)r=R.trace.filter(x=>x.t==='ROBOT_WORK'&&x.e<=S.t).pop();
  const pos=x=>x.xyz||R.trace.find(y=>y.t==='RELOCATE'&&y.e===x.s&&y.r!=='crew')?.xyz; const p=r&&pos(r);
  if(p&&(z===null||p[2]===z)){rob.visible=envG.visible=true; rob.position.set(p[0],p[1],p[2]); const h=M.soffit[M.floors.indexOf(p[2])]-p[2]; envG.position.set(p[0],p[1],p[2]+h/2); envG.scale.set(1,1,h);
   if(r.t==='ROBOT_WORK'&&r.e>S.t){const a=R.anchors[r.b[Math.min(r.b.length-1,Math.floor(r.b.length*(S.t-r.s)/(r.e-r.s)))]]; const A=new THREE.Vector3(p[0],p[1],p[2]+1.95),B=new THREE.Vector3(a[0],a[1],a[2]); arm.visible=true; arm.position.copy(A).add(B).multiplyScalar(.5); arm.scale.set(1,A.distanceTo(B),1); arm.quaternion.setFromUnitVectors(new THREE.Vector3(0,1,0),B.clone().sub(A).normalize())}}
  const c=now.crew; if(c){let q; if(c.t==='RELOCATE')q=[c.xyz[0]+1.2,c.xyz[1],c.xyz[2]]; else if(c.b.length){const a=R.anchors[c.b[Math.min(c.b.length-1,Math.floor(c.b.length*(S.t-c.s)/(c.e-c.s)))]]; q=[a[0],a[1],a[3]]} if(q&&(z===null||q[2]===z)){crew.visible=true; crew.position.set(...q)}}
 }
 // side panel
 let H='';
 if(v===1){ H+='<h3>IFC files</h3>'+table(['File','Schema','Elements'],M.files.map(x=>[x.file.replace('.ifc','').replace(/_/g,'_<wbr>'),x.schema,num(x.elements)])); const cc={}; M.elements.forEach(x=>cc[x.c]=(cc[x.c]||0)+1); H+='<h3>Displayed groups</h3><div class="lg">'+Object.keys(COL).filter(c=>cc[c]).map(c=>`<label data-c="${c}">${tag(COL[c])}${c} <u>${num(cc[c])}</u></label>`).join('')+'</div>'; }
 if(e&&v<3){ const p=e.p||{}, pick=[['Größe','Size (mm)'],['Size','Size'],['Länge','Length (mm)'],['Length','Length'],['Systemname','System'],['System Name','System']].filter(([k])=>p[k]!==undefined).map(([k,l])=>[l,p[k]]); H+=`<h3>Selected element</h3>`+kv([['Class',e.k],['GlobalId',`<small>${e.g}</small>`],['Name',e.n],['File',e.file.replace(/_/g,'_<wbr>')],...pick]); if(v===2){const L=R.anchors.filter(a=>a[5].includes(e.g)); H+=`<h3>Work points on its service run</h3>`+table(['x (m)','y (m)','z (m)'],L.slice(0,5).map(a=>[a[0].toFixed(2),a[1].toFixed(2),a[2].toFixed(2)]))+`<p>${L.length} points in total</p>`} }
 if(v===2){ const A=R.anchors.filter(a=>z===null||a[3]===z).length, P=R.stations.filter(s=>z===null||s.xyz[2]===z).length; H=`<h3>Derived from the IFC model</h3>`+kv([[tag(C.crew)+'Work points',num(A)],[tag(C.robot)+'Robot positions',num(P)],['Stage','before partitions'],['Work radius','0.90 m'],['Height range','2.65–5.00 m'],['Clearance to walls','0.45 m']])+H }
 if(v===3){ const act=R.trace, near=[...act.filter(x=>x.e<=S.t).sort((a,b)=>a.e-b.e).slice(-4),...act.filter(x=>x.s<=S.t&&x.e>S.t),...act.filter(x=>x.s>S.t).sort((a,b)=>a.s-b.s).slice(0,4)].sort((a,b)=>a.s-b.s);
  H+=`<h3>Simulated run</h3>`+kv([['Clock',hm(S.t)],[tag(C.robot)+'Done by robot',num(cnt[1])],[tag(C.crew)+'Done by crew',num(cnt[2])],[tag(C.todo)+'Remaining',num(cnt[0])],['Stage','before partitions'],['Relocation time',R.setup+' min, attended'],['Finish, with robot',hm(R.T)],['Finish, crew only',hm(R.manual)]]);
  H+=`<h3>Generated activities</h3>`+table(['Id','Activity','Start','End'],near.map(x=>{const r=[x.id,TY[x.t]+(x.n?` (${x.n})`:''),x.s.toFixed(1),x.e.toFixed(1)]; r.cls=x.s<=S.t&&x.e>S.t?'now':x.e<=S.t?'old':''; return r}))+`<p>${R.n_act} activities, ${num(R.n_arc)} precedence arcs</p>`; gantt() }
 $('side').innerHTML=H; $('side').querySelectorAll('label').forEach(l=>{l.style.opacity=S.hide.has(l.dataset.c)?.4:1; l.onclick=()=>{S.hide.has(l.dataset.c)?S.hide.delete(l.dataset.c):S.hide.add(l.dataset.c); draw()}}); render();
}
function gantt(){ const g=$('gantt'),W=g.clientWidth,H=g.clientHeight,w=60,a=Math.max(0,Math.min(R.T-w,S.t-w/2)),L=84,X=t=>L+(t-a)/w*(W-L-10); const rows=[['Robot',x=>x.r!=='crew'],['Crew',x=>x.r.includes('crew')]]; const c={RELOCATE:'#7a4fb0',ROBOT_WORK:'#1f5fbf',CREW_WORK:'#e06c1f',REWORK:'#b03030'}; let s='';
 rows.forEach(([nm,fn],i)=>{const y=26+i*30; s+=`<text x="6" y="${y+15}">${nm}</text><rect x="${L}" y="${y}" width="${W-L-10}" height="22" fill="#f1efea"/>`; R.trace.filter(x=>fn(x)&&x.e>a&&x.s<a+w).forEach(x=>{const p=Math.max(X(x.s),L),q=Math.min(X(x.e),W-10); s+=`<rect x="${p}" y="${y}" width="${Math.max(q-p-1.2,.8)}" height="22" fill="${c[x.t]}" opacity="${x.s>S.t?.45:1}"/>`})});
 for(let t=Math.ceil(a/10)*10;t<=a+w;t+=10)s+=`<line x1="${X(t)}" x2="${X(t)}" y1="86" y2="90" stroke="#777"/><text x="${X(t)}" y="103" text-anchor="middle">${t}</text>`;
 s+=`<line x1="${X(S.t)}" x2="${X(S.t)}" y1="20" y2="88" stroke="#111" stroke-width="2"/>`; let x=L; s+=`<text x="6" y="103">Time (min)</text>`; for(const k in c){ s+=`<rect x="${x}" y="6" width="11" height="11" fill="${c[k]}"/><text x="${x+16}" y="16">${TY[k]}</text>`; x+=TY[k].length*7.2+38} g.innerHTML=`<svg width="${W}" height="${H}">${s}</svg>`; g.onclick=ev=>{const r=g.getBoundingClientRect(); S.t=Math.max(0,Math.min(R.T,a+(ev.clientX-r.left-L)/(W-L-10)*w)); draw()} }
function render(){const w=cv.clientWidth,h=cv.clientHeight; rn.setSize(w,h,false); cam.aspect=w/h; cam.updateProjectionMatrix(); rn.render(sc,cam)}
function frame(c,d,az,el){c=c.map(Number); oc.target.set(...c); const A=az*Math.PI/180,E=el*Math.PI/180; cam.position.set(c[0]+d*Math.cos(E)*Math.cos(A),c[1]+d*Math.cos(E)*Math.sin(A),c[2]+d*Math.sin(E)); oc.update()}
const bb=[[1e9,1e9,1e9],[-1e9,-1e9,-1e9]]; for(const e of M.elements){const v=F[e.o]*3; for(let i=0;i<3;i++){bb[0][i]=Math.min(bb[0][i],V[v+i]);bb[1][i]=Math.max(bb[1][i],V[v+i])}}
const [b0,b1]=bb, mid=b0.map((x,i)=>(x+b1[i])/2), dg=Math.hypot(...b0.map((x,i)=>b1[i]-x)); const cq=Q.get('cam')?.split(',').map(Number); cq?frame(cq.slice(0,3),cq[3],cq[4],cq[5]):frame(mid,dg*1.75,-60,34);
$('title').textContent=TITLES[name]||name; const fs=$('floor'); fs.innerHTML='<option value="all">All floors</option>'+M.floors.map((z,i)=>`<option value="${i}">Floor at ${z.toFixed(2)} m</option>`).join(''); fs.value=S.floor; fs.onchange=()=>{S.floor=fs.value;draw()};
document.querySelectorAll('nav b').forEach((b,i)=>b.onclick=()=>{S.view=i+1;draw()}); oc.addEventListener('change',render); addEventListener('resize',draw);
let dn; cv.onpointerdown=e=>dn=[e.clientX,e.clientY]; cv.onpointerup=e=>{ if(Math.hypot(e.clientX-dn[0],e.clientY-dn[1])>3||S.view===3)return; const r=cv.getBoundingClientRect(),rc=new THREE.Raycaster(); rc.setFromCamera(new THREE.Vector2((e.clientX-r.left)/r.width*2-1,1-(e.clientY-r.top)/r.height*2),cam); const h=rc.intersectObjects(meshes.filter(m=>m.visible))[0]; if(!h){S.sel='';return draw()} let i=h.faceIndex*3; for(const k of groups[h.object.userData.c+'|'+h.object.userData.f]){if(i<M.elements[k].m){S.sel=M.elements[k].g;break} i-=M.elements[k].m} draw()};
addEventListener('keydown',e=>{if(e.key==='ArrowRight')S.t=Math.min(R.T,S.t+1);else if(e.key==='ArrowLeft')S.t=Math.max(0,S.t-1);else return; draw()});
window.S=S;window.R=R;window.M=M;window.draw=draw;window.frame=frame;draw();window.ready=true;
