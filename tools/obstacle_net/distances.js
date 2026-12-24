const fs=require("fs");require("../../ground/web/static/obstacles.js");
const Y=new Float32Array(fs.readFileSync("./sim_y.bin").buffer),M=8*72*128,D=Math.PI/180;const B={};let fa=0,nf=0;const cls={};
for(let i=0;i<200;i++){const m=JSON.parse(fs.readFileSync(`./sim_test/${String(i).padStart(4,"0")}.json`));const h=m.agl+.1,alt=-m.pos[2];
 const cr=Math.cos(m.roll),sr=Math.sin(m.roll),blank=(u,v)=>{const x=u+.5-64,y=v+.5-36;return Math.abs(x*cr+y*sr)>63||Math.abs(-x*sr+y*cr)>35.3;};
 const F=Obstacles.find(Y.subarray(i*M,(i+1)*M),{roll:0,pitch:m.pitch,h,hfov:m.hf,blank}).filter(f=>f.dist<100&&f.dist*Math.tan(f.top)>-4);nf+=F.length;const used=new Set();
 for(const o of m.obs){const dn=o.n-m.pos[0],de=o.e-m.pos[1],d=Math.hypot(dn,de);let b=Math.atan2(de,dn)-m.yaw;b-=2*Math.PI*Math.round(b/(2*Math.PI));const top=(o.z||0)+o.h-alt;
  if(d>90||Math.abs(b)>38*D||top<-4)continue;/* in the picture (roughly) */const el=Math.atan2(top-o.h/2,d);const X=Math.tan(b),Z=-Math.tan(el-m.pitch),x=X*cr+Z*sr,z=-X*sr+Z*cr;if(Math.abs(x)>.95||Math.abs(z)>.53)continue;
  // hidden behind something nearer?
  if(m.obs.some(q=>{const a=q.n-m.pos[0],c=q.e-m.pos[1],e=Math.hypot(a,c);if(q===o||e>d)return false;let w=Math.atan2(c,a)-m.yaw-b;w-=2*Math.PI*Math.round(w/(2*Math.PI));return Math.abs(w)<Math.atan(q.r/e);}))continue;
  let best=null,bd=9;F.forEach((f,k)=>{const g=Math.max(0,Math.abs(f.bearing-b)-f.width/2-Math.atan(o.r/d))/D;const r=Math.abs(Math.log(f.dist/d));if(g<2&&r<bd){bd=r;best=k;}});
  const key=o.cls+" "+(d<30?"0-30":d<60?"30-60":"60-90");const q=B[key]=B[key]||{n:0,hit:0,e:[]};q.n++;if(best!=null&&bd<.7){q.hit++;q.e.push(F[best].dist/d);used.add(best);const c=cls[o.cls]=cls[o.cls]||{};c[F[best].cls]=(c[F[best].cls]||0)+1;}
  if(process.argv[2]&&(best==null||bd>=.7)&&d<60)console.log(i,o.cls,d.toFixed(0),(b/D).toFixed(0),"h",o.h.toFixed(1),"top",top.toFixed(1),"nearest",best!=null?F[best].dist.toFixed(0):"-");}
 // false: nothing real near in direction
 F.forEach((f,k)=>{if(!m.obs.some(o=>{const dn=o.n-m.pos[0],de=o.e-m.pos[1],d=Math.hypot(dn,de);let b=Math.atan2(de,dn)-m.yaw-f.bearing;b-=2*Math.PI*Math.round(b/(2*Math.PI));return Math.abs(b)<Math.atan(o.r/d)+f.width/2+2*D;}))fa++;});}
const md=(a,p)=>a.sort((x,y)=>x-y)[Math.floor(a.length*p)];for(const k of Object.keys(B).sort()){const q=B[k];console.log(k.padEnd(16),"found",q.hit+"/"+q.n,"dist ratio 10/50/90 %:",[.1,.5,.9].map(p=>q.e.length?md(q.e,p).toFixed(2):"-").join(" "));}
console.log("false",fa,"of",nf,JSON.stringify(cls));
