const {chromium}=require("playwright-core");const fs=require("fs");const N=+process.argv[2],OUT=process.argv[3],SEED=+process.argv[4];(async()=>{fs.mkdirSync(OUT,{recursive:true});const b=await chromium.launch({executablePath:"/usr/bin/google-chrome",args:["--no-sandbox"]});const p=await b.newPage({viewport:{width:600,height:400}});p.on("pageerror",e=>console.log(e.message));
await p.goto("http://localhost:8123/index.html");await p.waitForTimeout(2500);
await p.evaluate(()=>{window.fakeText=0;const oT=CanvasRenderingContext2D.prototype.fillText;CanvasRenderingContext2D.prototype.fillText=function(t){if(!String(t).startsWith("SIM CAM"))oT.apply(this,arguments);};const oR=CanvasRenderingContext2D.prototype.fillRect;CanvasRenderingContext2D.prototype.fillRect=function(x,y,w,h){if(h===18&&x===0)return;oR.apply(this,arguments);};window.LAB=(ctx)=>{const cls=(c)=>{c=String(c);return {"#5b3a1e":3,"#2f6b2a":3,"rgba(255,255,255,.08)":3,"#6a5a48":4,"#d9dde2":4,"#5fb0d9":4,"#c0392b":4,"#e8ecf0":4,"#f2f4f6":4,"#6b625a":2,"#3f6b32":3,"#8a6f4d":7}[c]??(c.startsWith("hsl")?2:1);};
 return new Proxy(ctx,{set(t,k,v){if(k==="fillStyle"||k==="strokeStyle"){const g=cls(v)*32;t[k]=`rgb(${g},${g},${g})`;}else t[k]=v;return true;},get(t,k){const v=t[k];return typeof v==="function"?v.bind(t):v;}});};
 sim.advance=()=>{};});
for(let i=0;i<N;i++){const r=await p.evaluate(async([i,SEED])=>{let a=(i+SEED)*7919+1;const R=()=>{a=(a*16807)%2147483647;return a/2147483647;};
 if(i%8===0)sim.setOptions({obstacles:"random",fieldSeed:SEED+(i>>3)*13+1});
 const F=sim.field;const obs=sim.obstacles();let n,e,h,yaw;const D=Math.PI/180;
 for(let k=0;k<200;k++){if(R()<.7&&obs.length){const o=obs[obs.length*R()|0],d=12+90*R(),az=6.28*R();n=o.n+d*Math.cos(az);e=o.e+d*Math.sin(az);yaw=az+Math.PI+(R()-.5)*1.2;}else{n=(R()-.5)*400;e=(R()-.5)*400;yaw=6.28*R();}h=4+12*R();if(!obs.some(o=>Math.hypot(o.n-n,o.e-e)<o.r+3))break;}
 const g=F.height(n,e);sim.ac.pos=[n,e,-(g+h)];const roll=(R()-.5)*50*D*(R()<.5?.2:1),pitch=(-4+12*R())*D;sim.ac.q=FDM.qFromEuler(roll,pitch,yaw);
 const c=document.createElement("canvas");c.className="demo";c.width=512;c.height=288;const dd=window.drawDetections;detections.length=0;
 {const k=fakeText;} drawDemoCamera(c);const ctx=c.getContext("2d");/* status line redrawn without: render again to a taller one */
 const c2=document.createElement("canvas");c2.width=512;c2.height=288;const hf=sim.camera().hfov,f=256/Math.tan(hf/2*D),pos=camAt(),q=sim.ac.q;const P=(n,e,d)=>{const b=FDM.qRotT(q,[n-pos[0],e-pos[1],d-pos[2]]);return b[0]<.3?null:[256+f*b[1]/b[0],144+f*b[2]/b[0],b[0]];};
 const L=c2.getContext("2d");L.fillStyle="rgb(0,0,0)";L.fillRect(0,0,512,288);L.save();L.translate(256,144);L.rotate(-roll);L.translate(0,Math.tan(pitch)*f);L.fillStyle="rgb(32,32,32)";L.fillRect(-1024,0,2048,900);L.restore();drawSimWorld(LAB(L),512,288,f,P);
 return {img:c.toDataURL("image/png"),lab:c2.toDataURL("image/png"),meta:{pos,agl:h,g,roll,pitch,yaw,hf,obs:obs.filter(o=>Math.hypot(o.n-n,o.e-e)<200)}};},[i,SEED]);
 const w=(n,d)=>fs.writeFileSync(`${OUT}/${String(i).padStart(4,"0")}${n}`,d);w(".png",Buffer.from(r.img.split(",")[1],"base64"));w("_l.png",Buffer.from(r.lab.split(",")[1],"base64"));w(".json",JSON.stringify(r.meta));}
console.log("ok");await b.close();})();
