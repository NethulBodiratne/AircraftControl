// circuits over random fields: off / ideal / network. Counts crashes and nearest passes
const {chromium}=require("playwright-core");(async()=>{const mode=process.argv[2],a=+process.argv[3],z=+process.argv[4];const b=await chromium.launch({executablePath:"/usr/bin/google-chrome",args:["--no-sandbox"]});
for(let k=a;k<=z;k++){const p=await b.newPage({viewport:{width:900,height:700}});const er=[];p.on("pageerror",e=>er.push(e.message));await p.goto("http://localhost:8123/index.html");await p.waitForTimeout(1500);
const r=await p.evaluate(async([mode,k])=>{const W=(ms)=>new Promise(r=>setTimeout(r,ms));
 // step the simulator and the page together: sim time stands still while the network works, plus the time it is allowed
 S.settings.obst_detector=mode==="network"?"network":mode==="ideal"?"ideal":"off";AUTO.on=mode!=="off";S.mode="simple";
 sim.setOptions({obstacles:"random",fieldSeed:k*37,timeScale:mode==='network'?1:3});
 // a tree on the first straight, where the plane will cruise
 const F=sim.field;F.objects.push({n:75+((k*7)%30),e:((k*13)%9-4)*1.0,h:11,r:3,z:F.height(75+((k*7)%30),0),cls:"tree"});const os=F.solids.bind(F);F.solids=()=>{const l=os();const t=F.objects[F.objects.length-1];return l.includes(t)?l:l.concat([t]);};sim.solid=null;
 const run=async(s,f)=>{const t=sim.t+s;while(sim.t<t){await W(25);if(f&&f())return true;}return false;};
 await run(5);if(mode==="network"){S.obstTry=1;for(let i=0;i<60&&OBST.state!=="ready";i++)await W(500);}
 sim.rx(Protocol.command("mission 3"));await run(1);sim.rx(Protocol.command("arm yes"));let min=1e9,av=0,was=null;
 await run(14,()=>msg("SYS").phase==="TOROLL");
 await run(22,()=>{const p=sim.ac.pos;if(sim.wasFlying)for(const o of sim.obstacles()){const d=Math.hypot(o.n-p[0],o.e-p[1])-o.r;if(-p[2]<(o.z||0)+o.h+.5)min=Math.min(min,d);}return sim.ac.crashed;});
 return [k,sim.ac.crashed?"CRASH":"ok",+min.toFixed(1),AUTO.lastSent>0?1:0,OBST.n,OBST.state,OBST.ms|0];},[mode,k]);console.log(JSON.stringify(r),er.slice(0,1).join());await p.close();}
await b.close();})();
