#!/usr/bin/env node
// Where the ground station does its work (ground/web/static/placer.js), with
// made-up processors: node tests/test_placer.js
"use strict";
require("../ground/web/static/placer.js");
let fails = 0; const check = (c, what) => { if (!c) { fails++; console.log("  FAIL", what); } };
// speed: {cpu, gpu, npu: ms per unit at rest}; loads(t): what else keeps them busy
function run(speed, o = {}) {
  Placer.did("CPU", 0, 1e7); for (const p of ["CPU", "GPU", "NPU"]) Placer.did(p, 0, (run.t0 = (run.t0 || 0) + 1000));
  const P = new Placer({ deadline: 4000, every: 4000, ...o.opts }), way = [], t0 = run.t0; let took = 0;
  for (const k of Object.keys(speed)) P.add(k, k.toUpperCase());
  for (let i = 0; i < (o.jobs || 60); i++) {
    const t = t0 + i * (P.o.every / 1000), size = o.size ? o.size(i) : 1, L = o.load ? o.load(i) : {}, all = {};
    for (const k of Object.keys(speed)) all[k] = { times: 1, plus: 0, ...L[k] };
    if (o.others) for (const [p, ms] of Object.entries(o.others(i))) Placer.did(p, ms, t);
    const w = P.pick(t, all, size); if (!w) { way.push(null); continue; }
    if (o.broken && o.broken(i, w)) { P.failed(w, t); way.push(w + "!"); continue; }
    const ms = speed[w] * size * all[w].times * (1 + 0.1 * Math.sin(7 * i)) + all[w].plus; took += ms; P.note(w, ms, t, size); way.push(w);
  }
  return { P, way, took, of: (w, a = 0, b = 1e9) => way.slice(a, b).filter((x) => x === w).length };
}
let r = run({ cpu: 200, gpu: 20 }); check(r.of("gpu") >= 52, "a quicker GPU gets the work: " + r.of("gpu"));
r = run({ cpu: 50, gpu: 400 }); check(r.of("cpu") >= 52, "a quicker CPU keeps it: " + r.of("cpu"));
r = run({ cpu: 200, gpu: 90, npu: 10 }); check(r.of("npu") >= 48, "an NPU, where there is one: " + r.of("npu"));
r = run({ cpu: 60, gpu: 30 }, { load: (i) => (i >= 20 && i < 40 ? { gpu: { plus: 300 } } : {}) });
check(r.of("gpu", 6, 20) >= 12 && r.of("cpu", 21, 40) === 19 && r.of("gpu", 42, 60) >= 15, "a busy GPU loses it at once and gets it back: " + r.way.join(" "));
r = run({ cpu: 30, gpu: 60 }, { load: (i) => (i >= 20 && i < 40 ? { cpu: { times: 5 } } : {}) });
check(r.of("cpu", 6, 20) >= 12 && r.of("gpu", 21, 40) === 19 && r.of("cpu", 42, 60) >= 15, "a busy CPU too: " + r.way.join(" "));
r = run({ cpu: 100, gpu: 95 }); check(r.P.changes <= 14 && r.took < 60 * 115, "nearly equal: no flipping: " + r.P.changes);
r = run({ cpu: 100, gpu: 40 }, { size: (i) => [1, 6, 1, 6, 1][i % 5] }); check(r.of("gpu") >= 50, "jobs of different size are compared fairly: " + r.of("gpu"));
r = run({ cpu: 300, gpu: 30 }, { opts: { every: 1000, deadline: 1000 }, others: (i) => (i >= 20 ? { GPU: 800 } : {}) });
check(r.of("cpu", 26, 60) === 34, "a processor our other work fills is left alone while another is in time: " + r.way.join(" "));
r = run({ cpu: 300, gpu: 30 }, { broken: (i, w) => w === "gpu" && i > 10 }); check(r.of("cpu", 11) >= 38, "one that fails is dropped for a while: " + r.way.join(" "));
r = run({ gpu: 30 }, { broken: () => true, jobs: 2 }); check(r.way[1] === null, "none left: said so");
console.log(fails ? `placer: ${fails} FAILED` : "placer: OK"); process.exit(fails ? 1 : 0);
