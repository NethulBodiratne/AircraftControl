/* The search for the original runway (runway.js) away from the page: on
 * another CPU core, or on the GPU (WebGPU) where the computer has one. Both
 * score the same places with the same formula; runwaywork.js decides which.
 *   in:  {id, way: "cpu" | "gpu", key, pts?, w, v, n, want}   out: {id, r, ms}
 *        {id, probe: true}                                   out: {id, cpu, gpu}
 */
"use strict";
importScripts("runway.js");
const F = self.RunwayFinder, N = F.GRID, D2R = Math.PI / 180, NOTHING = 100;
const GROUP = 64;
const WGSL = `
struct U { count: u32, step: u32, least: u32, first: u32 };
@group(0) @binding(0) var<uniform> u: U;
@group(0) @binding(1) var<storage, read> live: array<f32>;
@group(0) @binding(2) var<storage, read> pts: array<f32>;
@group(0) @binding(3) var<storage, read> place: array<vec4f>;
@group(0) @binding(4) var<storage, read_write> score: array<vec2f>;
@compute @workgroup_size(${GROUP}) fn main(@builtin(global_invocation_id) g: vec3u) {
  let k = g.x + u.first; if (k >= arrayLength(&place)) { return; }
  let p = place[k]; var m = 0.0; var sa = 0.0; var sb = 0.0; var aa = 0.0; var bb = 0.0; var ab = 0.0;
  for (var i = 0u; i < u.count; i += 3u * u.step) {
    let x = pts[i]; let y = pts[i + 1u];
    let r = i32(floor(${N / 2}.5 + p.x + x * p.z - y * p.w)); let c = i32(floor(${N / 2}.5 + p.y + x * p.w + y * p.z));
    if (r < 0 || c < 0 || r >= ${N} || c >= ${N}) { continue; }
    let b = live[r * ${N} + c]; if (b > ${NOTHING / 2}.0) { continue; }
    let a = pts[i + 2u]; m += 1.0; sa += a; sb += b; aa += a * a; bb += b * b; ab += a * b;
  }
  if (m * f32(u.step) < f32(u.least)) { score[k] = vec2f(-9.0, 0.0); return; }
  score[k] = vec2f((ab - sa * sb / m) / sqrt(max(1e-6, (aa - sa * sa / m) * (bb - sb * sb / m))), m * f32(u.step));
}`;

let gpu = null, gpuTried = false, gpuWhy = "", refKey = null, ref = null, refBuf = null;
async function openGpu(soft) {
  if (gpuTried) return gpu; gpuTried = true;
  try {
    const a = self.navigator.gpu && await navigator.gpu.requestAdapter({ powerPreference: "high-performance" });
    const info = a && (a.info || {});
    if (!a || (!soft && (a.isFallbackAdapter || info.isFallbackAdapter))) return null;   // a GPU imitated by the CPU is no gain
    const dev = await a.requestDevice(); dev.lost.then(() => { gpu = null; refBuf = null; gpuTried = false; });
    const pipe = await dev.createComputePipelineAsync({ layout: "auto", compute: { module: dev.createShaderModule({ code: WGSL }), entryPoint: "main" } });
    gpu = { dev, pipe };
  } catch (e) { gpu = null; gpuWhy = String(e.message || e); }
  return gpu;
}
function buffer(data, usage) { const b = gpu.dev.createBuffer({ size: Math.max(16, data.byteLength), usage: usage | GPUBufferUsage.COPY_DST }); gpu.dev.queue.writeBuffer(b, 0, data); return b; }
// Scores of the places [n, e, cos, sin]..., in pieces so that the screen gets
// its turn between them
async function scores(liveBuf, ptsBuf, count, places, step, least) {
  const { dev, pipe } = gpu, k = places.length / 4, S = GPUBufferUsage.STORAGE, size = 8 * k, PIECE = 48 * GROUP, made = [];
  const pl = buffer(places, S), out = dev.createBuffer({ size, usage: S | GPUBufferUsage.COPY_SRC }), read = dev.createBuffer({ size, usage: GPUBufferUsage.MAP_READ | GPUBufferUsage.COPY_DST }); made.push(pl, out, read);
  try {
    for (let first = 0; first < k; first += PIECE) {
      const u = buffer(new Uint32Array([count, step, least, first]), GPUBufferUsage.UNIFORM); made.push(u);
      const bind = dev.createBindGroup({ layout: pipe.getBindGroupLayout(0), entries: [u, liveBuf, ptsBuf, pl, out].map((b, binding) => ({ binding, resource: { buffer: b } })) });
      const enc = dev.createCommandEncoder(), ps = enc.beginComputePass(); ps.setPipeline(pipe); ps.setBindGroup(0, bind); ps.dispatchWorkgroups(Math.ceil(Math.min(PIECE, k - first) / GROUP)); ps.end();
      if (first + PIECE >= k) enc.copyBufferToBuffer(out, 0, read, 0, size);
      dev.queue.submit([enc.finish()]);
    }
    await read.mapAsync(GPUMapMode.READ); return new Float32Array(read.getMappedRange()).slice();
  } finally { for (const b of made) b.destroy(); }
}
// The same as matchSteps in runway.js
async function matchGpu(pts, mosaic, want) {
  const win = F.window2(want), D = mosaic.detail(want.n, want.e, 300).data, S = GPUBufferUsage.STORAGE; for (let i = 0; i < D.length; i++) if (D[i] !== D[i]) D[i] = NOTHING;
  const live = buffer(D, S); if (!refBuf) refBuf = buffer(pts, S);
  const run = async (list, step) => {
    const a = new Float32Array(4 * list.length); list.forEach((q, i) => a.set([q.n, q.e, Math.cos(q.rot), Math.sin(q.rot)], 4 * i));
    const s = await scores(live, refBuf, pts.length, a, step, 700); return list.map((q, i) => ({ ...q, score: s[2 * i], cells: s[2 * i + 1] })).filter((q) => q.score > -5);
  };
  try {
    let list = []; for (let r = -6; r <= 6; r += 2) for (let n = -win; n <= win; n += 2) for (let e = -win; e <= win; e += 2) list.push({ n: want.n + n, e: want.e + e, rot: r * D2R });
    const all = await run(list, F.thinned(pts)); if (!all.length) return null;
    const top = (l, ok = () => true) => l.reduce((b, q) => (ok(q) && (!b || q.score > b.score) ? q : b), null), c0 = top(all), far = top(all, (q) => Math.hypot(q.n - c0.n, q.e - c0.e) > 8);
    list = []; for (let r = -1.5; r <= 1.5; r += 0.5) for (let n = -2; n <= 2; n++) for (let e = -2; e <= 2; e++) list.push({ n: c0.n + n, e: c0.e + e, rot: c0.rot + r * D2R });
    return { ...(top(await run(list, 3)) || c0), second: far ? far.score : 0, thin: c0.score };
  } finally { live.destroy(); }
}
// The small fixed jobs that show how loaded the processors are, ms
let sink = 0;
function probeCpu() { const t = performance.now(); let s = 1; for (let i = 1; i < 1500000; i++) s = (s * 1.0000001 + i) % 1e6; sink += s; return performance.now() - t; }
let probeBufs = null;
async function probeGpu() {
  if (!gpu) return null; const S = GPUBufferUsage.STORAGE;
  if (!probeBufs || probeBufs.dev !== gpu.dev) probeBufs = { dev: gpu.dev, live: buffer(new Float32Array(N * N), S), pts: buffer(new Float32Array(3000), S) };
  const t = performance.now(); await scores(probeBufs.live, probeBufs.pts, 3000, new Float32Array(4 * GROUP), 1, 1); return performance.now() - t;
}
self.onmessage = async (ev) => {
  const q = ev.data;
  try {
    if (q.open) { const g = await openGpu(q.soft); postMessage({ id: q.id, gpu: !!g, why: gpuWhy }); return; }
    if (q.probe) { const cpu = probeCpu(); postMessage({ id: q.id, cpu, gpu: await probeGpu() }); return; }
    if (q.key !== refKey) { refKey = q.key; ref = q.pts; if (refBuf) refBuf.destroy(); refBuf = null; }
    const t = performance.now(), m = new F.Mosaic(1e9); m.w = q.w; m.v = q.v; m.n = q.n;
    if (q.way === "gpu" && !gpu) throw new Error("the GPU has gone");
    const r = q.way === "gpu" ? await matchGpu(ref, m, q.want) : F.matchGround(ref, m, q.want);
    postMessage({ id: q.id, r, ms: performance.now() - t });
  } catch (e) { postMessage({ id: q.id, error: String(e && e.message || e) }); }
};
