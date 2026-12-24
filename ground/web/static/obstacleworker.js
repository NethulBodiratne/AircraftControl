/* The obstacle network away from the page, on whichever
 * processor it is asked to use: "cpu", "gpu" (WebGPU) or "npu" (WebNN).
 * obstaclework.js decides which.
 * On the CPU a compressed copy runs (nn/obstacles_cpu.onnx, 8-bit weights): a
 * third faster there, and hardly worse. The others get nn/obstacles.onnx.
 * One worker for each way: they load and run without waiting for each other.
 *   in:  {id, open: way, base, soft}          out: {id, ok: true | why not, ms: time per picture}
 *        {id, way, pic: ImageBitmap, roll}    out: {id, y: Float32Array 8 x 72 x 128, ms: {turn, net}}
 */
"use strict";
const W = 512, H = 288, MEAN = 0.45, SD = 0.24;
let rt = null, where = "", cv = null; const ses = {}; let took = null;
const EP = { cpu: ["wasm"], gpu: ["webgpu"], npu: [{ name: "webnn", deviceType: "npu", powerPreference: "high-performance" }] };
const get = async (url) => { const r = await fetch(url); if (!r.ok) throw new Error(url + ": " + r.status); return new Uint8Array(await r.arrayBuffer()); };
async function load(base) {
  if (rt) return;
  importScripts(base + "nn/ort.js"); const o = self.ort;
  o.env.logLevel = "error"; o.env.wasm.wasmPaths = { mjs: base + "nn/ort-wasm.js" };
  // More than one thread only where the page may share memory (gcs.py allows
  // it); half the cores at most: the page, the video and the rest run too.
  o.env.wasm.numThreads = self.crossOriginIsolated ? Math.max(1, Math.min(4, (navigator.hardwareConcurrency || 2) >> 1)) : 1;
  o.env.wasm.wasmBinary = await get(base + "nn/ort.wasm"); where = base;
  rt = o;
}
async function possible(way, soft) {
  if (way === "gpu") { const a = navigator.gpu && await navigator.gpu.requestAdapter({ powerPreference: "high-performance" }); if (!a) return "none in this browser"; if (!soft && (a.isFallbackAdapter || (a.info && a.info.isFallbackAdapter))) return "imitated by the CPU"; }
  if (way === "npu") { if (!navigator.ml) return "none in this browser"; try { await navigator.ml.createContext({ deviceType: "npu" }); } catch (e) { return "none found"; } }
  return "";
}
async function open(way, soft) {
  try {
    ses[way] = await rt.InferenceSession.create(await get(where + (way === "cpu" ? "nn/obstacles_cpu.onnx" : "nn/obstacles.onnx")), { executionProviders: EP[way], graphOptimizationLevel: "all" });
    const x = () => new Float32Array(3 * W * H), T = []; await run(way, x());     // the first time compiles
    for (let i = 0; i < 3; i++) { const t = performance.now(); await run(way, x()); T.push(performance.now() - t); if (T[i] > 1500) break; }
    took = Math.min(...T); return true;
  } catch (e) { delete ses[way]; return String((e && e.message) || e).slice(0, 200); }
}
async function run(way, x) {
  const t = new rt.Tensor("float32", x, [1, 3, H, W]), r = await ses[way].run({ x: t }), y = await r.y.getData(); t.dispose(); r.y.dispose(); return new Float32Array(y);
}
// The picture turned level, as 3 planes
function level(pic, roll) {
  if (!cv) cv = new OffscreenCanvas(W, H); const c = cv.getContext("2d", { willReadFrequently: true });
  c.setTransform(1, 0, 0, 1, 0, 0); c.fillStyle = "rgb(115,115,115)"; c.fillRect(0, 0, W, H);
  c.translate(W / 2, H / 2); c.rotate(roll); c.drawImage(pic, -W / 2, -H / 2, W, H); pic.close();
  const d = c.getImageData(0, 0, W, H).data, n = W * H, x = new Float32Array(3 * n), k = 1 / (255 * SD), m = MEAN / SD;
  for (let i = 0, j = 0; i < n; i++, j += 4) { x[i] = d[j] * k - m; x[n + i] = d[j + 1] * k - m; x[2 * n + i] = d[j + 2] * k - m; }
  return x;
}
self.onmessage = async (ev) => {
  const q = ev.data;
  try {
    if (q.open) { const no = await possible(q.open, q.soft); if (no) { postMessage({ id: q.id, ok: no }); return; } await load(q.base); const ok = await open(q.open, q.soft); postMessage({ id: q.id, ok, ms: took, threads: rt.env.wasm.numThreads }); return; }
    const t0 = performance.now(), x = level(q.pic, q.roll), t1 = performance.now(), y = await run(q.way, x);
    postMessage({ id: q.id, y, ms: { turn: t1 - t0, net: performance.now() - t1 } }, [y.buffer]);
  } catch (e) { postMessage({ id: q.id, error: String((e && e.message) || e) }); }
};
