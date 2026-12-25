/* Simulator controls, calibration (ground, weight & balance, in flight) and
 * the IMU dead-reckoning experiment. Loaded before app.js; uses its globals
 * inside functions only. */
"use strict";

// =============================================================================
// Stand-in aircraft numbers (from aircraft.js) used by the W&B calculator
// =============================================================================
function modelNumbers() {
  const A = window.AIRCRAFT;
  if (!A) return { S: 0.18, mac: 0.18, clmax: 1.12, npPct: 38, mass: 0.85 };
  const tab = A.aero.CL_alpha_table;
  const clmax = Math.max(...tab.map((r) => r[1]));
  const i0 = tab.findIndex((r) => r[0] >= 0), i1 = tab.findIndex((r) => r[0] >= 0.18);
  const cla = (tab[i1][1] - tab[i0][1]) / (tab[i1][0] - tab[i0][0]);
  const sm = -A.aero.Cm_alpha / cla;               // static margin at the model's CG
  return { S: A.S, mac: A.c, clmax, cla, npPct: 25 + sm * 100, mass: A.mass, name: A.name };
}

// =============================================================================
// Simulator panel (floating)
// =============================================================================
const SIMFIELDS = [
  ["Field", [
    ["obstacles", "Field", "select", ["random", "park", "farm", "suburb", "lake", "hills", "field", "path", "none"],
      ["Random", "Large park", "Farmland", "Edge of a suburb", "Lakeside", "Hill country", "Simple: flat, eight obstacles", "Simple + a tree on the climb-out", "Nothing at all"]],
    ["fieldNew", "New random field", "select", ["session", "flight"], ["when I ask for one", "after every flight (plane carried back)"]],
    ["runwaySurface", "Runway", "select", ["asphalt", "concrete", "short", "long"], ["Asphalt", "Concrete", "Short grass", "Long grass"]],
    ["runwaySize", "Runway size", "select", ["20x3", "25x5", "40x8", "60x10", "190x16"], ["20 × 3 m", "25 × 5 m", "40 × 8 m", "60 × 10 m", "190 × 16 m (airfield)"]],
    ["grass", "Around it", "select", ["short", "long"], ["Short grass", "Long grass"]], ["wet", "Everything wet", "check"],
    ["carryBack", "Before each take-off, tail on the runway's edge", "check"]]],
  ["Weather", [
    ["wind", "Wind (m/s)", "range", 0, 10, 0.5], ["windDir", "Wind from (°)", "range", 0, 359, 5],
    ["turbulence", "Turbulence (0–3)", "range", 0, 3, 1]]],
  ["Airframe", [
    ["tailWheel", "Real plane: tail wheel and retractable mains (off: the stand-in's fixed nose-wheel gear; applies on the runway)", "check"]]],
  ["Sensors fitted", [
    ["fitAirspeed", "Airspeed (differential sensor)", "check"], ["fitPitotBaro", "Pitot barometer", "check"], ["fitImu2", "Backup IMU", "check"], ["fitMags", "Two compasses", "check"], ["fitCurrent", "Current sensor", "check"], ["fitRange", "Rangefinder", "check"], ["rangeType", "Rangefinder type", "select", ["tfluna", "vl53l1x"], ["TF-Luna lidar (8 m)", "VL53L1X ToF (1.3 m in sun)"]], ["fitGps", "GPS (not in v1)", "check"],
    ["fitEsc", "ESC telemetry (RPM)", "check"], ["detector", "Camera picture for the obstacle detector", "check"],
    ["fitPi", "Pi + camera running VIO (camera navigation)", "check"], ["piSlow", "The Pi is this many times slower", "range", 1, 4, 0.5], ["fitDongle", "Ground dongle: radio link tiers, long range, FTM ranging", "check"],
    ["rssiP0", "Dongle signal at 1 m (dBm; −30 ≈ link to 300 m, −40 ≈ 110 m)", "range", -50, -20, 1], ["ftmRange", "FTM works out to (m)", "range", 30, 300, 10],
    ["dongleN", "Dongle really at: m north of take-off (not told to the plane)", "range", -150, 150, 5], ["dongleE", "… m east of take-off", "range", -150, 150, 5],
    ["multipath", "Ground reflections (extra FTM m at low elevation)", "range", 0, 5, 0.5], ["ftmOutliers", "FTM sessions taken off a reflection (%)", "range", 0, 20, 1],
    ["radioBw", "Channel width (radio_bw)", "select", [0, 1, 2], ["20 MHz only", "40 MHz when strong and FTM no worse", "40 MHz when the link allows"]],
    ["ftm40Gain", "FTM noise at 40 MHz (× 20 MHz; >1 = worse)", "range", 0.3, 2.5, 0.1]]],
  ["Failures (inject now)", [
    ["fail.imu", "IMU", "check"], ["fail.baro", "Barometer", "check"], ["fail.range", "Rangefinder", "check"],
    ["fail.airspeed", "Airspeed", "check"], ["fail.gps", "GPS", "check"], ["fail.motor", "Motor", "check"],
    ["fail.link", "Telemetry link (out of range)", "check"],
    ["fail.imuFreeze", "Main IMU freezes (stuck values)", "check"], ["fail.imu2", "Backup IMU", "check"], ["fail.baro2", "Pitot barometer", "check"],
    ["fail.mag1", "Boom compass", "check"], ["fail.mag2", "Backup compass", "check"], ["fail.magNoise", "Magnet near the boom compass", "check"], ["fail.gearStuck", "Retractable gear stuck up (set gear_type 2)", "check"], ["fail.gearJam", "Gear jams retracting", "check"], ["fail.noGearFb", "Gear feedback wire broken", "check"],
    ["fail.vio", "VIO loses tracking (restarts when cleared)", "check"], ["fail.pi", "Pi stops answering", "check"], ["fail.dongle", "Dongle unplugged (radio link lost)", "check"]]],
  ["This plane differs from the model", [
    ["massScale", "Mass ×", "range", 0.6, 1.8, 0.05], ["cgShift", "CG moved aft (cm)", "range", -4, 5, 0.5],
    ["ailEffect", "Aileron effect ×", "range", 0.3, 1.6, 0.05], ["elevEffect", "Elevator effect ×", "range", 0.3, 1.6, 0.05],
    ["rollAsym", "Warped wing (roll moment)", "range", -0.01, 0.01, 0.001]]],
  ["Battery & link", [
    ["batteryMah", "Battery (mAh)", "range", 150, 2200, 50], ["linkDelayMs", "Link delay (ms)", "range", 0, 400, 10], ["lossPct", "Packet loss (%)", "range", 0, 50, 1]]],
];
function simGet(path) { const o = sim.opts; return path.startsWith("fail.") ? o.fail[path.slice(5)] : path === "cgShift" ? o.cgShift * 100 : o[path]; }
function simSet(path, v) {
  if (path.startsWith("fail.")) sim.setOptions({ fail: { [path.slice(5)]: v } });
  else if (path === "cgShift") sim.setOptions({ cgShift: v / 100 });
  else sim.setOptions({ [path]: v });
  if (["obstacles", "fieldNew", "runwaySurface", "runwaySize", "grass", "wet"].includes(path)) fieldStore();
  if (path === "obstacles") fieldChanged();
}
// The field is kept for the next visit, as the pilot left it.
function fieldStore() { const o = sim.opts; store("simfield", { obstacles: o.obstacles, fieldSeed: o.fieldSeed, fieldNew: o.fieldNew, runwaySurface: o.runwaySurface, runwaySize: o.runwaySize, grass: o.grass, wet: o.wet }); }
function fieldInit() {                                     // a new random one each session, unless something else was chosen
  const s = load("simfield", {}); if (!s.obstacles || s.obstacles === "random") { s.obstacles = "random"; s.fieldSeed = 1 + Math.floor(Math.random() * 9999); }
  sim.setOptions(s); fieldStore();
}
function fieldChanged() {                                  // another place: nothing seen before counts
  RWY.ses = null; detections.length = 0; toast("Field: " + sim.field.name);
}
async function fieldNext(seed) {
  sim.newField(seed); fieldStore(); await sim.resetPlane(); mapTrack.length = 0; S.simCrash = null; fieldChanged(); if (!$("#simpanel").classList.contains("hidden")) buildSimPanel();
}
// "after every flight": five seconds after it has landed
const FIELD_T = { flown: false, at: 0 };
function fieldTick() {
  const s = msg("SYS"); if (!s || !sim) return;
  if (s.armed) { FIELD_T.flown = FIELD_T.flown || !!s.airborne; FIELD_T.at = 0; return; }
  if (!FIELD_T.flown || sim.opts.fieldNew !== "flight" || sim.opts.obstacles !== "random") { FIELD_T.flown = FIELD_T.flown && !!s.armed; return; }
  if (!FIELD_T.at) FIELD_T.at = sim.t + 5; else if (sim.t > FIELD_T.at) { FIELD_T.flown = false; FIELD_T.at = 0; fieldNext(); }
}
function buildSimPanel() {
  const el = $("#simpanel");
  if (!sim) { el.innerHTML = ""; return; }
  el.innerHTML = `<h3>Simulator <span class="tag est">real flight code + stand-in plane</span><button class="small" id="sp-close" style="margin-left:6px">✕</button></h3>
    <div class="kv" id="sp-truth" style="margin-bottom:6px"></div>
    <div class="row" style="margin-bottom:6px">
      <button id="sp-reset" title="Plane back on the runway and the flight computer restarted; parameters kept">Reset plane</button>
      <button id="sp-power" title="Like switching the plane off and on: unsaved parameters are lost">Power-cycle</button>
      <span class="muted">Speed</span>
      <div class="seg">${[1, 2, 4].map((s) => `<button data-ts="${s}" class="${sim.opts.timeScale === s ? "on" : ""}">${s}×</button>`).join("")}</div>
    </div>
    <div class="row" style="margin-bottom:6px;gap:6px">
      <span class="muted" style="font-size:12px">${esc(sim.field.name)}</span>
      <button class="small" id="sp-field">New random field</button>
      <label class="muted" style="font-size:12px">or no. <input type="number" id="sp-seed" min="1" max="9999" style="width:70px" value="${sim.opts.obstacles === "random" ? sim.opts.fieldSeed : ""}"></label>
    </div>
    <div class="row" style="margin-bottom:6px;gap:6px">
      <span class="muted" style="font-size:12px">Try:</span>
      <button class="small" data-sc="lowbatt">low battery</button><button class="small" data-sc="motor">motor failure</button>
      <button class="small" data-sc="gusty">gusty day</button><button class="small" data-sc="tailheavy">tail-heavy plane</button>
      <button class="small" data-sc="weird">weak controls + warped wing</button><button class="small" data-sc="tree">tree on the climb-out</button>
      <button class="small" data-sc="normal">back to normal</button>
    </div>
    ${SIMFIELDS.map(([title, fields]) => `<details ${title === "Failures (inject now)" ? "open" : ""}><summary>${title}</summary><div class="simgrid">${fields.map(([k, label, type, lo, hi, st]) =>
      type === "check" ? `<label class="chk"><input type="checkbox" data-sim="${k}"> ${label}</label>`
        : type === "select" ? `<label>${label}<select data-sim="${k}">${lo.map((v, i) => `<option value="${v}">${hi[i]}</option>`).join("")}</select></label>`
        : `<label>${label} <span class="mono" data-simv="${k}"></span><input type="range" data-sim="${k}" min="${lo}" max="${hi}" step="${st}"></label>`).join("")}</div></details>`).join("")}
    <p class="note">Wind, gusts and sensor noise are simulated; the flight software is the real firmware code compiled for the browser. The plane is a stand-in until your XFLR5 model replaces it.</p>`;
  const sync = () => {
    $$("[data-sim]", el).forEach((inp) => {
      const v = simGet(inp.dataset.sim);
      if (inp.type === "checkbox") inp.checked = !!v; else inp.value = v;
      const lab = $(`[data-simv="${inp.dataset.sim}"]`, el); if (lab && inp.type === "range") lab.textContent = (+v).toFixed(inp.step < 0.01 ? 3 : inp.step < 1 ? 2 : 0);
    });
  };
  sync();
  el.oninput = (e) => {
    const inp = e.target.closest("[data-sim]"); if (!inp) return;
    simSet(inp.dataset.sim, inp.type === "checkbox" ? inp.checked : inp.tagName === "SELECT" ? inp.value : +inp.value); sync();
  };
  $("#sp-field").onclick = () => fieldNext(); $("#sp-seed").onchange = (e) => { const n = Math.round(+e.target.value); if (n >= 1 && n <= 9999) fieldNext(n); };
  $("#sp-close").onclick = () => el.classList.add("hidden");
  $("#sp-reset").onclick = async () => {
    await sim.resetPlane(); rwyMoved(); S.simCrash = null; mapTrack.length = 0; detections.length = 0;
    toast("Plane back on the runway, flight computer restarted (your parameters kept). Wait for calibration, then arm.");
  };
  $("#sp-power").onclick = async () => { await sim.powerCycle(); S.simCrash = null; S.params = {}; renderParams(); toast("Flight computer power-cycled: only saved parameters kept"); };
  $$("[data-ts]", el).forEach((b) => (b.onclick = () => { sim.setOptions({ timeScale: +b.dataset.ts }); buildSimPanel(); }));
  $$("[data-sc]", el).forEach((b) => (b.onclick = () => {
    const sc = { lowbatt: { batteryMah: 220 }, motor: { fail: { motor: true } }, gusty: { wind: 6, windDir: 240, turbulence: 2 },
      tailheavy: { cgShift: 0.035 }, weird: { ailEffect: 0.5, elevEffect: 0.6, rollAsym: 0.004 },
      tree: { obstacles: "path", detector: true },
      normal: { wind: 0, turbulence: 0, batteryMah: 1000, cgShift: 0, massScale: 1, ailEffect: 1, elevEffect: 1, rollAsym: 0,
        fail: { imu: false, baro: false, range: false, airspeed: false, gps: false, motor: false, link: false } } }[b.dataset.sc];
    sim.setOptions(sc); if (sc.obstacles) fieldChanged(); sync(); toast("Simulator: " + b.textContent);
  }));
}
function renderSimPanel() {
  const el = $("#simpanel");
  if (!sim || el.classList.contains("hidden")) return;
  const t = sim.truth();
  setText("sp-truth", kv([["sim time", t.t.toFixed(1) + " s"], ["true airspeed", t.V.toFixed(1) + " m/s"], ["true height", t.agl.toFixed(1) + " m"],
    ["angle of attack", t.alpha.toFixed(1) + "°"], ["thrust", `${t.thrust.toFixed(2)} N (${(t.thrust / 9.81 * 1000).toFixed(0)} gram-force)`], ["current", t.current.toFixed(1) + " A"],
    ["load factor", `${t.load.toFixed(2)} × gravity`], ["state", t.crashed ? `<span class="crit">CRASHED</span>` : t.onGround ? "on the ground" : "flying"]]));
}

// =============================================================================
// Calibration tab
// =============================================================================
const CAL_ITEMS = [["trim", 1, "Trims (aileron, elevator)", "moves the steady effort the autopilot needs into the trims"],
  ["thr", 2, "Cruise throttle", "finds the power for level flight at the cruise attitude (skipped with a pitot)"],
  ["roll", 4, "Roll gains", "small aileron doublets measure roll response, then scale the roll gains"],
  ["pitch", 8, "Pitch gains", "small elevator doublets measure pitch response, then scale the pitch gains"],
  ["speed", 16, "Best cruise speed", "flies level at several airspeeds and measures the power at each. With an airspeed sensor it sets the most efficient one; without, it teaches the plane its best range speed (Navigation tab), which also needs the camera"]];

function buildCalibration() {
  const el = $("#cal-body"); if (!el) return;
  const mn = modelNumbers();
  const wb = load("wb", { mass: 950, cg: 0, mac: Math.round(mn.mac * 1000), area: +(mn.S * 100).toFixed(1) });
  el.innerHTML = `
  <div class="card span-all"><h3>Why calibrate</h3><p class="note">The exact weight, balance point and control response of the real plane are not known until it is built.
  These tools measure them: on the bench, with the weight & balance calculator, and automatically in flight. Pick what you want; results go into the flight controller's parameters, and <b>Save to flash</b> keeps them.</p></div>

  <div class="card"><h3>1 · On the ground</h3>
    <label class="chk"><input type="checkbox" id="g-level" checked> <b>Level & gyro</b> — keep the plane still and level for 3 s</label>
    <label class="chk"><input type="checkbox" id="g-aszero"> <b>Airspeed zero</b> — cover the pitot from wind, motor off</label>
    <div class="row" style="margin:6px 0"><button class="primary" id="g-run">Run selected</button><span class="muted" id="g-msg"></span></div>
    <hr>
    <b>Battery voltage</b> <span class="muted">— measure the pack with a multimeter</span>
    <div class="row" style="margin:6px 0">Multimeter <input type="number" step="0.01" id="g-vmeas" placeholder="12.45"> V · reported <span class="mono" id="g-vrep">—</span>
      <button id="g-vcal">Calibrate</button></div>
    <hr>
    <b>Servo directions</b> <span class="muted">— each surface moves for 1.5 s; tell it what you saw</span>
    <div class="row" style="margin:6px 0"><button id="g-servo">Start servo test</button></div>
    <div id="g-servo-steps"></div>
    <hr>
    <b>Servo centres</b> <span class="muted">— nudge until each surface is exactly neutral</span>
    <div id="g-trims"></div>
  </div>

  <div class="card"><h3>2 · Weight & balance</h3>
    <p class="note">Weigh the finished plane <b>with the battery</b>, and balance it on two fingertips under the wings: measure where it balances from the wing's leading edge at the root.</p>
    <div class="field"><label>Total mass (g)</label><input type="number" id="wb-mass" value="${wb.mass}"></div>
    <div class="field"><label>Balance point from leading edge (mm)</label><input type="number" id="wb-cg" value="${wb.cg || ""}" placeholder="e.g. 50"></div>
    <div class="field"><label>Wing mean chord (mm)</label><input type="number" id="wb-mac" value="${wb.mac}"></div>
    <div class="field"><label>Wing area (dm²)</label><input type="number" step="0.1" id="wb-area" value="${wb.area}"></div>
    <div id="wb-out"></div>
    <div class="row" style="margin-top:6px"><button id="wb-warn">Use stall speed for warnings</button><button id="wb-fc">Send speeds to flight controller</button><button id="wb-sim" class="${S.demo ? "" : "hidden"}">Apply to simulator</button></div>
    <p class="note">Neutral point ${mn.npPct.toFixed(0)} % of chord and max lift coefficient ${mn.clmax.toFixed(2)} come from the <b>stand-in model</b> (${esc(mn.name || "")}); they update when your XFLR5 model replaces it.</p>
  </div>

  <div class="card span-all"><h3>3 · In flight (automatic)</h3>
    <p class="note">Mission 5 takes off, flies a racetrack at the cruise altitude and learns what you select in the straight legs, then lands. Tests only run above 5 m, in steady flight, and stop if the attitude goes past 25° bank / 20° pitch. Fly the normal circuit (mission 3) successfully first.</p>
    <div class="row">${CAL_ITEMS.map(([k, bit, label, hint]) => `<label class="chk" title="${hint}"><input type="checkbox" data-calbit="${bit}" checked> ${label}</label>`).join("")}</div>
    <div class="row" style="margin:6px 0"><span>Best cruise speed for</span>
      <select id="c-obj"><option value="0">range: the most distance per charge</option><option value="1">endurance: the longest time in the air</option></select>
      <span class="muted">The plane flies level at several airspeeds and measures the power at each. Without an airspeed sensor it first has to learn its own speed (about a minute): give it a flight of its own, or raise max_flight_s to 360 to do all items in one.</span></div>
    <div class="row" style="margin:8px 0"><button class="primary" id="c-prep">Prepare calibration flight</button><span class="muted">then <b>Hold to ARM</b></span>
      <button id="c-save">Save results to flash</button><button id="c-discard">Discard (restart the flight controller)</button></div>
    <div id="c-prog"></div>
  </div>`;
  $("#g-run").onclick = () => {
    const steps = [];
    if ($("#g-level").checked) steps.push("calib");
    if ($("#g-aszero").checked) steps.push("aszero");
    steps.forEach((c, i) => setTimeout(() => sendCmd(c), i * 400));
    $("#g-msg").textContent = steps.length ? "running: " + steps.join(", ") : "nothing selected";
  };
  $("#g-vcal").onclick = async () => {
    const meas = +$("#g-vmeas").value, sys = msg("SYS");
    if (!(meas > 2) || !sys) { toast("Enter the multimeter reading (and connect)"); return; }
    sendCmd("get batt_scale");
    await new Promise((r) => setTimeout(r, 700));
    const old = S.params.batt_scale ? S.params.batt_scale.value : 1;
    const nw = Math.max(0.5, Math.min(2, old * meas / sys.batt_v));
    sendCmd("set batt_scale " + nw.toFixed(4));
    toast(`Battery scale ${old.toFixed(4)} → ${nw.toFixed(4)}. Press Save to flash to keep it.`);
  };
  $("#g-servo").onclick = () => { sendCmd("servotest"); servoWizard(); };
  ["wb-mass", "wb-cg", "wb-mac", "wb-area"].forEach((id) => ($("#" + id).oninput = renderWB));
  $("#wb-warn").onclick = () => {
    const r = renderWB(); if (!r) return;
    S.settings.stall_speed = +r.vs.toFixed(1); store("settings", S.settings); wsSend({ type: "settings", values: {} });
    toast(`Stall warning now based on ${r.vs.toFixed(1)} m/s`);
  };
  $("#wb-fc").onclick = () => {
    const r = renderWB(); if (!r) return;
    sendCmd(`set rotate_speed_mps ${(1.2 * r.vs).toFixed(1)}`);
    setTimeout(() => sendCmd(`set cruise_speed_mps ${(1.5 * r.vs).toFixed(1)}`), 400);
    toast("Rotate and cruise speeds sent (used when a pitot is fitted). Save to flash to keep.");
  };
  $("#wb-sim").onclick = () => {
    const r = renderWB(); if (!r || !sim) return;
    sim.setOptions({ massScale: r.massKg / mn.mass, cgShift: r.cgPct != null ? (r.cgPct - 25) / 100 * r.macM : 0 });
    toast("Simulator plane now has this mass and balance point");
  };
  $("#c-prep").onclick = () => {
    const mask = $$("[data-calbit]").filter((c) => c.checked).reduce((s, c) => s + +c.dataset.calbit, 0);
    if (!mask) { toast("Select at least one item"); return; }
    sendCmd("set cal_mask " + mask);
    setTimeout(() => sendCmd("set cruise_obj " + $("#c-obj").value), 300);
    setTimeout(() => sendCmd("mission 5"), 600);
    toast("Ready: mission 5 (calibrate in flight). Hold to ARM when the runway is clear.");
  };
  $("#c-save").onclick = () => sendCmd("save");
  $("#c-discard").onclick = async () => {
    if (S.demo && sim) { await sim.powerCycle(); toast("Simulated flight computer restarted"); }
    else toast("Power-cycle the plane: unsaved results are discarded");
  };
  renderTrims(); renderWB();
}

function renderWB() {
  const out = $("#wb-out"); if (!out) return null;
  const mn = modelNumbers();
  const massG = +$("#wb-mass").value, cgMm = +$("#wb-cg").value, macMm = +$("#wb-mac").value, area = +$("#wb-area").value;
  store("wb", { mass: massG, cg: cgMm, mac: macMm, area });
  if (!(massG > 0 && area > 0)) { out.innerHTML = ""; return null; }
  const massKg = massG / 1000, S_ = area / 100, rho = 1.225;
  const vs = Math.sqrt(2 * massKg * 9.81 / (rho * S_ * mn.clmax));
  const loading = massG / area;
  let cgPct = null, sm = null, verdict = "", cls = "";
  if (cgMm > 0 && macMm > 0) {
    cgPct = cgMm / macMm * 100; sm = mn.npPct - cgPct;
    if (sm < 0) { verdict = "UNSTABLE — tail heavy. Do not fly: add nose weight or move the battery forward."; cls = "crit"; }
    else if (sm < 5) { verdict = "Marginal — slightly tail heavy. Move the balance point forward a little."; cls = "warn"; }
    else if (sm <= 15) { verdict = "Good — stable with normal elevator authority."; cls = "ok"; }
    else if (sm <= 25) { verdict = "Nose heavy — very stable but needs more up-elevator, flare may be weak."; cls = "warn"; }
    else { verdict = "Very nose heavy — may not be able to flare or rotate. Move weight back."; cls = "crit"; }
  }
  const best = [mn.npPct - 15, mn.npPct - 5].map((p) => (p / 100 * macMm).toFixed(0));
  out.innerHTML = `<div class="kv" style="margin-top:6px">
    <span class="k">Balance point</span><span class="v">${cgPct == null ? "—" : cgPct.toFixed(0) + " % of chord"}</span>
    <span class="k">Recommended</span><span class="v">${best[0]}–${best[1]} mm from the leading edge</span>
    <span class="k">Static margin</span><span class="v ${cls}">${sm == null ? "—" : sm.toFixed(0) + " %"}</span>
    <span class="k">Wing loading</span><span class="v">${loading.toFixed(0)} g/dm²</span>
    <span class="k">Stall speed (wings level)</span><span class="v">${vs.toFixed(1)} m/s (${(vs * 3.6).toFixed(0)} km/h)</span>
    <span class="k">Stall speed at 30° / 45° bank</span><span class="v">${(vs / Math.sqrt(Math.cos(Math.PI / 6))).toFixed(1)} / ${(vs / Math.sqrt(Math.cos(Math.PI / 4))).toFixed(1)} m/s</span>
    <span class="k">Rotate / approach / cruise ≥</span><span class="v">${(1.2 * vs).toFixed(1)} / ${(1.3 * vs).toFixed(1)} / ${(1.5 * vs).toFixed(1)} m/s</span>
  </div>${verdict ? `<p class="${cls}" style="margin:8px 0 0;font-weight:700">${verdict}</p>` : `<p class="note">Enter the balance point to check stability.</p>`}`;
  return { vs, massKg, cgPct, macM: macMm / 1000 };
}

function renderTrims() {
  const el = $("#g-trims"); if (!el) return;
  const items = [["srv_trim_ail_l_us", "Left aileron"], ["srv_trim_ail_r_us", "Right aileron"], ["srv_trim_elev_us", "Elevator"], ["srv_trim_rud_us", "Rudder"]];
  el.innerHTML = items.map(([k, l]) => `<div class="row" style="margin:3px 0"><span style="width:110px">${l}</span>
    <button class="small" data-trim="${k}" data-d="-5">−5 µs</button><span class="mono" style="width:60px;text-align:center">${S.params[k] ? S.params[k].value.toFixed(0) : "1500?"}</span>
    <button class="small" data-trim="${k}" data-d="5">+5 µs</button></div>`).join("") + `<p class="note">Read the parameters first (Developer → Parameters → Read all) so the current values are shown.</p>`;
  el.onclick = (e) => {
    const b = e.target.closest("[data-trim]"); if (!b) return;
    const k = b.dataset.trim, cur = S.params[k] ? S.params[k].value : 1500, v = Math.max(1200, Math.min(1800, cur + +b.dataset.d));
    sendCmd(`set ${k} ${v}`); S.params[k] = { value: v, desc: S.params[k] ? S.params[k].desc : "" }; renderTrims();
  };
}

function servoWizard() {
  const el = $("#g-servo-steps");
  const steps = [["Roll right", "LEFT aileron trailing edge DOWN, RIGHT aileron UP", ["srv_rev_ail_l", "srv_rev_ail_r"]],
    ["Nose up", "ELEVATOR trailing edge UP", ["srv_rev_elev"]], ["Nose right", "RUDDER trailing edge to the RIGHT", ["srv_rev_rud"]]];
  if (S.demo) { el.innerHTML = `<p class="note">In the simulator the servos are always right; on the real plane you answer each step below.</p>`; }
  el.innerHTML += steps.map(([what, expect, params], i) => `<div class="row" style="margin:4px 0"><b style="width:90px">${i + 1}. ${what}</b><span style="flex:1">${expect}?</span>
    <button class="small" data-sv-ok="${i}">Yes</button>${params.map((p) => `<button class="small warnbtn" data-sv-rev="${p}">${p.replace("srv_rev_", "reverse ").replace("_", " ")}</button>`).join("")}</div>`).join("");
  el.onclick = (e) => {
    const r = e.target.closest("[data-sv-rev]");
    if (r) {
      const p = r.dataset.svRev, cur = S.params[p] ? S.params[p].value : 0;
      sendCmd(`set ${p} ${cur > 0.5 ? 0 : 1}`); r.disabled = true; toast(`${p} toggled — run the test again, then Save to flash`);
    }
    const ok = e.target.closest("[data-sv-ok]"); if (ok) ok.textContent = "✓";
  };
}

function renderCalibration() {
  const c = msg("CAL"), el = $("#c-prog"); if (!el) return;
  const sys = msg("SYS");
  const sb = $("#g-vrep"); if (sb) sb.textContent = sys ? sys.batt_v.toFixed(2) + " V" : "—";
  if (!c) { el.innerHTML = `<p class="muted">No calibration data yet.</p>`; return; }
  const bar = (p, on) => `<div class="bar" style="width:160px;display:inline-block;vertical-align:middle;opacity:${on ? 1 : 0.35}"><div style="width:${p}%;background:var(--${p >= 100 ? "ok" : "accent"})"></div></div>`;
  const prog = [c.p_trim, c.p_thr, c.p_roll, c.p_pitch, c.p_speed || 0];
  const spd = msg("SPD");
  const res = [`aileron ${(c.trim_roll * 100).toFixed(1)} %, elevator ${(c.trim_pitch * 100).toFixed(1)} %`, `${(c.thr_cruise * 100).toFixed(0)} %`,
    c.roll_eff ? `${c.roll_eff.toFixed(2)} rad/s per unit → gains ×${c.roll_ratio.toFixed(2)}` : "—",
    c.pitch_eff ? `${c.pitch_eff.toFixed(2)} rad/s per unit → gains ×${c.pitch_ratio.toFixed(2)}` : "—",
    c.speed_best ? `${c.speed_best.toFixed(1)} m/s (${spd && spd.objective ? "endurance" : "range"})` : "skipped: airspeed not known well enough, or no time left"];
  el.innerHTML = `<table class="t"><tr><th>Item</th><th>Progress</th><th>Result</th></tr>${CAL_ITEMS.map(([k, bit, label], i) => {
    const on = c.mask & bit, done = c.done & bit;
    return `<tr><td>${label}</td><td>${on ? bar(prog[i], on) + ` <span class="mono">${prog[i]}%</span>` : '<span class="muted">not selected</span>'}</td><td class="${done ? "ok" : "muted"}">${done ? res[i] : on ? "learning…" : ""}</td></tr>`;
  }).join("")}</table>
  <p class="note">${sys && sys.phase === "TUNE" ? `Flying the racetrack${c.test ? ` — ${c.test === 1 ? "roll" : "pitch"} doublet now` : ""}.` : c.mask && (c.done & c.mask) === c.mask ? "<b>All selected items finished.</b> Save to flash to keep them." : ""}
  Gain ×1.00 means the plane responds like the model the gains were tuned on; ×2 means it is half as responsive, so the gains were doubled.</p>
  ${spd && spd.n ? `<h3 style="margin-top:10px">Cruise-speed sweep</h3><div class="chart" style="position:relative;height:190px" id="c-spd"><canvas class="fill"></canvas></div>
  <p class="note">Power drawn ${spd.power_measured ? "from the current sensor (W)" : "estimated from throttle (relative units, no current sensor)"} at each airspeed. The plane picks the speed with the least power per metre (range) or the least power (endurance). With an airspeed sensor this becomes the cruise speed (now <b>${spd.cruise_speed.toFixed(1)} m/s</b>, never below 1.2 × the rotate speed); without one see Best range speed on the Navigation tab.</p>` : ""}`;
  if (spd && spd.n) drawSpeedSweep(spd);
}

function drawSpeedSweep(spd) {
  const c = setupCanvas($("#c-spd canvas")); if (!c) return;
  const { ctx, w, h } = c; ctx.clearRect(0, 0, w, h);
  const pts = [1, 2, 3, 4, 5].slice(0, spd.n).map((i) => [spd["v" + i], spd["p" + i]]).filter((p) => p[0] > 0);
  if (!pts.length) return;
  const vs = pts.map((p) => p[0]), ps = pts.map((p) => p[1]);
  const v0 = Math.floor(Math.min(...vs, spd.cruise_speed) - 1), v1 = Math.ceil(Math.max(...vs, spd.cruise_speed) + 1);
  const p1 = Math.max(...ps) * 1.15;
  const L = 46, B = 24, X = (v) => L + (v - v0) / (v1 - v0) * (w - L - 12), Y = (p) => h - B - p / p1 * (h - B - 18);
  ctx.strokeStyle = cssVar("--line"); ctx.fillStyle = cssVar("--muted"); ctx.font = "11px " + cssVar("--mono");
  ctx.textAlign = "left"; ctx.fillText(spd.power_measured ? "W" : "rel.", 4, 11);
  for (let i = 0; i <= 4; i++) { const p = p1 * i / 4; ctx.beginPath(); ctx.moveTo(L, Y(p)); ctx.lineTo(w - 12, Y(p)); ctx.stroke(); ctx.textAlign = "right"; ctx.fillText(p.toFixed(0), L - 4, Y(p) + 4); }
  ctx.textAlign = "center"; for (let v = v0; v <= v1; v += Math.max(1, Math.round((v1 - v0) / 6))) ctx.fillText(v + " m/s", X(v), h - 6);
  ctx.strokeStyle = COLORS.c; ctx.lineWidth = 2; ctx.beginPath();
  pts.forEach((p, i) => (i ? ctx.lineTo(X(p[0]), Y(p[1])) : ctx.moveTo(X(p[0]), Y(p[1])))); ctx.stroke();
  ctx.fillStyle = COLORS.c; pts.forEach((p) => { ctx.beginPath(); ctx.arc(X(p[0]), Y(p[1]), 3.5, 0, 7); ctx.fill(); });
  ctx.strokeStyle = COLORS.b; ctx.setLineDash([4, 3]); ctx.beginPath(); ctx.moveTo(X(spd.cruise_speed), 14); ctx.lineTo(X(spd.cruise_speed), h - B); ctx.stroke(); ctx.setLineDash([]);
  ctx.fillStyle = COLORS.b; ctx.textAlign = "left"; ctx.fillText("cruise " + spd.cruise_speed.toFixed(1), X(spd.cruise_speed) + 4, 24);
}

// =============================================================================
// Dead reckoning (simulator only): the plane's own navigation, with and
// without a pitot or camera navigation, beside four simpler methods
// =============================================================================
const DR_EST = [   // key, name, colour, the plane's own navigation?
  ["now", "Current system (no pitot)", "#2fa866", true],
  ["now_pitot", "Current system + pitot", "#1fa9c9", true],
  ["now_novio", "Current system, camera navigation lost", "#e5484d", true],
  ["imu", "IMU only (6-DOF)", "#e8833a"],
  ["imu_mag", "IMU + magnetometer (9-DOF AHRS)", "#c45ab3"],
  ["air_mag", "Airspeed + magnetometer heading", "#3a8fe8"],
  ["air_wifi", "Airspeed + heading + dongle signal strength", "#c9a227"],
];
const DR_INPUTS = [
  ["Main IMU (gyro, accelerometer)", "attitude and heading"],
  ["Boom compass", "stops the heading drifting (once calibrated)"],
  ["Backup IMU and compass", "take over if the main IMU or boom compass fails"],
  ["Camera navigation (VIO on the Pi)", "ground speed and direction; from them airspeed and wind"],
  ["FTM ranging to the dongle", "distance: finds the dongle, then stops the position drifting"],
  ["Dongle signal strength", "rough distance, when there is no recent FTM range"],
  ["Barometer", "height and climb rate; corrects the camera's scale"],
  ["Throttle + thrust–drag model", "airspeed without a pitot; drag is learned in steady level flight. Thrust and drag start from estimates until the XFLR5 data is in"],
  ["Pitot (only in the + pitot line)", "measured airspeed; corrects the model, does not replace it"],
];
function buildDeadReckoning() {
  const el = $("#dr-body"); if (!el) return;
  el.innerHTML = `
  <div class="card span-all"><h3>Position without GPS</h3>
  <p class="note"><b>Solid lines: the plane's real navigation.</b> Three copies of the flight software's own filter get the same simulated measurements as the plane: as it is now, with a pitot added, and with the camera navigation lost from the moment the comparison starts.
  <b>Dashed lines: simpler methods, for comparison.</b>
  <b>IMU only</b> integrates acceleration twice, so errors grow with time².
  <b>+ magnetometer</b> keeps the attitude right, but accelerometer bias still integrates twice.
  <b>Airspeed + heading</b> needs a pitot; its error grows with the wind, which it cannot see.
  <b>+ dongle signal strength</b> also estimates the wind and where the dongle is.</p>
  <div class="row"><button class="primary" id="dr-real">Start with realistic sensors</button><button id="dr-perfect">Start with perfect sensors</button><button id="dr-stop">Stop</button>
  <span class="muted">Pressed on the ground, it waits for take-off. Try Wind in the simulator panel: that is where the methods differ. Perfect sensors apply to the dashed lines only.</span></div><p id="dr-status" style="margin:8px 0 0"></p></div>
  <div class="card"><h3>Horizontal position error (log scale)</h3><div class="chart tall" id="dr-chart" style="position:relative"><canvas class="fill"></canvas></div><div class="legend" id="dr-legend"></div></div>
  <div class="card"><h3>Tracks (true track: the thick plain line)</h3><div class="chart tall" id="dr-map" style="position:relative"><canvas class="fill"></canvas></div></div>
  <div class="card span-all"><table class="t" id="dr-table"></table>
  <p class="note">"Camera navigation lost" starts from a good position, so watch how it grows.</p></div>
  <div class="card span-all"><h3>What the current system uses</h3><table class="t">${DR_INPUTS.map(([a, b]) => `<tr><td>${a}</td><td class="muted">${b}</td></tr>`).join("")}</table>
  <p class="note">Wi-Fi signal strength is a poor ruler: walls, trees, the plane's own attitude and antenna pattern move it by ±5 dB or more, which is ±40 % in distance. It cannot give a precise position, but it stops the drift. The ground-station link's own signal strength comes free with every packet. Other Wi-Fi networks are not used: with their positions learned in flight they did not improve the plane's navigation in simulation, and listening on their channels cost FTM ranges and link time.</p></div>`;
  $("#dr-legend").innerHTML = DR_EST.map(([, n, c, cur]) => `<span><i style="background:${c}"></i>${cur ? `<b>${n}</b>` : n}</span>`).join("");
  $("#dr-real").onclick = () => sim && sim.startDeadReckoning(false);
  $("#dr-perfect").onclick = () => sim && sim.startDeadReckoning(true);
  $("#dr-stop").onclick = () => { if (sim) sim.stopDeadReckoning(); };
}
function renderDeadReckoning() {
  const tb = $("#dr-table"); if (!tb) return;
  if (!S.demo || !sim) { tb.innerHTML = `<tr><td class="muted">The experiment needs the simulator (it compares against the true position, which the real plane cannot know). Open Connection… → Simulator.</td></tr>`; return; }
  const d = sim.dr, h = d ? d.hist : [], state = sim.drState();
  const noNav = d ? h.length > 5 && !h.some((x) => x.now) : state === "waiting" && !sim.opts.fitPi;
  setText("dr-status", { off: "", waiting: "<b>Waiting for take-off.</b> Choose a mission and arm: all lines start together at lift-off.",
    running: "Running.", ended: "Landed: the lines show the finished flight. Press Start again for the next one." }[state] +
    (noNav ? ` <b>The solid lines are missing because the plane's navigation is off${sim.opts.fitPi ? " (parameter vio_enable is 0)" : ": the Pi is switched off in the Simulator panel"}.</b>` : ""));
  const fmt = (e) => (e < 10 ? e.toFixed(1) : e < 10000 ? e.toFixed(0) : (e / 1000).toFixed(0) + "k");
  const c1 = setupCanvas($("#dr-chart canvas"));
  if (c1) {
    const { ctx, w, h: hh } = c1; ctx.clearRect(0, 0, w, hh);
    const tmax = Math.max(10, h.length ? h[h.length - 1].t : 10);
    const emax = Math.max(10, ...h.flatMap((x) => DR_EST.map(([k]) => (x[k] ? x[k].err : 0))));
    const lmin = 0, lmax = Math.ceil(Math.log10(emax));
    const L = 50, B = 20, X = (t) => L + t / tmax * (w - L - 10), Y = (e) => hh - B - (Math.log10(Math.max(1, e)) - lmin) / (lmax - lmin) * (hh - B - 18);
    ctx.strokeStyle = cssVar("--line"); ctx.fillStyle = cssVar("--muted"); ctx.font = "11px " + cssVar("--mono");
    ctx.textAlign = "left"; ctx.fillText("m", 4, 11);
    for (let l = lmin; l <= lmax; l++) { const e = 10 ** l; ctx.beginPath(); ctx.moveTo(L, Y(e)); ctx.lineTo(w - 10, Y(e)); ctx.stroke(); ctx.textAlign = "right"; ctx.fillText(fmt(e), L - 4, Y(e) + 4); }
    for (let i = 0; i <= 4; i++) { ctx.textAlign = i === 4 ? "right" : "center"; ctx.fillText((tmax * i / 4).toFixed(0) + " s", X(tmax * i / 4), hh - 4); }
    for (const [k, , col, cur] of DR_EST.slice().reverse()) {
      ctx.strokeStyle = col; ctx.lineWidth = cur ? 2.5 : 1.5; ctx.setLineDash(cur ? [] : [5, 4]); ctx.beginPath();
      let pen = false; h.forEach((x) => { if (!x[k]) { pen = false; return; } pen ? ctx.lineTo(X(x.t), Y(x[k].err)) : ctx.moveTo(X(x.t), Y(x[k].err)); pen = true; });
      ctx.stroke(); ctx.setLineDash([]);
    }
    if (!h.length) { ctx.fillStyle = cssVar("--muted"); ctx.fillText(state === "waiting" ? "waiting for take-off" : "not running", w / 2, hh / 2); }
  }
  const c2 = setupCanvas($("#dr-map canvas"));
  if (c2) {
    const { ctx, w, h: hh } = c2; ctx.clearRect(0, 0, w, hh);
    if (h.length) {
      // frame the true track and the better estimators (the IMU-only one flies off to kilometres)
      const pts = h.flatMap((x) => [x.truth, x.air_mag.p, x.air_wifi.p, ...[x.now, x.now_pitot, x.now_novio].filter(Boolean).map((q) => q.p)]);
      const cn = pts.reduce((s, p) => s + p[0], 0) / pts.length, ce = pts.reduce((s, p) => s + p[1], 0) / pts.length;
      let r = 60; pts.forEach((p) => { r = Math.max(r, Math.abs(p[0] - cn) * 1.1, Math.abs(p[1] - ce) * 1.1); });
      const sc = Math.min(w, hh) / 2 / r, X = (e) => w / 2 + (e - ce) * sc, Y = (n) => hh / 2 - (n - cn) * sc;
      ctx.save(); ctx.beginPath(); ctx.rect(0, 0, w, hh); ctx.clip();
      if (sim && sim.opts.fitDongle) { const [gn, ge] = d.env.dongle; ctx.fillStyle = "#c9a227"; ctx.fillRect(X(ge) - 4, Y(gn) - 4, 8, 8); ctx.fillStyle = cssVar("--muted"); ctx.font = "10px " + cssVar("--mono"); ctx.fillText("dongle", X(ge) + 6, Y(gn) + 3); }
      const line = (get, col, wd, dash) => {
        ctx.strokeStyle = col; ctx.lineWidth = wd; ctx.setLineDash(dash ? [5, 4] : []); ctx.beginPath();
        let pen = false; h.forEach((x) => { const p = get(x); if (!p) { pen = false; return; } pen ? ctx.lineTo(X(p[1]), Y(p[0])) : ctx.moveTo(X(p[1]), Y(p[0])); pen = true; });
        ctx.stroke(); ctx.setLineDash([]);
      };
      for (const [k, , col, cur] of DR_EST.slice().reverse()) line((x) => x[k] && x[k].p, col, cur ? 2 : 1.2, !cur);
      line((x) => x.truth, cssVar("--text"), 2.5);
      ctx.restore();
      ctx.fillStyle = cssVar("--muted"); ctx.font = "11px " + cssVar("--mono"); ctx.textAlign = "left"; ctx.fillText(`view ±${r.toFixed(0)} m, north up`, 8, 14);
    }
  }
  const at = (k, s) => { const x = h.find((y) => y.t >= s); return x && x[k] ? fmt(x[k].err) + " m" : "—"; };
  const last = h[h.length - 1];
  tb.innerHTML = `<tr><th>Method</th><th class="num">10 s</th><th class="num">30 s</th><th class="num">60 s</th><th class="num">120 s</th><th class="num">300 s</th><th class="num">now</th></tr>` +
    DR_EST.map(([k, n, c, cur]) => `<tr><td><i class="swatch" style="background:${c}"></i>${cur ? `<b>${n}</b>` : n}</td>${[10, 30, 60, 120, 300].map((s) => `<td class="num">${at(k, s)}</td>`).join("")}<td class="num">${last && last[k] ? fmt(last[k].err) + " m" : "—"}</td></tr>`).join("") +
    `<tr><td class="muted" colspan="7">${d ? (d.perfect ? "Perfect sensors. " : "Realistic sensors. ") : ""}${last ? `Heading error (magnetometer filter) ${last.headingErr.toFixed(1)}°, wind estimated by the signal-strength filter ${last.windEst.toFixed(1)} m/s.` : ""}</td></tr>`;
}
