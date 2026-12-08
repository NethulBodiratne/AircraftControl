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
  ["Weather", [
    ["wind", "Wind (m/s)", "range", 0, 10, 0.5], ["windDir", "Wind from (°)", "range", 0, 359, 5],
    ["turbulence", "Turbulence (0–3)", "range", 0, 3, 1]]],
  ["Sensors fitted", [
    ["fitAirspeed", "Airspeed (pitot)", "check"], ["fitRange", "Rangefinder", "check"], ["fitGps", "GPS (not in v1)", "check"],
    ["fitEsc", "ESC telemetry (RPM)", "check"], ["detector", "Camera + obstacle detector", "check"]]],
  ["Failures (inject now)", [
    ["fail.imu", "IMU", "check"], ["fail.baro", "Barometer", "check"], ["fail.range", "Rangefinder", "check"],
    ["fail.airspeed", "Airspeed", "check"], ["fail.gps", "GPS", "check"], ["fail.motor", "Motor", "check"],
    ["fail.link", "Telemetry link (out of range)", "check"]]],
  ["This plane differs from the model", [
    ["massScale", "Mass ×", "range", 0.6, 1.8, 0.05], ["cgShift", "CG moved aft (cm)", "range", -4, 5, 0.5],
    ["ailEffect", "Aileron effect ×", "range", 0.3, 1.6, 0.05], ["elevEffect", "Elevator effect ×", "range", 0.3, 1.6, 0.05],
    ["rollAsym", "Warped wing (roll moment)", "range", -0.01, 0.01, 0.001]]],
  ["Battery & link", [
    ["batteryMah", "Battery (mAh)", "range", 150, 2200, 50], ["linkDelayMs", "Link delay (ms)", "range", 0, 400, 10]]],
];
function simGet(path) { const o = sim.opts; return path.startsWith("fail.") ? o.fail[path.slice(5)] : path === "cgShift" ? o.cgShift * 100 : o[path]; }
function simSet(path, v) {
  if (path.startsWith("fail.")) sim.setOptions({ fail: { [path.slice(5)]: v } });
  else if (path === "cgShift") sim.setOptions({ cgShift: v / 100 });
  else sim.setOptions({ [path]: v });
}
function buildSimPanel() {
  const el = $("#simpanel");
  if (!sim) { el.innerHTML = ""; return; }
  el.innerHTML = `<h3>Simulator <span class="tag est">real flight code + stand-in plane</span><button class="small" id="sp-close" style="margin-left:6px">✕</button></h3>
    <div class="kv" id="sp-truth" style="margin-bottom:6px"></div>
    <div class="row" style="margin-bottom:6px">
      <button id="sp-reset" title="Put the plane back on the runway (only while disarmed)">Reset plane</button>
      <button id="sp-power" title="Restart the flight computer: unsaved parameters are lost">Power-cycle FC</button>
      <span class="muted">Speed</span>
      <div class="seg">${[1, 2, 4].map((s) => `<button data-ts="${s}" class="${sim.opts.timeScale === s ? "on" : ""}">${s}×</button>`).join("")}</div>
    </div>
    <div class="row" style="margin-bottom:6px;gap:6px">
      <span class="muted" style="font-size:12px">Try:</span>
      <button class="small" data-sc="lowbatt">low battery</button><button class="small" data-sc="motor">motor failure</button>
      <button class="small" data-sc="gusty">gusty day</button><button class="small" data-sc="tailheavy">tail-heavy plane</button>
      <button class="small" data-sc="weird">weak controls + warped wing</button><button class="small" data-sc="normal">back to normal</button>
    </div>
    ${SIMFIELDS.map(([title, fields]) => `<details ${title === "Failures (inject now)" ? "open" : ""}><summary>${title}</summary><div class="simgrid">${fields.map(([k, label, type, lo, hi, st]) =>
      type === "check" ? `<label class="chk"><input type="checkbox" data-sim="${k}"> ${label}</label>`
        : `<label>${label} <span class="mono" data-simv="${k}"></span><input type="range" data-sim="${k}" min="${lo}" max="${hi}" step="${st}"></label>`).join("")}</div></details>`).join("")}
    <p class="note">Wind, gusts and sensor noise are simulated; the flight software is the real firmware code compiled for the browser. The plane is a stand-in until your XFLR5 model replaces it.</p>`;
  const sync = () => {
    $$("[data-sim]", el).forEach((inp) => {
      const v = simGet(inp.dataset.sim);
      if (inp.type === "checkbox") inp.checked = !!v; else inp.value = v;
      const lab = $(`[data-simv="${inp.dataset.sim}"]`, el); if (lab) lab.textContent = (+v).toFixed(inp.step < 0.01 ? 3 : inp.step < 1 ? 2 : 0);
    });
  };
  sync();
  el.oninput = (e) => {
    const inp = e.target.closest("[data-sim]"); if (!inp) return;
    simSet(inp.dataset.sim, inp.type === "checkbox" ? inp.checked : +inp.value); sync();
  };
  $("#sp-close").onclick = () => el.classList.add("hidden");
  $("#sp-reset").onclick = () => {
    if (msg("SYS") && msg("SYS").armed && !S.simCrash) { toast("Disarm first (or wait for the landing)"); return; }
    sim.resetAircraft(); S.simCrash = null; mapTrack.length = 0; toast("Plane back on the runway");
  };
  $("#sp-power").onclick = async () => { await sim.powerCycle(); S.simCrash = null; S.params = {}; renderParams(); toast("Flight computer restarted (parameters back to defaults)"); };
  $$("[data-ts]", el).forEach((b) => (b.onclick = () => { sim.setOptions({ timeScale: +b.dataset.ts }); buildSimPanel(); }));
  $$("[data-sc]", el).forEach((b) => (b.onclick = () => {
    const sc = { lowbatt: { batteryMah: 220 }, motor: { fail: { motor: true } }, gusty: { wind: 6, windDir: 240, turbulence: 2 },
      tailheavy: { cgShift: 0.035 }, weird: { ailEffect: 0.5, elevEffect: 0.6, rollAsym: 0.004 },
      normal: { wind: 0, turbulence: 0, batteryMah: 1000, cgShift: 0, massScale: 1, ailEffect: 1, elevEffect: 1, rollAsym: 0,
        fail: { imu: false, baro: false, range: false, airspeed: false, gps: false, motor: false, link: false } } }[b.dataset.sc];
    sim.setOptions(sc); sync(); toast("Simulator: " + b.textContent);
  }));
}
function renderSimPanel() {
  const el = $("#simpanel");
  if (!sim || el.classList.contains("hidden")) return;
  const t = sim.truth();
  setText("sp-truth", kv([["sim time", t.t.toFixed(1) + " s"], ["true airspeed", t.V.toFixed(1) + " m/s"], ["true height", t.agl.toFixed(1) + " m"],
    ["angle of attack", t.alpha.toFixed(1) + "°"], ["thrust", (t.thrust / 9.81 * 1000).toFixed(0) + " g"], ["current", t.current.toFixed(1) + " A"],
    ["load factor", t.load.toFixed(2) + " g"], ["state", t.crashed ? `<span class="crit">CRASHED</span>` : t.onGround ? "on the ground" : "flying"]]));
}

// =============================================================================
// Calibration tab
// =============================================================================
const CAL_ITEMS = [["trim", 1, "Trims (aileron, elevator)", "moves the steady effort the autopilot needs into the trims"],
  ["thr", 2, "Cruise throttle", "finds the power for level flight at the cruise attitude (skipped with a pitot)"],
  ["roll", 4, "Roll gains", "small aileron doublets measure roll response, then scale the roll gains"],
  ["pitch", 8, "Pitch gains", "small elevator doublets measure pitch response, then scale the pitch gains"]];

function buildCalibration() {
  const el = $("#cal-body"); if (!el) return;
  const mn = modelNumbers();
  const wb = load("wb", { mass: 850, cg: 0, mac: Math.round(mn.mac * 1000), area: +(mn.S * 100).toFixed(1) });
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
    setTimeout(() => sendCmd("mission 5"), 400);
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
  const prog = [c.p_trim, c.p_thr, c.p_roll, c.p_pitch];
  const res = [`aileron ${(c.trim_roll * 100).toFixed(1)} %, elevator ${(c.trim_pitch * 100).toFixed(1)} %`, `${(c.thr_cruise * 100).toFixed(0)} %`,
    c.roll_eff ? `${c.roll_eff.toFixed(2)} rad/s per unit → gains ×${c.roll_ratio.toFixed(2)}` : "—",
    c.pitch_eff ? `${c.pitch_eff.toFixed(2)} rad/s per unit → gains ×${c.pitch_ratio.toFixed(2)}` : "—"];
  el.innerHTML = `<table class="t"><tr><th>Item</th><th>Progress</th><th>Result</th></tr>${CAL_ITEMS.map(([k, bit, label], i) => {
    const on = c.mask & bit, done = c.done & bit;
    return `<tr><td>${label}</td><td>${on ? bar(prog[i], on) + ` <span class="mono">${prog[i]}%</span>` : '<span class="muted">not selected</span>'}</td><td class="${done ? "ok" : "muted"}">${done ? res[i] : on ? "learning…" : ""}</td></tr>`;
  }).join("")}</table>
  <p class="note">${sys && sys.phase === "TUNE" ? `Flying the racetrack${c.test ? ` — ${c.test === 1 ? "roll" : "pitch"} doublet now` : ""}.` : c.mask && (c.done & c.mask) === c.mask ? "<b>All selected items finished.</b> Save to flash to keep them." : ""}
  Gain ×1.00 means the plane responds like the model the gains were tuned on; ×2 means it is half as responsive, so the gains were doubled.</p>`;
}

// =============================================================================
// IMU dead reckoning experiment (simulator only)
// =============================================================================
function buildDeadReckoning() {
  const el = $("#dr-body"); if (!el) return;
  el.innerHTML = `
  <div class="card span-all"><h3>Can speed and position come from the IMU alone?</h3>
  <p class="note">An accelerometer measures <b>specific force</b> in the plane's own axes, which are tilted and turning. To get position you have to:
  (1) integrate the gyro to keep track of the attitude, (2) <b>rotate</b> each accelerometer reading from body axes into north-east-down with that attitude (this is how directions that are not aligned with the IMU axes are handled), (3) add gravity back, then (4) integrate once for velocity and again for position.
  Every error grows: an accelerometer bias <i>b</i> gives a position error of ½·<i>b</i>·t², and an attitude error of just 1° leaks 0.17 m/s² of gravity sideways — about 300 m after a minute. This experiment runs exactly that calculation on the simulated sensors (the same noise and bias the flight controller sees) and compares it with the simulator's true position.</p>
  <div class="row"><button class="primary" id="dr-real">Start with realistic sensors</button><button id="dr-perfect">Start with perfect sensors</button><button id="dr-stop">Stop</button>
  <span class="muted">Start it while the plane is flying (or on the ground) and watch the error grow.</span></div></div>
  <div class="card"><h3>Position error (m)</h3><div class="chart tall" id="dr-chart" style="position:relative"><canvas class="fill"></canvas></div></div>
  <div class="card"><h3>Track: true (green) vs IMU-only (orange)</h3><div class="chart tall" id="dr-map" style="position:relative"><canvas class="fill"></canvas></div></div>
  <div class="card span-all"><table class="t" id="dr-table"></table>
  <p class="note">This is why real autopilots fuse the IMU with other sensors: the barometer fixes the vertical channel (the flight controller already does this), an airspeed sensor or a GPS fixes speed, and GPS (or optical flow near the ground) fixes position. Over a few seconds the IMU is excellent — that is what it is used for.</p></div>`;
  $("#dr-real").onclick = () => sim && sim.startDeadReckoning(false);
  $("#dr-perfect").onclick = () => sim && sim.startDeadReckoning(true);
  $("#dr-stop").onclick = () => { if (sim) sim.dr = null; };
}
function renderDeadReckoning() {
  const tb = $("#dr-table"); if (!tb) return;
  if (!S.demo || !sim) { tb.innerHTML = `<tr><td class="muted">The experiment needs the simulator (it compares against the true position, which the real plane cannot know). Open Connection… → Simulator.</td></tr>`; return; }
  const d = sim.dr;
  const h = d ? d.hist : [];
  // error chart
  const c1 = setupCanvas($("#dr-chart canvas"));
  if (c1) {
    const { ctx, w, h: hh } = c1; ctx.clearRect(0, 0, w, hh);
    const tmax = Math.max(10, h.length ? h[h.length - 1].t : 10), emax = Math.max(1, ...h.map((x) => x.pe));
    const L = 50, B = 20, X = (t) => L + t / tmax * (w - L - 10), Y = (e) => hh - B - e / emax * (hh - B - 10);
    ctx.strokeStyle = cssVar("--line"); ctx.fillStyle = cssVar("--muted"); ctx.font = "11px " + cssVar("--mono");
    for (let i = 0; i <= 4; i++) { const e = emax * i / 4; ctx.beginPath(); ctx.moveTo(L, Y(e)); ctx.lineTo(w - 10, Y(e)); ctx.stroke(); ctx.textAlign = "right"; ctx.fillText(e < 10 ? e.toFixed(1) : e.toFixed(0), L - 4, Y(e) + 4); }
    ctx.textAlign = "center"; for (let i = 0; i <= 4; i++) ctx.fillText((tmax * i / 4).toFixed(0) + " s", X(tmax * i / 4), hh - 4);
    ctx.strokeStyle = COLORS.b; ctx.lineWidth = 2; ctx.beginPath(); h.forEach((x, i) => (i ? ctx.lineTo(X(x.t), Y(x.pe)) : ctx.moveTo(X(x.t), Y(x.pe)))); ctx.stroke();
    if (!h.length) { ctx.fillStyle = cssVar("--muted"); ctx.fillText("not running", w / 2, hh / 2); }
  }
  // tracks
  const c2 = setupCanvas($("#dr-map canvas"));
  if (c2) {
    const { ctx, w, h: hh } = c2; ctx.clearRect(0, 0, w, hh);
    if (h.length) {
      const pts = h.flatMap((x) => [x.pdr, x.ptrue]);
      const cn = pts.reduce((s, p) => s + p[0], 0) / pts.length, ce = pts.reduce((s, p) => s + p[1], 0) / pts.length;
      let r = 20; pts.forEach((p) => { r = Math.max(r, Math.abs(p[0] - cn) * 1.1, Math.abs(p[1] - ce) * 1.1); });
      const sc = Math.min(w, hh) / 2 / r, X = (e) => w / 2 + (e - ce) * sc, Y = (n) => hh / 2 - (n - cn) * sc;
      for (const [key, col] of [["ptrue", COLORS.c], ["pdr", COLORS.b]]) {
        ctx.strokeStyle = col; ctx.lineWidth = 2; ctx.beginPath();
        h.forEach((x, i) => (i ? ctx.lineTo(X(x[key][1]), Y(x[key][0])) : ctx.moveTo(X(x[key][1]), Y(x[key][0])))); ctx.stroke();
      }
      ctx.fillStyle = cssVar("--muted"); ctx.font = "11px " + cssVar("--mono"); ctx.fillText(`view ±${r.toFixed(0)} m, north up`, 8, 14);
    }
  }
  const at = (s) => { const x = h.find((y) => y.t >= s); return x ? x.pe.toFixed(x.pe < 10 ? 2 : 0) + " m" : "—"; };
  const last = h[h.length - 1];
  tb.innerHTML = `<tr><th>Mode</th><th>after 5 s</th><th>10 s</th><th>30 s</th><th>60 s</th><th>now: position / velocity / heading / tilt error</th></tr>
    <tr><td>${d ? (d.perfect ? "perfect sensors" : "realistic sensors") : "—"}</td><td class="num">${at(5)}</td><td class="num">${at(10)}</td><td class="num">${at(30)}</td><td class="num">${at(60)}</td>
    <td class="num">${last ? `${last.pe.toFixed(1)} m / ${last.ve.toFixed(2)} m/s / ${last.he.toFixed(1)}° / ${last.tiltErr.toFixed(2)}°` : "—"}</td></tr>`;
}
