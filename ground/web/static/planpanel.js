/* Developer -> Flight plan: enter, draw, save and send a flight plan and the
 * no-fly areas (flightplan.js and nofly.js have the numbers, docs/flight-plan.md
 * and docs/no-fly.md the whole story).
 * Globals from app.js.
 */
"use strict";
const PLN = { plan: null, name: "", sel: -1, send: null, drag: null, tableKey: "", areas: null, asel: -1, draw: "points", akey: "" };
const PLAN_WHY = ["", "complete", "the ground station was not found", "position not good enough", "lost track of the ground station", "battery or flight time", "taken over by the pilot", "a safety action took over"];

function planLimits() {
  const v = (k, d) => { const x = paramValue(k); return x == null ? d : x; }, D = FlightPlan.LIMITS;
  return { maxAlt: v("max_alt_m", D.maxAlt), up: v("anchor_up_m", D.up), reach: v("ftm_reach_m", D.reach), flightS: v("max_flight_s", D.flightS), fence: v("fence_range_m", 0), areas: areasGet(), margin: areaMargin(), bank: v("plan_bank_deg", 40) };
}
// The page finds the way with the flight code's own path finder.
if (window.BrowserSim && window.FC_WASM_B64) BrowserSim.core().then((x) => { FlightPlan.useCore(x); if ($("#plan-tag")) renderPlan(); }).catch(() => { /* straight lines then */ });
function planGet() {
  if (!PLN.plan) { const d = load("plan", null); try { PLN.plan = FlightPlan.read(d.plan); PLN.name = d.name || ""; } catch (e) { PLN.plan = FlightPlan.blank(); } }
  return PLN.plan;
}
function planChanged() { store("plan", { name: PLN.name, plan: planGet() }); PLN.tableKey = ""; renderPlan(); }
function areasGet() { if (!PLN.areas) PLN.areas = NoFlyAreas.read(load("nofly", [])); return PLN.areas; }
function areasChanged() { store("nofly", areasGet()); PLN.akey = ""; renderPlan(); }
function areasOnPlane() { return fresh("NFZ", 6) ? msg("NFZ") : null; }
function areaMargin() { const m = paramValue("nofly_margin_m"); return m == null ? 8 : m; }
// Plan and areas together: what stops them and what to know.
function planCheckAll() {
  const L = planLimits(), c = FlightPlan.check(planGet(), L); if (c.errors.length) return c;
  const z = NoFlyAreas.check(planGet(), areasGet(), L, areaMargin()); return { ...c, errors: z.errors, warnings: [...c.warnings, ...z.warnings] };
}
// The plane has just these areas (or neither has any).
function areasAgree() { const z = areasOnPlane(), l = areasGet(); return l.length ? !!z && z.st === 2 && z.crc === NoFlyAreas.checksum(l) : !z || !z.st; }
// What the camera saw, by its place from the dongle (seen.js).
function seenGet() { if (!PLN.seen) PLN.seen = SeenObstacles.read(load("seen", [])); return PLN.seen; }
function seenStep() {
  if (obstKind() !== "network" || !OBST.tracks || !OBST.last || OBST.n === PLN.seenN || !(msg("SYS") || {}).airborne) return;
  const n = fresh("NAV", 2) ? msg("NAV") : null, l = fresh("LNK", 3) ? msg("LNK") : null; if (!n || n.mode !== 1 || !l || (l.dl_st | 0) !== 3) return;
  PLN.seenN = OBST.n; const list = seenGet(), at = { n: l.dl_n, e: l.dl_e }, fl = FLIGHTS.list.length; let any = false;
  for (const k of OBST.tracks.list) any = SeenObstacles.note(list, k, at, fl) || any;
  if (any && now() - (PLN.seenT || -9) > 2) { PLN.seenT = now(); store("seen", list); }
}
function seenOpen() { const p = planGet(); return SeenObstacles.open(seenGet(), areasGet(), p.pts.length ? FlightPlan.path({ ...p, laps: Math.min(2, p.laps) }, planLimits()).legs : []); }
function seenAdd(which) {
  for (const { o } of which) { if (areasGet().length >= NoFlyAreas.MAX) { toast(`At most ${NoFlyAreas.MAX} areas: the ones nearest to the plan are in.`); break; } areasGet().push(SeenObstacles.area(o)); }
  PLN.asel = -1; areasChanged();
}
function planOnPlane() { return fresh("FPL", 6) ? msg("FPL") : null; }
function planSaved() { const p = S.settings.plans; return p && typeof p === "object" ? p : {}; }
function planStore(all) { S.settings.plans = all; store("settings", S.settings); wsSend({ type: "settings", values: { plans: all } }); }

// Sends the no-fly areas and then the plan, each in three steps, each step only
// after the plane shows the one before; again from the start when that takes too
// long. Done when the checksum matches.
function planSend() {
  const sys = msg("SYS"), plan = planGet(), l = areasGet(), c = plan.pts.length ? planCheckAll() : { errors: [] };
  if (!plan.pts.length && areasAgree()) { toast(l.length ? "The plane has these no-fly areas." : "Nothing to send: no points and no no-fly areas."); return; }
  if (c.errors.length) { toast("Not sent: " + c.errors[0]); return; }
  if (!sys || !fresh("SYS", 3)) { toast("No aircraft connected."); return; }
  if (sys.armed) { toast("Disarm first: a plan is only taken on the ground."); return; }
  const all = [];
  if (!areasAgree()) all.push({ word: "nofly", what: "no-fly areas", on: areasOnPlane, cmd: NoFlyAreas.commands(l), crc: NoFlyAreas.checksum(l), n: l.length, tries: 0, step: 0, t: 0 });
  if (plan.pts.length) all.push({ word: "plan", what: "plan", on: planOnPlane, cmd: FlightPlan.commands(plan), crc: FlightPlan.checksum(plan), n: plan.pts.length, tries: 0, step: 0, t: 0 });
  PLN.queue = all; PLN.send = PLN.queue.shift(); planStep(); renderPlan();
}
function planStep() {
  const q = PLN.send; if (!q || q.done) return;
  const f = q.on(), t = now();
  const done = () => {
    q.done = "ok"; const next = PLN.queue && PLN.queue.shift();
    if (q.word === "plan") sendCmd("mission 6");
    if (next) PLN.send = next; else toast(q.word === "plan" ? "The plane has the plan. Mission 6 is selected." : q.n ? "The plane has the no-fly areas." : "No no-fly areas on the plane.");
    renderPlan();
  };
  if (q.step === 0) {
    if (++q.tries > 4) { q.done = "failed"; PLN.queue = []; toast(`The plane did not take the ${q.what}.`); renderPlan(); return; }
    q.step = q.n ? 1 : 5; q.t = t; sendCmd(q.word + " clear"); if (q.n) setTimeout(() => { if (PLN.send === q && q.step === 1) { sendCmd(q.cmd.first); q.sent = true; } }, 250);
  } else if (q.step === 1 && q.sent && f && f.st === 1 && f.n === q.n && t - q.t > 0.4) {
    q.step = 2; q.t = t; q.i = 0;
  } else if (q.step === 2) {
    for (let k = 0; k < 2 && q.i < q.cmd.points.length; k++) sendCmd(q.cmd.points[q.i++]);     // two at a time: the link is slow
    if (q.i >= q.cmd.points.length) { q.step = 3; q.t = t; }
  } else if (q.step === 3 && t - q.t > 0.8) {
    sendCmd(q.cmd.last); q.step = 4; q.t = t;
  } else if (q.step === 4 && f && f.st === 2 && f.crc === q.crc) {
    done();
  } else if (q.step === 5 && t - q.t > 1 && (!f || !f.st || t - q.t > 6.5)) {     // cleared: the plane stops reporting any
    done();
  } else if (t - q.t > (q.step === 4 ? 6 : 9)) { q.step = 0; q.sent = false; }
}

function planStatus() {
  const f = planOnPlane(), q = PLN.send, mine = planGet().pts.length ? FlightPlan.checksum(planGet()) : -1;
  if (q && !q.done) return [`Sending ${q.what}` + (q.tries > 1 ? `, try ${q.tries}` : "") + " …", "warn"];
  if (!f) return [msg("SYS") && fresh("SYS", 3) ? "No plan on the plane" : "No aircraft connected", ""];
  if (f.st === 1) return ["Only part of a plan on the plane: send it again", "warn"];
  if (f.st === 2) return f.crc === mine ? ["This plan is on the plane", "ok"] : ["The plane has a different plan", "warn"];
  if (f.st === 3) return [`${f.stage ? `Circling at point ${f.cur}, ${f.left > 0 ? fmt(f.left, 1) + ` ${((planGet().pts[f.cur - 1] || {}).unit) === "s" ? "s" : "turns"} left` : "leaving"}` : `To point ${f.cur} of ${f.n}, ${fmt(f.togo, 0)} m`}${f.laps > 1 ? `, round ${f.lap} of ${f.laps}` : ""}`, "ok"];
  return [f.why === 1 ? "Plan complete, landing" : `Plan ended: ${PLAN_WHY[f.why] || "?"}`, f.why === 1 ? "ok" : "warn"];
}

// ---- the page ------------------------------------------------------------------
function buildPlan() {
  const b = $("#plan-body"); if (!b || b.innerHTML) return;
  b.innerHTML = `
    <div class="card span-all"><h3>Flight plan <span class="tag" id="plan-tag">—</span></h3>
      <div class="row"><input type="text" id="plan-name" placeholder="Name" style="width:170px" maxlength="40"><button id="plan-save">Save</button>
        <select id="plan-list"></select><button id="plan-del" class="small">Delete</button>
        <button id="plan-out" class="small">Export file</button><button id="plan-in" class="small">Import file</button><input type="file" id="plan-file" accept=".json,application/json" class="hidden">
        <span style="flex:1"></span><button class="primary" id="plan-send">Send to the plane</button></div>
      <div id="plan-checks"></div></div>
    <div class="card"><h3>Points</h3>
      <div class="row"><span class="muted">Angle</span><select id="plan-to"><option value="0">Radial from the dongle</option><option value="1">Bearing to the dongle</option></select>
        <span class="muted">Rounds</span><input type="number" id="plan-laps" min="1" max="20" step="1" style="width:64px">
        <span class="muted">Pass within</span><input type="number" id="plan-near" min="0" max="20" step="1" style="width:64px" title="0: straight over every point. More: the plane may pass a point this far off where that makes the way shorter."><span class="muted">m</span></div>
      <div style="overflow-x:auto"><table class="t plantable" id="plan-table"></table></div>
      <div class="row" style="margin-top:8px"><button id="plan-add">Add point</button><button id="plan-clear" class="small">Clear all</button></div>
      <p class="note">Distance: straight line to the dongle. Angle: magnetic, 0° north, 90° east. Height: above the take-off ground, from the barometer; the rangefinder takes over in the last metre or so above the ground.</p>
      <p class="note">The plane takes off, finds the dongle, flies the points and lands. If it does not find the dongle within the search time it lands without flying the plan. It climbs at once and comes down along the leg.</p>
      <p class="note">The line on the map is the way it flies: the shortest one through all points. It cannot turn on the spot, so round a sharp corner it swings a little wide on both sides. “Pass within” lets it pass that far beside a point, which shortens sharp corners. The first and last point are always flown over.</p></div>
    <div class="card"><h3>Map <span class="tag" id="plan-len">—</span></h3><div class="row" style="margin-bottom:8px"><span class="muted">Draw</span><span class="seg"><button id="draw-points">Points</button><button id="draw-areas">No-fly areas</button></span></div><div style="position:relative;height:460px"><canvas class="fill" id="plan-map"></canvas></div>
      <p class="note" id="plan-maphelp"></p></div>
    <div class="card span-all"><h3>No-fly areas <span class="tag" id="nofly-tag">—</span></h3>
      <div style="overflow-x:auto"><table class="t plantable" id="nofly-table"></table></div>
      <div class="row" style="margin-top:8px"><button id="nofly-add">Add area</button><button id="nofly-clear" class="small">Clear all</button><button id="nofly-sim" class="small hidden" title="The tallest things of the simulated field near the dongle">Take over the simulated trees and houses</button>
        <span style="flex:1"></span><input type="text" id="nofly-name" placeholder="Name of the field" style="width:160px" maxlength="40"><button id="nofly-save" class="small">Save</button><select id="nofly-list"></select></div>
      <div id="seen-box"></div>
      <p class="note">For every mission: the plane turns away before it comes within <span id="nofly-margin">8</span> m of an area (<b>nofly_margin_m</b>), growing by 12 m from 120 to 180 m away from the dongle, at any height or up to 4 m above the height given. Until it knows on which side the dongle is, it keeps out of them for both possible places. It cannot do so on the final approach, gliding without the motor, or while you fly by hand: then you are only warned.</p>
      <p class="note">The areas are measured from the dongle. Put the dongle at the same place each time, or draw them again.</p></div>`;
  $("#plan-name").oninput = (e) => { PLN.name = e.target.value; store("plan", { name: PLN.name, plan: planGet() }); };
  $("#plan-save").onclick = () => { const nm = PLN.name.trim(); if (!nm) { toast("Give the plan a name first."); return; } planStore({ ...planSaved(), [nm]: JSON.parse(JSON.stringify(planGet())) }); toast("Saved: " + nm); planChanged(); };
  $("#plan-list").onchange = (e) => { const p = planSaved()[e.target.value]; if (p) { PLN.plan = FlightPlan.read(p); PLN.name = e.target.value; PLN.sel = -1; planChanged(); } };
  $("#plan-del").onclick = () => { const nm = $("#plan-list").value, all = { ...planSaved() }; const b = $("#plan-del"); if (!nm || !(nm in all)) { toast("Choose a saved plan first."); return; }
    if (b.textContent === "Delete") { b.textContent = "Really delete?"; setTimeout(() => { b.textContent = "Delete"; }, 3000); return; } b.textContent = "Delete"; delete all[nm]; planStore(all); planChanged(); };
  $("#plan-out").onclick = () => { const a = document.createElement("a"); a.href = URL.createObjectURL(new Blob([JSON.stringify({ name: PLN.name, ...planGet() }, null, 1)], { type: "application/json" })); a.download = (PLN.name.replace(/[^\w -]+/g, "") || "flight plan") + ".json"; a.click(); setTimeout(() => URL.revokeObjectURL(a.href), 5000); };
  $("#plan-in").onclick = () => $("#plan-file").click();
  $("#plan-file").onchange = async (e) => { const f = e.target.files[0]; e.target.value = ""; if (!f) return; try { const o = JSON.parse(await f.text()); PLN.plan = FlightPlan.read(o); PLN.name = String(o.name || f.name.replace(/\.json$/i, "")).slice(0, 40); planChanged(); } catch (err) { toast("This file is not a flight plan."); } };
  $("#plan-send").onclick = planSend;
  $("#plan-to").onchange = (e) => { FlightPlan.setTo(planGet(), e.target.value === "1"); planChanged(); };
  $("#plan-laps").onchange = (e) => { planGet().laps = Math.max(1, Math.min(20, Math.round(+e.target.value) || 1)); planChanged(); };
  $("#plan-near").onchange = (e) => { planGet().near = Math.max(0, Math.min(FlightPlan.NEAR, +e.target.value || 0)); planChanged(); };
  $("#plan-add").onclick = () => { const p = planGet(), l = p.pts[p.pts.length - 1]; planAdd(l ? { ...l, a: FlightPlan.wrap(l.a + 60) } : FlightPlan.point(60, p.to ? 180 : 0, 10)); };
  $("#plan-clear").onclick = () => { planGet().pts = []; PLN.sel = -1; planChanged(); };
  const tb = $("#plan-table");
  tb.addEventListener("change", (e) => {
    const k = e.target.dataset.k, i = +e.target.closest("tr").dataset.i, p = planGet().pts[i]; if (!k || !p) return;
    const v = parseFloat(e.target.value);
    if (k === "turn") p.r = e.target.value === "0" ? 0 : (+e.target.value) * (Math.abs(p.r) || 50);
    else if (k === "r") p.r = Math.sign(p.r || 1) * Math.abs(v); else if (k === "unit") { p.unit = e.target.value; p.amt = p.unit === "s" ? 60 : 1; }
    else if (k === "spd") p.spd = v; else if (k === "a") p.a = FlightPlan.wrap(v); else p[k] = v;
    PLN.sel = i; planChanged();
  });
  tb.addEventListener("click", (e) => {
    const tr = e.target.closest("tr[data-i]"); if (!tr) return; const i = +tr.dataset.i, P = planGet().pts, d = e.target.dataset.do;
    PLN.sel = i;
    if (d === "del") { P.splice(i, 1); PLN.sel = -1; } else if (d === "up" && i) { P.splice(i - 1, 0, P.splice(i, 1)[0]); PLN.sel = i - 1; } else if (!d) return;
    planChanged();
  });
  planMapInput($("#plan-map"));
  for (const k of ["points", "areas"]) $("#draw-" + k).onclick = () => { PLN.draw = k; renderPlan(); };
  $("#nofly-add").onclick = () => { areaAdd(NoFlyAreas.area(50, 0)); PLN.draw = "areas"; renderPlan(); };
  $("#nofly-clear").onclick = () => { PLN.areas = []; PLN.asel = -1; areasChanged(); };
  $("#nofly-sim").onclick = () => {
    const D = [sim.opts.dongleN, sim.opts.dongleE], l = sim.field.objects.filter((o) => o.h > 5).map((o) => ({ n: o.n - D[0], e: o.e - D[1], o })).sort((a, b) => Math.hypot(a.n, a.e) - Math.hypot(b.n, b.e)).slice(0, NoFlyAreas.MAX);
    PLN.areas = l.map((q) => ({ ...NoFlyAreas.area(q.n, q.e, Math.ceil(q.o.r)), top: Math.ceil(q.o.h) })); PLN.asel = -1; areasChanged();
  };
  $("#seen-box").addEventListener("click", (e) => { const d = e.target.dataset.seen; if (!d || !PLN.open) return; if (d === "add") seenAdd([PLN.open[+e.target.closest("tr").dataset.i]]); else if (d === "near") seenAdd(PLN.open.filter((q) => q.d < 20)); else { PLN.seen = []; store("seen", []); renderPlan(); } });
  $("#nofly-save").onclick = () => { const nm = $("#nofly-name").value.trim(); if (!nm) { toast("Give the field a name first."); return; } S.settings.nofly = { ...(S.settings.nofly || {}), [nm]: JSON.parse(JSON.stringify(areasGet())) }; store("settings", S.settings); wsSend({ type: "settings", values: { nofly: S.settings.nofly } }); toast("Saved: " + nm); renderPlan(); };
  $("#nofly-list").onchange = (e) => { const l = (S.settings.nofly || {})[e.target.value]; if (l) { PLN.areas = NoFlyAreas.read(l); $("#nofly-name").value = e.target.value; PLN.asel = -1; areasChanged(); } };
  $("#nofly-table").addEventListener("change", (e) => {
    const k = e.target.dataset.k, a = areasGet()[+e.target.closest("tr").dataset.i]; if (!k || !a) return; const v = parseFloat(e.target.value) || 0;
    if (k === "n" || k === "e") { const d = v - (a[k + 1] + a[k + 2]) / 2; a[k + 1] += d; a[k + 2] += d; } else a[k] = v; Object.assign(a, NoFlyAreas.read([a])[0]); areasChanged();
  });
  $("#nofly-table").addEventListener("click", (e) => { const tr = e.target.closest("tr[data-i]"); if (!tr) return; PLN.asel = +tr.dataset.i; if (e.target.dataset.do === "del") { areasGet().splice(PLN.asel, 1); PLN.asel = -1; } else if (e.target.tagName === "INPUT") return; areasChanged(); });
  if (paramValue("max_alt_m") == null && (S.link.connected || S.demo)) sendCmd("params");
}
function areaAdd(a) { const l = areasGet(); if (l.length >= NoFlyAreas.MAX) { toast(`At most ${NoFlyAreas.MAX} areas.`); return; } l.push(a); PLN.asel = l.length - 1; areasChanged(); }
function planAdd(p) { const P = planGet().pts; if (P.length >= FlightPlan.MAX) { toast(`At most ${FlightPlan.MAX} points.`); return; } P.push(p); PLN.sel = P.length - 1; planChanged(); }

function renderPlan() {
  buildPlan(); const plan = planGet(), L = planLimits(), none = !plan.pts.length, c = none ? { errors: [], warnings: [] } : planCheckAll(), st = planStatus();
  const tag = $("#plan-tag"); if (!tag) return;
  put(tag, "textContent", st[0]); put(tag, "className", "tag " + st[1]);
  if (document.activeElement !== $("#plan-name")) put($("#plan-name"), "value", PLN.name);
  put($("#plan-to"), "value", plan.to ? "1" : "0"); if (document.activeElement !== $("#plan-laps")) put($("#plan-laps"), "value", String(plan.laps));
  if (document.activeElement !== $("#plan-near")) put($("#plan-near"), "value", String(plan.near || 0));
  const names = Object.keys(planSaved()).sort(); setText("plan-list", `<option value="">Saved plans (${names.length})</option>` + names.map((n) => `<option>${esc(n)}</option>`).join(""));
  const li = (x, cls) => x.map((t) => `<li class="${cls}">${esc(t)}</li>`).join("");
  const tooLong = c.path && !c.errors.length && c.path.total > L.flightS, want = tooLong ? Math.ceil((c.path.total + 30) / 30) * 30 : 0;
  setText("plan-checks", (c.errors.length || c.warnings.length ? `<ul class="faultlist" style="margin-top:8px">${li(c.errors, "crit")}${li(c.warnings, "warn")}</ul>` : `<p class="note ${none ? "" : "ok"}">${none ? "No points: only the no-fly areas are sent. They count for every mission." : "Ready to send."}</p>`) +
    (tooLong && want <= 1800 ? `<button class="small" id="plan-time">Raise the flight-time limit to ${FlightPlan.clock(want)}</button>` : ""));
  const tm = $("#plan-time"); if (tm) tm.onclick = () => { sendCmd("set max_flight_s " + want); setTimeout(() => sendCmd("save"), 300); setTimeout(() => sendCmd("get max_flight_s"), 600); };
  setText("plan-len", c.path && plan.pts.length ? `${fmt(c.path.m, 0)} m along the path, about ${FlightPlan.clock(c.path.total)} in all` : "—");
  put($("#plan-send"), "disabled", !!c.errors.length || !!(PLN.send && !PLN.send.done));
  for (const k of ["points", "areas"]) $("#draw-" + k).classList.toggle("on", PLN.draw === k);
  setText("plan-maphelp", (PLN.draw === "areas" ? "Click for a tree, drag for a row of trees or a house; drag an area to move it. " : "Click to add a point, drag a point to move it. ") + "The dongle is in the middle, magnetic north up.");
  const l = areasGet(), z = areasOnPlane(), act = z && z.st === 2 ? z.act : 0;
  setText("nofly-tag", act === 3 ? `INSIDE area ${z.which}` : act === 2 ? `Turning away from area ${z.which}` : act === 4 ? "Not watched: position not known yet" : z && z.st === 1 ? "Only part of them on the plane" : areasAgree() ? (l.length ? "On the plane" : "None") : z && z.st === 2 ? "The plane has different areas" : "Not on the plane");
  $("#nofly-tag").className = "tag " + (act === 3 ? "crit" : act === 2 || act === 4 || !areasAgree() ? "warn" : l.length ? "ok" : ""); setText("nofly-margin", fmt(areaMargin(), 0));
  $("#nofly-sim").classList.toggle("hidden", !(S.demo && sim)); setText("nofly-list", `<option value="">Saved fields (${Object.keys(S.settings.nofly || {}).length})</option>` + Object.keys(S.settings.nofly || {}).sort().map((n) => `<option>${esc(n)}</option>`).join(""));
  { const op = seenOpen(), near = op.filter((q) => q.d < 20), row = ({ o, d }, i) => `<tr data-i="${i}"><td>${esc(o.cls)}</td><td class="num">${fmt(o.n, 0)}</td><td class="num">${fmt(o.e, 0)}</td><td class="num">${fmt(o.top, 0)} m</td><td class="num">${o.flights}</td><td>${plan.pts.length ? (d < 0 ? "<b>on the way</b>" : `${fmt(d, 0)} m beside the way`) : ""}</td><td><button class="small" data-seen="add">Add as area</button></td></tr>`;
    setText("seen-box", op.length ? `<h4 style="margin:12px 0 4px">Seen by the camera, not in an area yet</h4><div style="overflow-x:auto"><table class="t">${`<tr><th></th><th>North m</th><th>East m</th><th>Height</th><th>Flights</th><th></th><th></th></tr>` + op.slice(0, 8).map(row).join("")}</table></div>
      <div class="row" style="margin-top:6px">${near.length ? `<button class="small" data-seen="near">Add the ${near.length} within 20 m of the way</button>` : ""}<button class="small" data-seen="clear">Forget all</button>${op.length > 8 ? `<span class="muted">and ${op.length - 8} further away</span>` : ""}</div>` : "");
    PLN.open = op; }
  const akey = JSON.stringify([l, PLN.asel]);
  if (akey !== PLN.akey) {
    PLN.akey = akey; const n = (k, v, w) => `<input type="number" data-k="${k}" value="${v}" step="1" style="width:${w}px">`;
    $("#nofly-table").innerHTML = l.length ? `<tr><th></th><th>North of the dongle m</th><th>East m</th><th>Length m</th><th>Distance round it m</th><th>Height m (0 = any)</th><th></th></tr>` + l.map((a, i) => `<tr data-i="${i}" class="${i === PLN.asel ? "sel" : ""}"><td class="mono">${i + 1}</td><td>${n("n", Math.round((a.n1 + a.n2) / 2), 70)}</td><td>${n("e", Math.round((a.e1 + a.e2) / 2), 70)}</td><td class="num">${fmt(Math.hypot(a.n2 - a.n1, a.e2 - a.e1), 0)}</td><td>${n("r", a.r, 62)}</td><td>${n("top", a.top, 62)}</td><td><button class="small" data-do="del" aria-label="Remove area ${i + 1}">✕</button></td></tr>`).join("") : "<tr><td class='muted'>None. Choose “No-fly areas” above the map and draw them, or add one here.</td></tr>";
  }
  const key = JSON.stringify([plan, PLN.sel]);
  if (key !== PLN.tableKey && !(document.activeElement && document.activeElement.closest && document.activeElement.closest("#plan-table") && document.activeElement.tagName === "INPUT" && PLN.tableKey)) {
    PLN.tableKey = key;
    const n = (k, v, w, s = 1) => `<input type="number" data-k="${k}" value="${v}" step="${s}" style="width:${w}px">`, o = (v, t, on) => `<option value="${v}" ${on ? "selected" : ""}>${t}</option>`;
    $("#plan-table").innerHTML = `<tr><th></th><th>Distance m</th><th>Angle °</th><th>Height m</th><th>Speed</th><th>At the point</th><th></th></tr>` + plan.pts.map((p, i) =>
      `<tr data-i="${i}" class="${i === PLN.sel ? "sel" : ""}"><td class="mono">${i + 1}</td><td>${n("d", p.d, 74)}</td><td>${n("a", p.a, 70)}</td><td>${n("h", p.h, 62)}</td>
       <td><select data-k="spd">${["slow", "normal", "fast"].map((t, k) => o(k, t, p.spd === k)).join("")}</select></td>
       <td><span class="row" style="gap:5px"><select data-k="turn">${o(0, "fly past", !p.r)}${o(1, "circle right", p.r > 0)}${o(-1, "circle left", p.r < 0)}</select>${p.r ? `${n("r", Math.abs(p.r), 62, 5)}<span class="muted">m,</span>${n("amt", p.amt, 58, p.unit === "s" ? 5 : 0.5)}<select data-k="unit">${o("t", "turns", p.unit !== "s")}${o("s", "seconds", p.unit === "s")}</select>` : ""}</span></td>
       <td style="white-space:nowrap"><button class="small" data-do="up" title="One place earlier" aria-label="Move point ${i + 1} up" ${i ? "" : "disabled"}>↑</button> <button class="small" data-do="del" title="Remove" aria-label="Remove point ${i + 1}">✕</button></td></tr>`).join("");
  }
  drawPlanMap($("#plan-map"));
}

// The areas round the dongle at (on, oe); in the plane's own frame.
function areasDraw(ctx, X, Y, sc, on, oe, compact) {
  const z = areasOnPlane(), hot = z && z.st === 2 && z.act >= 2 && z.act < 4 ? z.which : 0;
  ctx.save(); ctx.lineCap = "round";
  areasGet().forEach((a, i) => {
    const x1 = X(a.e1 + oe), y1 = Y(a.n1 + on), x2 = X(a.e2 + oe), y2 = Y(a.n2 + on), go = (w, alpha) => { ctx.globalAlpha = alpha; ctx.lineWidth = w; ctx.beginPath(); ctx.moveTo(x1, y1); ctx.lineTo(x2 + 0.01, y2); ctx.stroke(); };
    ctx.strokeStyle = cssVar("--crit"); go(2 * a.r * sc, hot === i + 1 ? 0.7 : i === PLN.asel && !compact ? 0.55 : 0.38);
    if (!compact) { go(2 * (a.r + areaMargin()) * sc, 0.12); ctx.globalAlpha = 1; ctx.fillStyle = cssVar("--text"); ctx.font = `11px ${cssVar("--mono")}`; ctx.textAlign = "center"; ctx.textBaseline = "middle"; ctx.fillText(`${i + 1}${a.top ? ` · ${a.top} m` : ""}`, (x1 + x2) / 2, (y1 + y2) / 2); }
  });
  if (!compact) { ctx.strokeStyle = COLORS.b; ctx.lineWidth = 1.5; ctx.setLineDash([3, 3]); for (const { o } of PLN.open || []) { ctx.beginPath(); ctx.arc(X(o.e + oe), Y(o.n + on), Math.max(4, o.r * sc), 0, 7); ctx.stroke(); } ctx.setLineDash([]); }
  ctx.restore();
}

// ---- maps ------------------------------------------------------------------------
// The plan drawn round the dongle at (on, oe); X, Y as in mapAxes.
function planDraw(ctx, X, Y, sc, on, oe, compact) {
  const plan = planGet(), L = planLimits(), f = planOnPlane(), cur = f && f.st === 3 ? f.cur : 0; if (!plan.pts.length) return;
  const P = plan.pts.map((p) => { const c = FlightPlan.xy(plan, p, L); return [c[0] + on, c[1] + oe]; });
  ctx.save(); ctx.strokeStyle = COLORS.a; ctx.lineWidth = 2; ctx.lineJoin = "round"; ctx.beginPath();
  const one = { ...plan, laps: Math.min(plan.laps, 2) };
  const legs = FlightPlan.path(one, L).legs, straight = (g) => { ctx.moveTo(X(g.a[1] + oe), Y(g.a[0] + on)); ctx.lineTo(X(g.b[1] + oe), Y(g.b[0] + on)); };
  for (const g of legs) if (g.pts) g.pts.forEach((q, k) => (k ? ctx.lineTo(X(q[1] + oe), Y(q[0] + on)) : ctx.moveTo(X(q[1] + oe), Y(q[0] + on)))); else straight(g);
  ctx.stroke();
  if (!compact) { ctx.globalAlpha = 0.45; ctx.lineWidth = 1; ctx.setLineDash([3, 4]); ctx.beginPath(); legs.filter((g) => g.pts).forEach(straight); ctx.stroke(); ctx.setLineDash([]); ctx.globalAlpha = 1; ctx.lineWidth = 2; }
  plan.pts.forEach((p, i) => {
    const x = X(P[i][1]), y = Y(P[i][0]);
    if (p.r) { const R = Math.abs(p.r) * sc; ctx.beginPath(); ctx.arc(x, y, R, 0, 7); ctx.stroke(); const s = p.r > 0 ? 1 : -1; ctx.fillStyle = COLORS.a; ctx.beginPath(); ctx.moveTo(x + s * 6, y - R); ctx.lineTo(x - s * 4, y - R - 5); ctx.lineTo(x - s * 4, y - R + 5); ctx.fill(); }
    ctx.fillStyle = i + 1 === cur ? COLORS.c : i === PLN.sel && !compact ? cssVar("--text") : COLORS.a; ctx.beginPath(); ctx.arc(x, y, compact ? 4 : 10, 0, 7); ctx.fill();
    if (!compact) { ctx.fillStyle = cssVar("--panel"); ctx.font = `700 11px ${cssVar("--mono")}`; ctx.textAlign = "center"; ctx.textBaseline = "middle"; ctx.fillText(i + 1, x, y + 0.5);
      ctx.fillStyle = cssVar("--text"); ctx.font = `11px ${cssVar("--mono")}`; ctx.textAlign = "left"; ctx.fillText(`${fmt(p.h, 0)} m`, x + 13, y); }
  });
  ctx.restore();
}
function drawPlanMap(cv) {
  if (!cv || cv.offsetParent === null) return; const c = setupCanvas(cv); if (!c) return; const { ctx, w, h } = c; ctx.clearRect(0, 0, w, h);
  const plan = planGet(), L = planLimits(); let r = 0.95 * L.reach; for (const p of plan.pts) r = Math.max(r, 1.1 * (p.d + Math.abs(p.r)));
  if (PLN.drag) r = PLN.drag.r; PLN.r = r;
  const ax = mapAxes(cv, w, h, r), { sc, X, Y } = ax; PLN.ax = ax;
  if (S.demo && sim) drawFieldMap(ctx, X, Y, sc, sim.opts.dongleN, sim.opts.dongleE, 0.45);
  mapGrid(ctx, w, h, ax);
  const ring = (R, col, text, dash) => { ctx.strokeStyle = ctx.fillStyle = col; ctx.setLineDash(dash); ctx.lineWidth = 1.2; ctx.beginPath(); ctx.arc(X(0), Y(0), R * sc, 0, 7); ctx.stroke(); ctx.setLineDash([]); ctx.font = `11px ${cssVar("--mono")}`; ctx.textAlign = "center"; ctx.fillText(text, X(0), Y(-R) - 5); };
  ring(0.8 * L.reach, COLORS.d, `${fmt(0.8 * L.reach, 0)} m: past here camera only`, [6, 4]);
  if (L.fence > 0) ring(L.fence, COLORS.e, "geofence", [10, 4]);
  ctx.strokeStyle = cssVar("--muted"); ctx.fillStyle = cssVar("--muted"); ctx.lineWidth = 1; ctx.font = `11px ${cssVar("--mono")}`; ctx.textAlign = "center"; ctx.textBaseline = "middle";
  for (let a = 0; a < 360; a += 30) { const q = a * Math.PI / 180, R = 0.9 * L.reach; ctx.globalAlpha = 0.35; ctx.beginPath(); ctx.moveTo(X(0), Y(0)); ctx.lineTo(X(R * Math.sin(q)), Y(R * Math.cos(q))); ctx.stroke(); ctx.globalAlpha = 1; ctx.fillText(String(plan.to ? (a + 180) % 360 : a).padStart(3, "0"), X(R * 1.03 * Math.sin(q)), Y(R * 1.03 * Math.cos(q))); }
  ctx.textBaseline = "alphabetic"; areasDraw(ctx, X, Y, sc, 0, 0, false); planDraw(ctx, X, Y, sc, 0, 0, false);
  ctx.fillStyle = cssVar("--text"); ctx.beginPath(); ctx.moveTo(X(0), Y(0) - 8); ctx.lineTo(X(0) + 7, Y(0) + 5); ctx.lineTo(X(0) - 7, Y(0) + 5); ctx.fill(); ctx.font = `11px ${cssVar("--mono")}`; ctx.textAlign = "left"; ctx.fillText("dongle", X(0) + 10, Y(0) + 4);
  const n = fresh("NAV", 3) ? msg("NAV") : null, l = fresh("LNK", 4) ? msg("LNK") : null, at = msg("ATT");
  if (n && l && n.mode && (l.dl_st | 0) === 3) {                      // the plane, once it knows where the dongle is
    const x = X(n.pe - l.dl_e), y = Y(n.pn - l.dl_n), q = at ? at.yaw * Math.PI / 180 : 0; ctx.save(); ctx.translate(x, y); ctx.rotate(q); ctx.fillStyle = COLORS.c; ctx.beginPath(); ctx.moveTo(0, -11); ctx.lineTo(7, 8); ctx.lineTo(0, 4); ctx.lineTo(-7, 8); ctx.fill(); ctx.restore();
  }
}
function planMapInput(cv) {
  const at = (ev) => { const r = cv.getBoundingClientRect(); return [ev.clientX - r.left, ev.clientY - r.top]; };
  const hit = (x, y) => { const p = planGet(), L = planLimits(), a = PLN.ax; if (!a) return -1; for (let i = p.pts.length - 1; i >= 0; i--) { const c = FlightPlan.xy(p, p.pts[i], L); if (Math.hypot(a.X(c[1]) - x, a.Y(c[0]) - y) < 16) return i; } return -1; };
  const place = (x, y) => [PLN.ax.v.n - (y - cv.clientHeight / 2) / PLN.ax.sc, PLN.ax.v.e + (x - cv.clientWidth / 2) / PLN.ax.sc];
  let down = null;
  const areaAt = (x, y) => { const p = place(x, y), l = areasGet(); for (let i = l.length - 1; i >= 0; i--) if (NoFlyAreas.edge(l[i], ...p) < 3 / Math.max(0.2, PLN.ax.sc)) return i; return -1; };
  // (Before the map's own listeners, which move the map.)
  cv.addEventListener("pointerdown", (ev) => {
    if (PLN.draw === "areas" && ev.isPrimary && PLN.ax) {
      const [x, y] = at(ev), i = areaAt(x, y), p = place(x, y); ev.stopImmediatePropagation(); try { cv.setPointerCapture(ev.pointerId); } catch (e) { /* synthetic event */ }
      if (i < 0 && areasGet().length >= NoFlyAreas.MAX) { toast(`At most ${NoFlyAreas.MAX} areas.`); return; }
      if (i < 0) areasGet().push(NoFlyAreas.area(...p)); PLN.asel = i < 0 ? areasGet().length - 1 : i; PLN.drag = { area: PLN.asel, fresh: i < 0, p, x, y, was: { ...areasGet()[PLN.asel] }, r: PLN.r }; return;
    }
    const [x, y] = at(ev), i = hit(x, y); down = ev.isPrimary ? { x, y, i } : null; if (i >= 0) { ev.stopImmediatePropagation(); try { cv.setPointerCapture(ev.pointerId); } catch (e) { /* synthetic event */ } PLN.drag = { i, r: PLN.r }; PLN.sel = i; } }, true);
  cv.addEventListener("pointermove", (ev) => {
    if (!PLN.drag) return; ev.stopImmediatePropagation(); const [x, y] = at(ev);
    if (PLN.drag.area != null) {
      const d = PLN.drag, a = areasGet()[d.area], p = place(x, y); if (!a || Math.hypot(x - d.x, y - d.y) < 4) return;
      if (d.fresh) { a.n2 = Math.round(p[0]); a.e2 = Math.round(p[1]); } else { const dn = Math.round(p[0] - d.p[0]), de = Math.round(p[1] - d.p[1]); a.n1 = d.was.n1 + dn; a.n2 = d.was.n2 + dn; a.e1 = d.was.e1 + de; a.e2 = d.was.e2 + de; }
      areasChanged(); return;
    } if (down && Math.hypot(x - down.x, y - down.y) < 4) return; down = null;
    const plan = planGet(), p = plan.pts[PLN.drag.i]; if (p) { Object.assign(p, FlightPlan.fromXY(plan, ...place(x, y), p.h, planLimits())); planChanged(); }
  }, true);
  cv.addEventListener("pointerup", (ev) => {
    const [x, y] = at(ev), d = down; down = null; if (PLN.drag) { const z = PLN.drag.area != null; PLN.drag = null; if (z) { ev.stopImmediatePropagation(); areasChanged(); } else planChanged(); return; }
    if (PLN.draw === "areas" || !d || d.i >= 0 || Math.hypot(x - d.x, y - d.y) > 5 || !PLN.ax) return;
    const plan = planGet(), l = plan.pts[plan.pts.length - 1], h = l ? l.h : 10; planAdd({ ...FlightPlan.point(0, 0, h), ...FlightPlan.fromXY(plan, ...place(x, y), h, planLimits()) });
  }, true);
}

// Once per frame, whichever page is open.
function planUpdate() {
  if (PLN.send && !PLN.send.done && now() - (PLN.stepT || 0) > 0.15) { PLN.stepT = now(); planStep(); }
  const f = planOnPlane(), sys = msg("SYS"), on = !!(sys && (sys.armed ? sys.mission : sys.mission_select) === 6), el = $("#s-plan");
  if (el) { setText("s-plan", on || (f && f.st === 3) ? "Flight plan: " + esc(planStatus()[0]) : ""); }
  const b = $("#btn-plan"); if (b) b.classList.toggle("hidden", $("#mission-sel").value !== "6");
}
