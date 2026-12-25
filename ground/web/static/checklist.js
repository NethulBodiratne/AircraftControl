/* Developer -> Checklist: what to look at before each flight. The first half the
 * page checks itself from what the plane reports; the second half only a person
 * can, and is ticked by hand, afresh for every flight. Open items do not stop
 * the arming, they ask for a second hold (checkArm). Globals from app.js.
 */
"use strict";
const CHK = { ticks: {}, flown: false, asked: -99, tried: -99 };
const CHK_HAND = [
  ["wings", "Wings, tail and hatch are fixed; nothing is cracked or loose"],
  ["prop", "Propeller is tight, undamaged and the right way round"],
  ["cg", "Balance point is at the mark, with the battery in"],
  ["batt", "Battery is strapped in and its plug fully home"],
  ["surf", "Control surfaces move freely, and the right way when the plane is tilted"],
  ["wheels", "Wheels turn freely; tail wheel is on the runway's edge, plane points along it"],
  ["lens", "Camera lens is clean, rangefinder window too"],
  ["dongle", "Dongle stands where it stood when the plan and the no-fly areas were drawn"],
  ["clear", "Runway, approach and circuit are clear of people; everybody knows the plane starts by itself"],
  ["wind", "Wind is light and along the runway; no rain"],
  ["rules", "Flying is allowed here now"],
];
// [name, state ok | warn | crit, what it is now]
function checkAuto() {
  const sys = fresh("SYS", 3) ? msg("SYS") : null, out = [], add = (n, ok, t, bad = "warn") => out.push([n, ok ? "ok" : bad, t]);
  add("Plane connected", !!sys, sys ? "receiving telemetry" : "no telemetry", "crit"); if (!sys) return out;
  const b = battInfo(), sen = msg("SEN") || {}, red = msg("RED"), pi = fresh("PI", 6) ? msg("PI") : null, tko = msg("TKO"), lnk = fresh("LNK", 6) ? msg("LNK") : null, v = paramValue;
  add("Battery", b && b.pct >= 80, b ? `${b.v.toFixed(2)} V, about ${b.pct.toFixed(0)} %${b.pct < 80 ? ": charge it" : ""}` : "no reading", b && b.pct < 50 ? "crit" : "warn");
  add("No faults", !sys.faults, sys.faults ? FAULTS.filter((_, i) => sys.faults & (1 << i)).map((f) => f[1]).join(", ") : "none", "crit");
  add("Sensors calibrated", !!sys.calibrated, sys.calibrated ? "done" : "keep the plane still and level, press Calibrate", "crit");
  add("Barometer and rangefinder", sen.baro_ok && sen.range_ok, `barometer ${sen.baro_ok ? "OK" : "FAILED"}, rangefinder ${sen.range_ok ? "OK" : "no reading"}`);
  if (red) add("Compass", red.mag_act > 0, red.mag_act > 0 ? `heading ${fmt(red.mag_hdg, 0)}°: compare it with the runway` : "none usable: calibrate it");
  add("Camera navigation (Pi)", pi && pi.alive && !(pi.mode & 0x80), !pi || !pi.alive ? "off or still booting: press Prepare" : pi.mode & 0x80 ? "camera or its calibration missing" : `running, ${fmt(pi.temp_c, 0)} °C`);
  add("Radio to the dongle", !!lnk && (lnk.tier | 0) === 0 && !(lnk.loss > 20), lnk ? `${lnk.rssi ? fmt(lnk.rssi, 0) + " dBm" : "—"}, ${fmt(lnk.loss || 0, 0)} % lost` : "no data");
  const m = v("mass_kg"), w = +load("weighed_g", 0);
  add("Weight", m != null && w > 0 && Math.abs(w / 1000 / m - 1) <= 0.03, m == null ? "setting not read yet" : !w ? `the plane is set to ${fmt(m * 1000, 0)} g: weigh it, with the battery` : `weighed ${w} g, the plane is set to ${fmt(m * 1000, 0)} g${Math.abs(w / 1000 / m - 1) > 0.03 ? ": take-off and landing speeds would be wrong" : ""}`);
  if (tko && num(tko.d_req)) { const L = v("runway_length_m"); add("Runway length", L > 0 && tko.rwy_ok, L > 0 ? `${fmt(L, 0)} m, needed ${fmt(tko.d_req, 1)} m` : `not entered (Take-off & landing page): this plane needs ${fmt(tko.d_req, 1)} m`, L > 0 ? "crit" : "warn"); }
  add("Mission", sys.mission_select > 0, MISSIONS[sys.mission_select] || "?");
  if (sys.mission_select === 6) { const f = planOnPlane(), same = f && (f.st === 2 || f.st === 4) && f.crc === FlightPlan.checksum(planGet()); add("Flight plan", same, same ? `${f.n} points, the one on this page` : f && f.st === 2 ? "the plane has a different one than this page" : "none on the plane", f && f.st === 2 ? "warn" : "crit"); }
  { const l = areasGet(); add("No-fly areas", areasAgree(), areasAgree() ? (l.length ? `${l.length} on the plane` : "none drawn") : "the plane does not have the ones on this page: send them"); }
  const r = v("fence_r_m"), g = v("fence_range_m");
  add("Geofence", r > 0 || g > 0, r == null ? "setting not read yet" : r > 0 || g > 0 ? [r > 0 ? `${r} m from take-off` : "", g > 0 ? `${g} m from the dongle` : ""].filter(Boolean).join(", ") : "off: nothing stops it flying away");
  return out;
}
function checkOpen() { return [...checkAuto().filter((c) => c[1] !== "ok").map((c) => c[0]), ...CHK_HAND.filter(([k]) => !CHK.ticks[k]).map((c) => c[1])]; }

function buildChecklist() {
  const b = $("#check-body"); if (!b || b.innerHTML) return;
  b.innerHTML = `<div class="card"><h3>Checked by itself <span class="tag" id="check-tag">—</span></h3><ul class="checks" id="check-auto"></ul>
      <div class="row" style="margin-top:10px"><span class="muted">Weighed, ready to fly</span><input type="number" id="check-w" min="100" max="20000" step="1" style="width:90px"><span class="muted">g</span><button id="check-mass" class="small">Set the plane to this weight</button><button id="check-fence" class="small">Set up the geofence</button></div></div>
    <div class="card"><h3>Checked by you <span class="tag" id="check-tag2">—</span></h3><ul class="checks" id="check-hand">${CHK_HAND.map(([k, t]) => `<li><label><input type="checkbox" data-k="${k}"> ${esc(t)}</label></li>`).join("")}</ul>
      <p class="note">The ticks clear themselves after each flight. With items open, arming asks you to hold the button a second time; the plane's own arming checks always apply.${S.demo ? " (The simulator does not ask.)" : ""}</p></div>`;
  $("#check-hand").onchange = (e) => { CHK.ticks[e.target.dataset.k] = e.target.checked; renderChecklist(); };
  $("#check-w").value = +load("weighed_g", 0) || ""; $("#check-w").onchange = (e) => { store("weighed_g", +e.target.value || 0); renderChecklist(); };
  $("#check-mass").onclick = () => { const g = +$("#check-w").value; if (!(g >= 100 && g <= 20000)) { toast("Enter the weight in grams first."); return; } sendCmd(`set mass_kg ${(g / 1000).toFixed(3)}`); setTimeout(() => sendCmd("save"), 300); setTimeout(() => sendCmd("get mass_kg"), 700); };
  $("#check-fence").onclick = () => showTab("nav");
}
function renderChecklist() {
  buildChecklist(); const l = checkAuto(), bad = l.filter((c) => c[1] !== "ok").length, left = CHK_HAND.filter(([k]) => !CHK.ticks[k]).length;
  setText("check-auto", l.map(([n, s, t]) => `<li class="${s}"><b>${esc(n)}</b><span>${esc(t)}</span></li>`).join(""));
  setText("check-tag", bad ? `${bad} open` : "all good"); $("#check-tag").className = "tag " + (l.some((c) => c[1] === "crit") ? "crit" : bad ? "warn" : "ok");
  setText("check-tag2", left ? `${left} left` : "done"); $("#check-tag2").className = "tag " + (left ? "warn" : "ok");
  for (const i of $$("#check-hand input")) i.checked = !!CHK.ticks[i.dataset.k];
}
// Four times a second, whichever page is open (app.js).
function checkUpdate() {
  if (now() - (CHK.at || 0) < 0.25) return; CHK.at = now();
  const sys = msg("SYS"); if (sys && sys.airborne) CHK.flown = true; else if (CHK.flown && sys && !sys.armed) { CHK.flown = false; CHK.ticks = {}; }
  if (sys && !sys.armed && fresh("SYS", 3) && paramValue("mass_kg") == null && now() - CHK.tried > 8 && now() > 5) { CHK.tried = now(); for (const k of ["mass_kg", "fence_r_m", "fence_range_m", "runway_length_m"]) sendCmd("get " + k); }
  const n = checkOpen().length, b = $("#btn-check"); if (b) { b.classList.toggle("hidden", !!(sys && sys.armed)); put(b, "textContent", n ? `Checklist: ${n} open` : "Checklist done"); }
  tabStatus("checklist", !sys ? "" : n ? "warn" : "ok");
}
// The hold on ARM: true = go. With items open it asks once more.
function checkArm() {
  const l = checkOpen(); if (S.demo || !l.length || now() - CHK.asked < 12) { CHK.asked = -99; return true; }
  CHK.asked = now(); toast(`${l.length} checks open: ${l.slice(0, 3).join("; ")}${l.length > 3 ? " …" : ""}. Hold again to arm anyway.`); say("Checklist not complete", "check", 5); return false;
}
