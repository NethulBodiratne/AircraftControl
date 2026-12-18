/* Where the plane is now, from its last position report (NAV): the report
 * is already some time old when it is drawn (it is sent 2-10 times a second
 * and crosses the link), so the ground station moves it forward along the
 * plane's turn by its age.
 *
 * - The age never counts the smallest link delay seen (the ground station
 *   cannot read the plane's clock, only the smallest gap between "sent" and
 *   "received"), so the projection errs towards behind, never ahead.
 * - It follows the turn (rate from the bank angle, g tan(bank) / speed)
 *   instead of a straight line, so it does not swing out of hard turns.
 * - Reports older than MAX_AGE_S are not projected: shown where they were,
 *   marked stale.
 * Used by navpanel.js and tests/test_browser_sim.js. */
"use strict";
(function () {
  const G = 9.80665, D2R = Math.PI / 180, MAX_AGE_S = 1.0;

  // Clock offset between the plane and the ground station: the smallest
  // (received - sent) seen. A reboot of the plane (its clock jumps back)
  // starts again.
  class NavClock {
    constructor() { this.floor = null; this.lastT = null; }
    // receivedS: ground-station time the report arrived; tMs: its t_ms.
    observe(receivedS, tMs) {
      if (this.lastT !== null && tMs < this.lastT - 1000) this.floor = null;
      this.lastT = tMs;
      const d = receivedS - tMs / 1000;
      if (this.floor === null || d < this.floor) this.floor = d;
    }
    // Age of a report at ground-station time nowS (s), without the smallest delay.
    age(nowS, tMs) { return this.floor === null ? 0 : Math.max(0, nowS - tMs / 1000 - this.floor); }
  }

  // n: {pn, pe, vn, ve}; rollDeg: the latest bank angle (+ = right);
  // ageS: from NavClock.age. Returns {pn, pe, age, stale}.
  function project(n, rollDeg, ageS) {
    if (!(ageS > 0) || !isFinite(n.vn) || !isFinite(n.ve)) return { pn: n.pn, pe: n.pe, age: ageS || 0, stale: false };
    if (ageS > MAX_AGE_S) return { pn: n.pn, pe: n.pe, age: ageS, stale: true };
    const v = Math.hypot(n.vn, n.ve);
    const bank = isFinite(rollDeg) ? Math.max(-60, Math.min(60, rollDeg)) * D2R : 0;
    const w = v > 3 ? G * Math.tan(bank) / v : 0;   // rad/s, + = turning right (north towards east)
    let dn, de;
    if (Math.abs(w) < 1e-3) { dn = n.vn * ageS; de = n.ve * ageS; }
    else {
      const th = w * ageS, s = Math.sin(th) / w, c = (1 - Math.cos(th)) / w;
      dn = n.vn * s - n.ve * c;
      de = n.vn * c + n.ve * s;
    }
    return { pn: n.pn + dn, pe: n.pe + de, age: ageS, stale: false };
  }

  const api = { NavClock, project, MAX_AGE_S };
  if (typeof window !== "undefined") window.NavProject = api;
  if (typeof module !== "undefined") module.exports = api;
})();
