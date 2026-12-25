/* AircraftControl telemetry protocol, JavaScript side.
 * Mirrors ground/protocol.py and firmware/.../link/telemetry.cpp
 * (docs/telemetry-protocol.md). Used by the in-browser simulator link. */
"use strict";
(function () {
  const FIELDS = {
    ATT: ["t_ms", "roll", "pitch", "yaw", "roll_sp", "pitch_sp", "p_dps", "q_dps", "r_dps"],
    IMU: ["t_ms", "ax", "ay", "az", "gx", "gy", "gz", "imu_ok", "vib"],
    ALT: ["t_ms", "alt", "alt_sp", "agl", "vz", "airspeed", "range_m", "range_valid"],
    SEN: ["t_ms", "baro_pa", "baro_temp_c", "baro_ok", "range_ok", "diff_pa", "airspeed_ok", "battery_ok", "imu_ok"],
    OUT: ["t_ms", "armed", "throttle", "ail_l", "ail_r", "elev", "rud", "us_ail_l", "us_ail_r", "us_elev", "us_rud", "us_esc"],
    SYS: ["t_ms", "phase", "mission", "mission_select", "armed", "airborne", "calibrated", "faults", "batt_v",
      "batt_warn_v", "batt_crit_v", "loop_ms", "rc_ok", "gcs_manual", "cpu_pct", "batt_a", "psave"],
    RC: ["t_ms", "rc_ok", "ch1", "ch2", "ch3", "ch4", "ch5", "ch6"],
    CAL: ["t_ms", "mask", "done", "p_trim", "p_thr", "p_roll", "p_pitch", "test", "trim_roll", "trim_pitch",
      "thr_cruise", "roll_eff", "pitch_eff", "roll_ratio", "pitch_ratio", "p_speed", "speed_best"],
    SPD: ["t_ms", "n", "power_measured", "objective", "cruise_speed", "v1", "p1", "v2", "p2", "v3", "p3", "v4", "p4", "v5", "p5"],
    TKO: ["t_ms", "vs", "v1", "vr", "v2", "accel0", "d_req", "runway", "rwy_ok", 
      "v_roll", "dist", "gear", "gear_pos", "td_vz", "fbw", "fbw_stab", "a_ratio"],
    RED: ["t_ms", "imu_act", "imu1_ok", "imu2_ok", "imu_dis", "gyro_diff", "baro_src", "baro1_ok", "baro2_ok", "as_src",
      "mag_act", "mag1_ok", "mag2_ok", "mag1_n", "mag2_n", "mag_hdg", "hdg_diff", "mag_dis", "magcal", "magcal_pct", "magmot", "magmot_pct"],
    NAV: ["t_ms", "mode", "pn", "pe", "vn", "ve", "wn", "we", "va", "vio_hdg_off", "vio_scale",
      "pos_sd", "vio_h", "features", "vio_st", "vio_age_ms", "rejects"],
    PI: ["t_ms", "alive", "vio_req", "cpu_pct", "temp_c", "freq_mhz", "lag_ms", "dropped",
      "blade_pct", "recording", "throttled", "mode", "look_ms", "look_due_ms", "video_ms"],
    LNK: ["t_ms", "tier", "rssi", "loss", "lr", "ftm_run", "frames", "period_ms", "reason", "valid_pct",
      "scatter", "range", "range_src", "range_age_ms", "bw", "bw_reason", "bw_sw", "dl_st", "dl_n", "dl_e",
      "dl_sd", "dl_r0", "dl_cands", "dl_clusters", "dl_lead", "dl_rechecks", "reach", "reach_range", "reach_st"],
    DFT: ["t_ms", "ok", "n", "e", "major", "minor", "ang", "mirror", "bias", "used", "locked", "check"],
    RDY: ["t_ms", "stage", "unmet", "skipped", "left_s", "pi_pwr", "pi_hold_s"],
    FPL: ["t_ms", "st", "n", "laps", "crc", "cur", "lap", "stage", "togo", "tn", "te", "alt", "left", "why"],
    NFZ: ["t_ms", "st", "n", "crc", "act", "which", "near"],
    RWY: ["t_ms", "src", "known", "ok", "wait", "stage", "n", "e", "hdg", "off", "togo"],
    ECO: ["t_ms", "st", "v", "sd", "target", "floor", "best", "known", "a0", "slope", "p0", "p1", "p2"],
    GLD: ["t_ms", "src", "active", "have", "need", "ld", "len", "n", "e", "hdg", "v"],
    EVT: ["t_ms", "level", "text"],
    ACK: ["cmd", "ok", "text"],
    GPS: ["t_ms", "fix", "sats", "lat", "lon", "alt_msl", "gs", "track"],
    ESC: ["t_ms", "rpm", "current_a", "temp_c", "esc_v"],
    OBS: ["t_ms", "cls", "conf", "bearing", "elev", "dist_m", "top", "width"],
    CAM: ["t_ms", "recording", "photos", "free_mb"],
  };
  const STRINGS = new Set(["phase", "text", "cmd", "cls"]);

  function checksum(body) {
    let c = 0;
    for (let i = 0; i < body.length; i++) c ^= body.charCodeAt(i) & 0xff;
    return c;
  }
  function frame(type, ...fields) {
    const body = [type, ...fields.map((f) => String(f).replace(/[,*$]/g, ";").replace(/[\r\n]/g, " "))].join(",");
    return "$" + body + "*" + checksum(body).toString(16).toUpperCase().padStart(2, "0") + "\r\n";
  }
  function parseLine(raw) {
    const line = raw.replace(/[\r\n]+$/, "");
    if (line[0] !== "$") return ["console", line];
    const star = line.lastIndexOf("*");
    if (star < 2 || line.length < star + 3) throw new Error("missing checksum");
    const body = line.slice(1, star);
    if (checksum(body) !== parseInt(line.slice(star + 1, star + 3), 16)) throw new Error("checksum mismatch");
    const parts = body.split(",");
    const type = parts[0], names = FIELDS[type];
    if (!names) return [type, { raw: parts.slice(1) }];
    if (parts.length - 1 !== names.length) throw new Error(`${type}: ${parts.length - 1} fields, expected ${names.length}`);
    const out = {};
    names.forEach((n, i) => {
      const v = parts[i + 1];
      out[n] = STRINGS.has(n) ? v : (n === "faults" || n === "throttled") ? parseInt(v, 16) : v === "nan" ? NaN : parseFloat(v);
    });
    return [type, out];
  }
  const clamp = (v, a, b) => Math.max(a, Math.min(b, +v));
  window.Protocol = {
    FIELDS, frame, parseLine, checksum,
    heartbeat: (seq) => frame("HB", seq >>> 0),
    manual: (en, r, p, y, t) => frame("MAN", en ? 1 : 0, Math.round(clamp(r, -1, 1) * 1000),
      Math.round(clamp(p, -1, 1) * 1000), Math.round(clamp(y, -1, 1) * 1000), Math.round(clamp(t, 0, 1) * 1000)),
    command: (text) => frame("CMD", String(text).trim()),
  };
})();
