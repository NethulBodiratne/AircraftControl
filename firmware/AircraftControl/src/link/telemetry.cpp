// telemetry.cpp - see telemetry.h and docs/telemetry-protocol.md.
#include "telemetry.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "../core/events.h"

namespace tlm {

namespace {
const float kRadToDeg = 57.2957795f;

int hexVal(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

// Splits "a,b,c" in place. Returns the number of fields.
int splitFields(char* s, char* fields[], int maxFields) {
  int n = 0;
  fields[n++] = s;
  for (char* p = s; *p && n < maxFields; ++p) {
    if (*p == ',') {
      *p = '\0';
      fields[n++] = p + 1;
    }
  }
  return n;
}

bool toFloat(const char* s, float lo, float hi, float& out) {
  if (!*s) return false;
  char* end = nullptr;
  const double v = strtod(s, &end);
  if (end == s || *end != '\0') return false;
  if (!(v >= static_cast<double>(lo) && v <= static_cast<double>(hi))) return false;  // also rejects NaN
  out = static_cast<float>(v);
  return true;
}
}  // namespace

uint8_t checksum(const char* s, size_t n) {
  uint8_t c = 0;
  for (size_t i = 0; i < n; ++i) c ^= static_cast<uint8_t>(s[i]);
  return c;
}

// ---------------------------------------------------------------------------
FrameWriter::FrameWriter(char* buf, size_t cap)
    : buf_(buf), cap_(cap), len_(0), ok_(cap > 8), first_(true) {}

void FrameWriter::put(char c) {
  // Keep room for "*HH\r\n" + NUL.
  if (len_ + 6 >= cap_) {
    ok_ = false;
    return;
  }
  buf_[len_++] = c;
}

void FrameWriter::sep() {
  if (!first_) put(',');
  first_ = false;
}

void FrameWriter::begin(const char* type) {
  len_ = 0;
  ok_ = cap_ > 8;
  first_ = true;
  put('$');
  for (const char* p = type; *p; ++p) put(*p);
  first_ = false;
}

void FrameWriter::addUInt(uint32_t v) {
  sep();
  char tmp[11];
  int n = 0;
  do {
    tmp[n++] = static_cast<char>('0' + v % 10);
    v /= 10;
  } while (v && n < 10);
  while (n) put(tmp[--n]);
}

void FrameWriter::addInt(int32_t v) {
  if (v < 0) {
    sep();
    put('-');
    first_ = true;  // the digits follow without another comma
    addUInt(static_cast<uint32_t>(-(v + 1)) + 1u);
  } else {
    addUInt(static_cast<uint32_t>(v));
  }
}

void FrameWriter::addFloat(float v, uint8_t decimals) {
  // Hand-written so it also works on AVR, whose printf has no %f.
  if (!isfinite(v)) {
    addStr("nan");
    return;
  }
  if (decimals > 4) decimals = 4;
  uint32_t scale = 1;
  for (uint8_t i = 0; i < decimals; ++i) scale *= 10;
  const float limit = 2.0e9f / static_cast<float>(scale);
  if (v > limit) v = limit;
  if (v < -limit) v = -limit;
  const bool neg = v < 0.0f;
  const uint32_t scaled =
      static_cast<uint32_t>(fabsf(v) * static_cast<float>(scale) + 0.5f);
  const uint32_t whole = scaled / scale;
  const uint32_t frac = scaled % scale;
  sep();
  if (neg && scaled != 0) put('-');
  first_ = true;
  addUInt(whole);
  if (decimals) {
    put('.');
    uint32_t div = scale / 10;
    while (div) {
      put(static_cast<char>('0' + (frac / div) % 10));
      div /= 10;
    }
  }
}

void FrameWriter::addHex(uint32_t v) {
  sep();
  static const char kHex[] = "0123456789ABCDEF";
  bool started = false;
  for (int shift = 28; shift >= 0; shift -= 4) {
    const uint8_t nib = (v >> shift) & 0xF;
    if (nib || started || shift == 0) {
      put(kHex[nib]);
      started = true;
    }
  }
}

void FrameWriter::addStr(const char* s) {
  sep();
  for (const char* p = s; *p; ++p) {
    char c = *p;
    if (c == ',' || c == '*' || c == '$') c = ';';
    if (c == '\r' || c == '\n') c = ' ';
    put(c);
  }
}

void FrameWriter::beginPlain() {
  len_ = 0;
  ok_ = cap_ > 8;
  first_ = true;
}

size_t FrameWriter::finishPlain() {
  if (!ok_) return 0;
  buf_[len_] = '\0';
  return len_;
}

size_t FrameWriter::finish() {
  if (!ok_) return 0;
  const uint8_t cs = checksum(buf_ + 1, len_ - 1);
  static const char kHex[] = "0123456789ABCDEF";
  buf_[len_++] = '*';
  buf_[len_++] = kHex[cs >> 4];
  buf_[len_++] = kHex[cs & 0xF];
  buf_[len_++] = '\r';
  buf_[len_++] = '\n';
  buf_[len_] = '\0';
  return len_;
}

// ---------------------------------------------------------------------------
// Flight log
// ---------------------------------------------------------------------------
const char kLogHeader[] =
    "t_ms,phase,armed,roll,pitch,yaw,roll_sp,pitch_sp,alt,alt_sp,agl,vz,"
    "airspeed,batt_v,throttle,us_ail_l,us_ail_r,us_elev,us_rud,us_esc,"
    "faults_hex,loop_ms";

size_t encodeLogLine(char* buf, size_t cap, const FcStatus& s, const FcOutputs& out) {
  FrameWriter w(buf, cap);
  w.beginPlain();
  w.addUInt(s.time_ms);
  w.addStr(fc::phaseName(s.phase));
  w.addUInt(out.armed);
  w.addFloat(s.roll_deg, 1);
  w.addFloat(s.pitch_deg, 1);
  w.addFloat(s.yaw_deg, 1);
  w.addFloat(s.roll_sp_deg, 1);
  w.addFloat(s.pitch_sp_deg, 1);
  w.addFloat(s.altitude_m, 2);
  w.addFloat(s.altitude_sp_m, 1);
  w.addFloat(s.agl_m, 2);
  w.addFloat(s.climb_rate_mps, 2);
  w.addFloat(s.airspeed_mps, 1);
  w.addFloat(s.battery_v, 2);
  w.addFloat(s.throttle, 2);
  for (int i = 0; i < 5; ++i) w.addUInt(out.servo_us[i]);
  w.addHex(s.faults);
  w.addFloat(s.loop_dt_ms, 2);
  return w.finishPlain();
}

size_t encodeLogEvent(char* buf, size_t cap, uint32_t t_ms, const char* text, const char* word, float value) {
  FrameWriter w(buf, cap);
  w.beginPlain();
  w.addStr("#EVENT");
  w.addUInt(t_ms);
  // "text value" in one field, as before: the text, a space, then the value.
  w.addStr(text);
  w.first_ = true;
  w.put(' ');
  if (word) {
    for (const char* p = word; *p; ++p) w.put(*p == ',' ? ';' : *p);
  } else {
    w.addFloat(value, 3);
  }
  return w.finishPlain();
}

// ---------------------------------------------------------------------------
// Encoders. Field lists must match docs/telemetry-protocol.md and
// ground/protocol.py.
// ---------------------------------------------------------------------------
size_t encodeAtt(char* buf, size_t cap, const FcStatus& s, const FcSensorFrame& f) {
  FrameWriter w(buf, cap);
  w.begin("ATT");
  w.addUInt(s.time_ms);
  w.addFloat(s.roll_deg, 1);
  w.addFloat(s.pitch_deg, 1);
  w.addFloat(s.yaw_deg, 1);
  w.addFloat(s.roll_sp_deg, 1);
  w.addFloat(s.pitch_sp_deg, 1);
  w.addFloat(f.gyro[0] * kRadToDeg, 1);
  w.addFloat(f.gyro[1] * kRadToDeg, 1);
  w.addFloat(f.gyro[2] * kRadToDeg, 1);
  return w.finish();
}

size_t encodeImu(char* buf, size_t cap, const FcStatus& s, const FcSensorFrame& f, float vib) {
  FrameWriter w(buf, cap);
  w.begin("IMU");
  w.addUInt(s.time_ms);
  for (int i = 0; i < 3; ++i) w.addFloat(f.accel[i], 2);
  for (int i = 0; i < 3; ++i) w.addFloat(f.gyro[i], 3);
  w.addUInt(f.imu_ok);
  w.addFloat(vib, 2);
  return w.finish();
}

size_t encodeAlt(char* buf, size_t cap, const FcStatus& s, const FcSensorFrame& f) {
  FrameWriter w(buf, cap);
  w.begin("ALT");
  w.addUInt(s.time_ms);
  w.addFloat(s.altitude_m, 2);
  w.addFloat(s.altitude_sp_m, 1);
  w.addFloat(s.agl_m, 2);
  w.addFloat(s.climb_rate_mps, 2);
  w.addFloat(s.airspeed_mps, 1);
  w.addFloat(f.range_m, 2);
  w.addUInt(f.range_ok && f.range_in_limits ? 1 : 0);
  return w.finish();
}

size_t encodeSen(char* buf, size_t cap, const FcStatus& s, const FcSensorFrame& f) {
  FrameWriter w(buf, cap);
  w.begin("SEN");
  w.addUInt(s.time_ms);
  w.addFloat(f.baro_pressure_pa, 1);
  w.addFloat(f.baro_temp_c, 1);
  w.addUInt(f.baro_ok);
  w.addUInt(f.range_ok);
  w.addFloat(f.diff_pressure_pa, 1);
  w.addUInt(f.airspeed_ok);
  w.addUInt(f.battery_ok);
  w.addUInt(f.imu_ok);
  return w.finish();
}

size_t encodeOut(char* buf, size_t cap, const FcStatus& s, const FcOutputs& o) {
  FrameWriter w(buf, cap);
  w.begin("OUT");
  w.addUInt(s.time_ms);
  w.addUInt(o.armed);
  w.addFloat(o.throttle, 3);
  w.addFloat(o.aileron_left_deg, 1);
  w.addFloat(o.aileron_right_deg, 1);
  w.addFloat(o.elevator_deg, 1);
  w.addFloat(o.rudder_deg, 1);
  for (int i = 0; i < 5; ++i) w.addUInt(o.servo_us[i]);
  return w.finish();
}

size_t encodeSys(char* buf, size_t cap, const FcStatus& s, const FcOutputs& o,
                 const FcSensorFrame& f, const LinkInfo& li) {
  FrameWriter w(buf, cap);
  w.begin("SYS");
  w.addUInt(s.time_ms);
  w.addStr(fc::phaseName(s.phase));
  w.addUInt(s.mission);
  w.addUInt(f.mission_select);
  w.addUInt(o.armed);
  w.addUInt(s.airborne);
  w.addUInt(s.calibrated);
  w.addHex(s.faults);
  w.addFloat(s.battery_v, 2);
  w.addFloat(li.batt_warn_v, 2);
  w.addFloat(li.batt_crit_v, 2);
  w.addFloat(s.loop_dt_ms, 2);
  w.addUInt(f.rc_ok);
  w.addUInt(li.gcs_manual);
  w.addFloat(li.cpu_pct, 0);
  w.addFloat(f.current_ok ? f.battery_a : -1.0f, 2);
  w.addUInt(li.power_save);
  return w.finish();
}

size_t encodeRc(char* buf, size_t cap, const FcStatus& s, const FcSensorFrame& f) {
  FrameWriter w(buf, cap);
  w.begin("RC");
  w.addUInt(s.time_ms);
  w.addUInt(f.rc_ok);
  for (int i = 0; i < FC_RC_CHANNELS; ++i) w.addUInt(f.rc_us[i]);
  return w.finish();
}

size_t encodeCal(char* buf, size_t cap, const FcStatus& s, const fc::CalStatus& c) {
  FrameWriter w(buf, cap);
  w.begin("CAL");
  w.addUInt(s.time_ms);
  w.addUInt(c.mask);
  w.addUInt(c.done);
  for (int i = 0; i < 4; ++i) w.addUInt(c.progress[i]);
  w.addUInt(c.test);
  w.addFloat(c.trim_roll, 3);
  w.addFloat(c.trim_pitch, 3);
  w.addFloat(c.thr_cruise, 3);
  w.addFloat(c.roll_eff, 2);
  w.addFloat(c.pitch_eff, 2);
  w.addFloat(c.roll_ratio, 2);
  w.addFloat(c.pitch_ratio, 2);
  w.addUInt(c.progress[4]);
  w.addFloat(c.speed_best, 1);
  return w.finish();
}

size_t encodeSpd(char* buf, size_t cap, const FcStatus& s, const fc::CalStatus& c,
                 float cruiseObj, float cruiseSpeed) {
  FrameWriter w(buf, cap);
  w.begin("SPD");
  w.addUInt(s.time_ms);
  w.addUInt(c.speed_n);
  w.addUInt(c.power_measured);
  w.addUInt(cruiseObj > 0.5f ? 1 : 0);
  w.addFloat(cruiseSpeed, 1);
  for (int i = 0; i < fc::kSpdPts; ++i) {
    w.addFloat(c.spd_v[i], 1);
    w.addFloat(c.spd_p[i], 1);
  }
  return w.finish();
}

size_t encodeRed(char* buf, size_t cap, const FcStatus& s,
                 const fc::RedundancyStatus& r, float asSrc) {
  FrameWriter w(buf, cap);
  w.begin("RED");
  w.addUInt(s.time_ms);
  w.addUInt(r.imu_active);
  w.addUInt(r.imu1_ok);
  w.addUInt(r.imu2_ok ? 1 : (r.imu2_present ? 0 : 2));   // 2 = not fitted
  w.addUInt(r.imu_disagree);
  w.addFloat(r.gyro_diff_dps, 1);
  w.addUInt(r.baro_src);
  w.addUInt(r.baro1_ok);
  w.addUInt(r.baro2_ok ? 1 : (r.baro2_present ? 0 : 2));
  w.addUInt(asSrc > 0.5f ? 1 : 0);
  w.addUInt(r.mag_active);
  w.addUInt(r.mag1_ok);
  w.addUInt(r.mag2_ok);
  w.addFloat(r.mag1_norm, 2);
  w.addFloat(r.mag2_norm, 2);
  w.addFloat(r.mag_hdg_deg, 1);
  w.addFloat(r.mag_hdg_diff_deg, 1);
  w.addUInt(r.mag_disagree);
  w.addUInt(r.magcal);
  w.addUInt(r.magcal_pct);
  w.addUInt(r.magmot);
  w.addUInt(r.magmot_pct);
  return w.finish();
}

size_t encodeTko(char* buf, size_t cap, const FcStatus& s,
                 const fc::FlightController::TakeoffInfo& t, float runwayM,
                 float fbwMode) {
  FrameWriter w(buf, cap);
  w.begin("TKO");
  w.addUInt(s.time_ms);
  w.addFloat(t.speeds.vs, 1);
  w.addFloat(t.speeds.v1, 1);
  w.addFloat(t.speeds.vr, 1);
  w.addFloat(t.speeds.v2, 1);
  w.addFloat(t.speeds.accel0, 1);
  w.addFloat(t.speeds.distRequired > 999.0f ? 999.0f : t.speeds.distRequired, 1);
  w.addFloat(runwayM, 1);
  w.addUInt(t.speeds.runwayOk ? 1 : 0);
  w.addFloat(t.rollSpeed, 1);
  w.addFloat(t.rollDist, 1);
  w.addUInt(t.gear);
  w.addUInt(t.gearPos);
  w.addFloat(t.touchdownVz, 2);
  w.addUInt(fbwMode > 0.5f ? 1 : 0);
  w.addUInt(t.fbwStab);
  w.addFloat(t.accelRatio, 2);
  return w.finish();
}

#if FC_NAV
size_t encodeNav(char* buf, size_t cap, const FcStatus& s, const fc::NavOutput& n) {
  FrameWriter w(buf, cap);
  w.begin("NAV");
  w.addUInt(s.time_ms);
  w.addUInt(n.mode);
  w.addFloat(n.pN, 1);
  w.addFloat(n.pE, 1);
  w.addFloat(n.vN, 1);
  w.addFloat(n.vE, 1);
  w.addFloat(n.wN, 1);
  w.addFloat(n.wE, 1);
  w.addFloat(n.va, 1);
  w.addFloat(n.a * 57.29578f, 1);
  w.addFloat(n.s, 3);
  w.addFloat(n.posSd > 9999.0f ? 9999.0f : n.posSd, 1);
  w.addFloat(n.heightOk ? n.height : NAN, 1);
  w.addUInt(n.features);
  w.addUInt(n.vioStatus);
  w.addUInt(n.vioAgeMs > 99999u ? 99999u : n.vioAgeMs);
  w.addUInt(n.rejects);
  return w.finish();
}
#endif

size_t encodePi(char* buf, size_t cap, const FcStatus& s, const pilink::Health& h, bool alive,
                uint8_t vioReq) {
  FrameWriter w(buf, cap);
  w.begin("PI");
  w.addUInt(s.time_ms);
  w.addUInt(alive ? 1 : 0);
  w.addUInt(vioReq);
  w.addUInt(h.cpu_pct);
  w.addInt(h.temp_c);
  w.addUInt(h.freq_mhz);
  w.addUInt(h.lag_ms);
  w.addUInt(h.dropped);
  w.addUInt(h.blade_pct);
  w.addUInt(h.recording);
  w.addHex(h.throttled);
  w.addUInt(h.mode);
  w.addUInt(h.look_ms);
  w.addUInt(h.look_due_ms);
  w.addUInt(h.video_ms);
  return w.finish();
}

size_t encodeRdy(char* buf, size_t cap, const FcStatus& s, const RdyInfo& r) {
  FrameWriter w(buf, cap);
  w.begin("RDY");
  w.addUInt(s.time_ms);
  w.addUInt(r.stage);
  w.addUInt(r.unmet);
  w.addUInt(r.skipped);
  w.addFloat(r.leftS, 1);
  w.addUInt(r.piPower);
  w.addUInt(r.piHoldS);
  return w.finish();
}

size_t encodeEvt(char* buf, size_t cap, uint32_t timeMs, uint8_t level,
                 const char* text) {
  FrameWriter w(buf, cap);
  w.begin("EVT");
  w.addUInt(timeMs);
  w.addUInt(level);
  w.addStr(text);
  return w.finish();
}

size_t encodeLnk(char* buf, size_t cap, const FcStatus& s, const LnkInfo& l) {
  FrameWriter w(buf, cap);
  w.begin("LNK");
  w.addUInt(s.time_ms);
  w.addUInt(l.tier);
  w.addInt(l.rssi);
  w.addFloat(l.lossPct, 0);
  w.addUInt(l.longRange);
  w.addUInt(l.ftmRun);
  w.addUInt(l.ftmFrames);
  w.addUInt(l.ftmPeriodMs);
  w.addUInt(l.ftmReason);
  w.addFloat(l.ftmValidPct, 0);
  w.addFloat(l.ftmScatter, 2);
  w.addFloat(l.range, 1);
  w.addUInt(l.rangeSrc);
  w.addUInt(l.rangeAgeMs > 99999u ? 99999u : l.rangeAgeMs);
  w.addUInt(l.bw);
  w.addUInt(l.bwReason);
  w.addUInt(l.bwSwitching);
  w.addUInt(l.dlState);
  w.addFloat(l.dlN, 0);   // whole metres: keeps the widest line inside kMaxLine
  w.addFloat(l.dlE, 0);
  w.addFloat(l.dlSd, 0);
  w.addFloat(l.dlR0, 0);
  w.addUInt(l.dlCands);
  w.addUInt(l.dlClusters);
  w.addFloat(l.dlLeadPct, 0);
  w.addUInt(l.dlRechecks);
  w.addFloat(l.reach, 0);
  w.addFloat(l.reachRange, 0);
  w.addUInt(l.reachState | (l.dlCheck ? 4u : 0u));  // (one field: the widest line has no room for another)
  return w.finish();
}

size_t encodeDlc(char* buf, size_t cap, const FcStatus& s, const DlcInfo& d) {
  FrameWriter w(buf, cap);
  w.begin("DLC");
  w.addUInt(s.time_ms);
  const int n = d.n > kDlcMax ? kDlcMax : d.n;
  w.addUInt(static_cast<uint32_t>(n));
  for (int i = 0; i < n; ++i) {
    w.addFloat(d.cN[i], 0);
    w.addFloat(d.cE[i], 0);
    w.addUInt(d.wPct[i]);
  }
  return w.finish();
}

size_t encodeRng(char* buf, size_t cap, const FcStatus& s, const RngInfo& d) {
  FrameWriter w(buf, cap);
  w.begin("RNG");
  w.addUInt(s.time_ms);
  const int n = d.n > kRngMax ? kRngMax : d.n;
  w.addUInt(static_cast<uint32_t>(n));
  for (int i = 0; i < n; ++i) {
    w.addUInt(d.seq[i]);
    w.addUInt(d.code[i]);
    w.addFloat(d.cN[i], 0);
    w.addFloat(d.cE[i], 0);
    w.addFloat(d.r[i], 1);
    w.addFloat(d.lo[i], 0);
    w.addFloat(d.hi[i], 0);
  }
  return w.finish();
}

size_t encodeDft(char* buf, size_t cap, const FcStatus& s, const DftInfo& d) {
  FrameWriter w(buf, cap);
  w.begin("DFT");
  w.addUInt(s.time_ms);
  w.addUInt(d.ok);
  w.addFloat(d.n, 1);
  w.addFloat(d.e, 1);
  w.addFloat(d.major, 1);
  w.addFloat(d.minor, 1);
  w.addFloat(d.angDeg, 0);
  w.addFloat(d.mirror, 0);
  w.addFloat(d.bias, 1);
  w.addUInt(d.used);
  w.addUInt(d.locked);
  w.addUInt(d.check);
  return w.finish();
}

#if FC_NAV
size_t encodeGld(char* buf, size_t cap, const FcStatus& s, const fc::FlightController& f) {
  const fc::FlightController::GlideInfo& g = f.glideInfo();
  FrameWriter w(buf, cap);
  w.begin("GLD");
  w.addUInt(s.time_ms);
  w.addUInt(g.src);
  w.addUInt(g.active);
  w.addFloat(g.have, 1);
  w.addFloat(g.need, 1);
  w.addFloat(g.ld, 1);
  w.addFloat(g.len, 0);
  w.addFloat(g.src ? g.path.n : 0.0f, 0);
  w.addFloat(g.src ? g.path.e : 0.0f, 0);
  w.addFloat(g.src ? g.path.hdg * kRadToDeg : 0.0f, 0);
  w.addFloat(f.params().glide_speed_mps, 1);
  return w.finish();
}

size_t encodeGlp(char* buf, size_t cap, const FcStatus& s, const fc::FlightController& f) {
  const fc::FlightController::GlideInfo& g = f.glideInfo();
  if (!g.src || g.active >= 3) return 0;  // on the last turn and final: GLD says enough
  const fc::glide::Path& p = g.path;
  FrameWriter w(buf, cap);
  w.begin("GLP");
  w.addUInt(s.time_ms);
  w.addUInt(10);
  const float r = sqrtf((p.t1N - p.c1N) * (p.t1N - p.c1N) + (p.t1E - p.c1E) * (p.t1E - p.c1E));
  for (int k = 0; k < 10; ++k) {
    float n = p.n, e = p.e;
    if (k < 9) {
      const bool one = k < 4;
      const float side = one ? p.s1 : p.s2, back = one ? p.a1 * static_cast<float>(3 - k) / 3.0f
                                                       : -(p.a2 > 6.2832f ? 6.2832f : p.a2) * static_cast<float>(k - 4) / 4.0f;
      const float dir = p.psi - side * back;
      n = (one ? p.c1N : p.c2N) + side * r * sinf(dir);
      e = (one ? p.c1E : p.c2E) - side * r * cosf(dir);
    }
    w.addFloat(n, 0);
    w.addFloat(e, 0);
  }
  return w.finish();
}

size_t encodeRwy(char* buf, size_t cap, const FcStatus& s, const fc::FlightController::RunwayInfo& r) {
  FrameWriter w(buf, cap);
  w.begin("RWY");
  w.addUInt(s.time_ms);
  w.addUInt(r.src);
  w.addUInt(r.known);
  w.addUInt(r.ok);
  w.addUInt(r.waiting);
  w.addUInt(r.stage);
  w.addFloat(r.n, 1);
  w.addFloat(r.e, 1);
  w.addFloat(r.hdg * kRadToDeg, 1);
  w.addFloat(r.off, 1);
  w.addFloat(r.togo, 0);
  return w.finish();
}

size_t encodeFpl(char* buf, size_t cap, const FcStatus& s, const fc::FlightController::PlanInfo& p) {
  FrameWriter w(buf, cap);
  w.begin("FPL");
  w.addUInt(s.time_ms);
  w.addUInt(p.state);
  w.addUInt(p.n);
  w.addUInt(p.laps);
  w.addUInt(p.crc);
  w.addUInt(p.cur);
  w.addUInt(p.lap);
  w.addUInt(p.stage);
  w.addFloat(p.togo, 0);
  w.addFloat(p.tN, 0);
  w.addFloat(p.tE, 0);
  w.addFloat(p.alt, 0);
  w.addFloat(p.left, 1);
  w.addUInt(p.why);
  return w.finish();
}

size_t encodeNfz(char* buf, size_t cap, const FcStatus& s, const fc::FlightController::NoFlyInfo& z) {
  FrameWriter w(buf, cap);
  w.begin("NFZ");
  w.addUInt(s.time_ms);
  w.addUInt(z.state);
  w.addUInt(z.n);
  w.addUInt(z.crc);
  w.addUInt(z.act);
  w.addUInt(z.which);
  w.addFloat(z.near, 0);
  return w.finish();
}

size_t encodeEco(char* buf, size_t cap, const FcStatus& s, const fc::FlightController& f) {
  const fc::EcoSpeed& e = f.eco();
  const fc::EcoLearned& l = e.learned();
  FrameWriter w(buf, cap);
  w.begin("ECO");
  w.addUInt(s.time_ms);
  w.addUInt(f.ecoState());
  w.addFloat(e.speed(), 1);
  w.addFloat(e.speedSd() < 99.0f ? e.speedSd() : 99.0f, 1);
  w.addFloat(e.target(), 1);
  w.addFloat(e.floorSpeed(), 1);
  w.addFloat(e.best(), 1);
  w.addUInt((l.aKnown ? 1 : 0) + (l.pKnown ? 2 : 0));
  w.addFloat(l.a0 * kRadToDeg, 1);
  w.addFloat(l.slope * kRadToDeg, 1);
  for (int i = 0; i < 3; ++i) w.addFloat(l.p[i], 2);
  return w.finish();
}

bool runwayCommand(fc::FlightController& f, const char* a, const char* b, const char* c, const char* d) {
  if (a && !strcmp(a, "here")) {
    f.setRunwayHere();
    return true;
  }
  float n, e, h;
  if (!a || !b || !c || !toFloat(a, -1000.0f, 1000.0f, n) || !toFloat(b, -1000.0f, 1000.0f, e) || !toFloat(c, -360.0f, 360.0f, h)) return false;
  return f.setRunway(n, e, h / kRadToDeg, d && !strcmp(d, "ok"));
}
#endif

size_t encodeAck(char* buf, size_t cap, const char* cmd, bool ok, const char* text) {
  FrameWriter w(buf, cap);
  w.begin("ACK");
  w.addStr(cmd);
  w.addUInt(ok ? 1 : 0);
  w.addStr(text);
  return w.finish();
}

// ---------------------------------------------------------------------------
Scheduler::Scheduler() {
  for (int i = 0; i < MSG_COUNT; ++i) next_[i] = 0;
  setProfile(PROFILE_RADIO);
}

void Scheduler::setProfile(Profile p) {
  // 0 = not sent in this profile.
  //                              SYS  ATT  ALT  OUT  IMU   RC   SEN   CAL   SPD   RED   TKO   NAV    PI   LNK   DLC   RNG   DFT   RDY   RWY   GLD   GLP   FPL   NFZ   ECO
  static const uint16_t radio[] = {500, 100, 200, 200, 200, 500, 1000, 1000, 2000, 1000, 1000,  500, 1000, 1000, 2000,  500, 2000,  500, 1000, 1000, 2000, 1000, 1000, 1000};
  static const uint16_t usb[]   = {250,  40, 100, 100,  40, 200,  500,  500, 1000,  500,  500,  100,  500,  500, 1000,  250, 1000,  250,  500,  500,  500,  500,  500,  500};
  static const uint16_t save[]  = {1000, 250, 500, 1000, 2000, 2000, 4000, 4000, 4000, 4000, 4000, 2000, 4000, 2000,    0, 2000,    0, 2000, 2000, 4000,    0, 1000, 2000, 4000};
  static const uint16_t slim[]  = {1000, 250, 500,    0,    0,    0,    0,    0,    0,    0,    0, 2000,    0, 1000,    0,    0,    0, 1000, 2000, 2000,    0, 2000, 2000,    0};
  const uint16_t* t = (p == PROFILE_USB) ? usb : (p == PROFILE_SAVE) ? save : (p == PROFILE_SLIM) ? slim : radio;
  for (int i = 0; i < MSG_COUNT; ++i) interval_[i] = t[i];
}

int Scheduler::due(uint32_t nowMs) {
  int best = -1;
  int32_t bestLate = -1;
  for (int i = 0; i < MSG_COUNT; ++i) {
    if (interval_[i] == 0) continue;  // not in this profile
    const int32_t late = static_cast<int32_t>(nowMs - next_[i]);
    // Normalise lateness by the interval so slow messages are not starved.
    if (late >= 0) {
      const int32_t score = late * 16 / (interval_[i] ? interval_[i] : 1);
      if (score > bestLate) {
        bestLate = score;
        best = i;
      }
    }
  }
  return best;
}

void Scheduler::sent(int id, uint32_t nowMs) {
  if (id < 0 || id >= MSG_COUNT) return;
  next_[id] += interval_[id];
  // If far behind (port was busy or just started), re-sync instead of bursting.
  if (static_cast<int32_t>(nowMs - next_[id]) > static_cast<int32_t>(interval_[id])) {
    next_[id] = nowMs + interval_[id];
  }
}

// ---------------------------------------------------------------------------
bool LineAssembler::feed(char c) {
  if (c == '\r') return false;
  if (c == '\n') {
    const bool ready = !overflow_ && len_ > 0;
    buf_[len_] = '\0';
    if (!ready) len_ = 0;
    overflow_ = false;
    if (ready) {
      // Caller reads line() now; reset happens on the next byte.
      len_ = 0;
      return true;
    }
    return false;
  }
  if (len_ + 1 < sizeof(buf_)) {
    buf_[len_++] = c;
    buf_[len_] = '\0';
  } else {
    overflow_ = true;
  }
  return false;
}

bool parseGcsLine(const char* line, GcsMessage& out) {
  memset(&out, 0, sizeof(out));
  out.kind = GCS_NONE;
  if (!line || line[0] != '$') return false;
  const char* star = strchr(line, '*');
  if (!star) return false;
  const size_t bodyLen = static_cast<size_t>(star - line - 1);
  if (bodyLen == 0 || bodyLen >= kMaxLine) return false;
  const int h1 = hexVal(star[1]);
  const int h2 = (h1 >= 0) ? hexVal(star[2]) : -1;
  if (h1 < 0 || h2 < 0) return false;
  if (checksum(line + 1, bodyLen) != static_cast<uint8_t>(h1 * 16 + h2)) return false;

  char body[kMaxLine];
  memcpy(body, line + 1, bodyLen);
  body[bodyLen] = '\0';

  char* fields[8];
  if (strncmp(body, "CMD,", 4) == 0) {
    // The command text may itself contain spaces but never commas.
    const char* text = body + 4;
    const size_t n = strlen(text);
    if (n == 0 || n >= sizeof(out.command)) return false;
    memcpy(out.command, text, n + 1);
    out.kind = GCS_COMMAND;
    return true;
  }
  const int nf = splitFields(body, fields, 8);
  if (strcmp(fields[0], "HB") == 0) {
    if (nf != 2) return false;
    float seq;
    if (!toFloat(fields[1], 0.0f, 4.0e9f, seq)) return false;
    out.seq = static_cast<uint32_t>(seq);
    out.kind = GCS_HEARTBEAT;
    return true;
  }
  if (strcmp(fields[0], "MAN") == 0) {
    if (nf != 6) return false;
    float en, r, p, y, t;
    if (!toFloat(fields[1], 0.0f, 1.0f, en) ||
        !toFloat(fields[2], -1000.0f, 1000.0f, r) ||
        !toFloat(fields[3], -1000.0f, 1000.0f, p) ||
        !toFloat(fields[4], -1000.0f, 1000.0f, y) ||
        !toFloat(fields[5], 0.0f, 1000.0f, t)) {
      return false;
    }
    out.manual_enable = en > 0.5f ? 1 : 0;
    out.roll = r / 1000.0f;
    out.pitch = p / 1000.0f;
    out.yaw = y / 1000.0f;
    out.throttle = t / 1000.0f;
    out.kind = GCS_MANUAL;
    return true;
  }
  return false;
}

void manualToRc(const GcsMessage& m, uint16_t rc_us[FC_RC_CHANNELS]) {
  // Channel order matches fc::RcChannel: roll, pitch, throttle, yaw, mode, aux.
  rc_us[0] = static_cast<uint16_t>(1500.0f + 500.0f * m.roll + 0.5f);
  rc_us[1] = static_cast<uint16_t>(1500.0f + 500.0f * m.pitch + 0.5f);
  rc_us[2] = static_cast<uint16_t>(1000.0f + 1000.0f * m.throttle + 0.5f);
  rc_us[3] = static_cast<uint16_t>(1500.0f + 500.0f * m.yaw + 0.5f);
  rc_us[4] = m.manual_enable ? 2000 : 1000;
  rc_us[5] = 1500;
}

// ---------------------------------------------------------------------------
GcsKind GcsLink::onLine(const char* line, uint32_t nowMs, char* cmd, size_t cmdCap) {
  GcsMessage m;
  if (!parseGcsLine(line, m)) return GCS_NONE;
  lastRxMs_ = nowMs ? nowMs : 1;  // any valid frame proves the link is alive
  if (m.kind == GCS_HEARTBEAT) hbSeq_ = m.seq;
  if (m.kind == GCS_MANUAL) {
    man_ = m;
    lastManMs_ = lastRxMs_;
    if (m.manual_enable) seen_ = true;
  } else if (m.kind == GCS_COMMAND) {
    strncpy(ackCmd_, m.command, sizeof(ackCmd_) - 1);
    ackCmd_[sizeof(ackCmd_) - 1] = '\0';
    const char* text = m.command;
    if (text[0] == '#') {  // "#17 arm yes": command id for retries
      long id = 0;
      const char* p = text + 1;
      while (*p >= '0' && *p <= '9') id = id * 10 + (*p++ - '0');
      while (*p == ' ') ++p;
      text = p;
      bool repeat = false;
      for (int i = 0; i < kIds; ++i) repeat = repeat || ids_[i] == id;
      if (cmd && cmdCap) { strncpy(cmd, text, cmdCap - 1); cmd[cmdCap - 1] = '\0'; }
      if (repeat) return GCS_COMMAND_REPEAT;
      ids_[idPos_] = id;
      idPos_ = (idPos_ + 1) % kIds;
      return GCS_COMMAND;
    }
    if (cmd && cmdCap) { strncpy(cmd, text, cmdCap - 1); cmd[cmdCap - 1] = '\0'; }
  }
  return m.kind;
}

bool GcsLink::applyToFrame(FcSensorFrame& f, uint32_t nowMs) {
  active_ = false;
  if (f.rc_ok || !seen_) return false;
  if (!heard(nowMs, kGcsLinkTimeoutMs)) return false;  // rc_ok stays 0
  GcsMessage m = man_;
  if (lastManMs_ == 0 || (nowMs - lastManMs_) >= kGcsManTimeoutMs) m.manual_enable = 0;
  manualToRc(m, f.rc_us);
  f.rc_ok = 1;
  active_ = m.manual_enable != 0;
  return active_;
}

}  // namespace tlm
