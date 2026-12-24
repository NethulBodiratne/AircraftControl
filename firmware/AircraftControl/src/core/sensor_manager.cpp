#include "sensor_manager.h"

#include <math.h>
#include <string.h>

#include "events.h"

namespace fc {

namespace {
const uint32_t kImuTimeoutMs = 100;
const uint32_t kBaroTimeoutMs = 500;
const uint32_t kMagTimeoutMs = 500;
const uint16_t kStuckSamples = 40;
const float kGyroDisagree = 0.25f;     // rad/s (14 deg/s)
const float kAccDisagree = 4.0f;       // m/s^2
const float kMagDisagree = 0.35f;      // rad (20 deg)

bool finite3(const float* v) {
  return isfinite(v[0]) && isfinite(v[1]) && isfinite(v[2]);
}
float norm3(const float* v) { return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }
bool fresh(uint32_t lastMs, uint32_t nowMs, uint32_t timeout) {
  return lastMs != 0 && (nowMs - lastMs) < timeout;
}
bool baroPlausible(float pa) { return isfinite(pa) && pa > 30000.0f && pa < 120000.0f; }

// Per-magnetometer parameters, in params.h order.
struct MagCal { float o[3], s[3], c[3]; };
MagCal magParams(const Params& p, int which) {
  MagCal m;
  if (which == 1) {
    m = {{p.mag1_ox, p.mag1_oy, p.mag1_oz}, {p.mag1_sx, p.mag1_sy, p.mag1_sz},
         {p.mag1_cx, p.mag1_cy, p.mag1_cz}};
  } else {
    m = {{p.mag2_ox, p.mag2_oy, p.mag2_oz}, {p.mag2_sx, p.mag2_sy, p.mag2_sz},
         {p.mag2_cx, p.mag2_cy, p.mag2_cz}};
  }
  return m;
}
void setMagParams(Params& p, int which, const float* o, const float* s) {
  if (which == 1) {
    p.mag1_ox = o[0]; p.mag1_oy = o[1]; p.mag1_oz = o[2];
    p.mag1_sx = s[0]; p.mag1_sy = s[1]; p.mag1_sz = s[2];
  } else {
    p.mag2_ox = o[0]; p.mag2_oy = o[1]; p.mag2_oz = o[2];
    p.mag2_sx = s[0]; p.mag2_sy = s[1]; p.mag2_sz = s[2];
  }
}
void setMagCurrent(Params& p, int which, const float* c) {
  if (which == 1) { p.mag1_cx = c[0]; p.mag1_cy = c[1]; p.mag1_cz = c[2]; }
  else { p.mag2_cx = c[0]; p.mag2_cy = c[1]; p.mag2_cz = c[2]; }
}
}  // namespace

SensorManager::SensorManager() { reset(); }

void SensorManager::reset() {
  memset(&imu1_, 0, sizeof(imu1_));
  memset(&imu2_, 0, sizeof(imu2_));
  for (int i = 0; i < 3; ++i) gyroRel_[i] = accRel_[i] = 0.0f;
  gyroDiffLp_ = accDiffLp_ = 0.0f;
  disagreeS_ = agreeS_ = 0.0f;
  active_ = 0;
  latchedBackup_ = false;
  baro1Ms_ = baro2Ms_ = 0;
  baro1Ok_ = baro2Ok_ = baro2Ever_ = false;
  baro1Pa_ = baro2Pa_ = 0.0f;
  baro1T_ = 20.0f;
  qHold_ = 0.0f;
  qValid_ = false;
  mag1Ms_ = mag2Ms_ = 0;
  mag1BadUntil_ = mag2BadUntil_ = 0;
  mag1Ok_ = mag2Ok_ = false;
  magHdg_ = 0.0f;
  magActive_ = 0;
  magDisagreeS_ = 0.0f;
  zeroUntilMs_ = 0;
  zeroSum_ = zeroSum2_ = 0.0;
  zeroStrict_ = false;
  zeroN_ = 0;
  memset(calM_, 0, sizeof(calM_));
  memset(calV_, 0, sizeof(calV_));
  memset(calMin_, 0, sizeof(calMin_));
  memset(calMax_, 0, sizeof(calMax_));
  calBins_[0] = calBins_[1] = 0;
  calN_[0] = calN_[1] = 0;
  magmotT_ = magmotThr_ = 0.0f;
  memset(m0_, 0, sizeof(m0_));
  i0_ = 0.0f;
  m0n_ = 0;
  memset(sIdm_, 0, sizeof(sIdm_));
  sI2_ = 0.0;
  memset(&st_, 0, sizeof(st_));
  evn_ = 0;
}

void SensorManager::push(int ev, float v) {
  if (evn_ < 8) {
    evq_[evn_] = ev;
    evv_[evn_] = v;
    ++evn_;
  }
}

int SensorManager::takeEvent(float* value) {
  if (evn_ == 0) return 0;
  const int ev = evq_[0];
  if (value) *value = evv_[0];
  for (int i = 1; i < evn_; ++i) {
    evq_[i - 1] = evq_[i];
    evv_[i - 1] = evv_[i];
  }
  --evn_;
  return ev;
}

uint32_t SensorManager::faultBits() const {
  uint32_t f = 0;
  if (st_.imu_active == 2) f |= FC_FAULT_IMU_BACKUP;
  if (st_.baro_src == 2) f |= FC_FAULT_BARO_BACKUP;
  if (st_.imu_disagree || st_.mag_disagree) f |= FC_FAULT_DISAGREE;
  return f;
}

// ---------------------------------------------------------------------------
// IMU
// ---------------------------------------------------------------------------
void SensorManager::updateImu(ImuState& s, const float* g, const float* a,
                              bool okFlag, bool isNew, uint32_t nowMs) {
  const bool finite = finite3(g) && finite3(a);
  // A real IMU never reports exactly the same numbers twice in a row: noise
  // changes the last bits. A run of identical samples means a frozen bus.
  if (okFlag && isNew && finite) {
    if (g[0] == s.last[0] && g[1] == s.last[1] && g[2] == s.last[2]) {
      if (s.stuck < 60000) ++s.stuck;
    } else {
      s.stuck = 0;
    }
    s.last[0] = g[0]; s.last[1] = g[1]; s.last[2] = g[2];
    // Physically impossible for this airframe: > 2000 deg/s or > 16 g.
    const bool sane = norm3(g) < 35.0f && norm3(a) < 160.0f && norm3(a) > 0.0f;
    if (sane) {
      s.lastMs = nowMs;
      s.everSeen = true;
      if (s.bad > 0) --s.bad;
    } else if (s.bad < 1000) {
      s.bad += 10;
    }
  }
  s.ok = okFlag && finite && fresh(s.lastMs, nowMs, kImuTimeoutMs) && s.bad < 30;
}

// ---------------------------------------------------------------------------
// Magnetometers
// ---------------------------------------------------------------------------
void SensorManager::correctMag(const float* raw, int which, const Params& p,
                               float amps, float* out) const {
  const MagCal m = magParams(p, which);
  for (int i = 0; i < 3; ++i) out[i] = (raw[i] - m.o[i] - m.c[i] * amps) * m.s[i];
}

// Tilt-compensated heading (rad, 0 = magnetic north, + clockwise from above).
float SensorManager::tiltHeading(const float* m, float roll, float pitch) const {
  const float cr = cosf(roll), sr = sinf(roll), cp = cosf(pitch), sp = sinf(pitch);
  const float xh = m[0] * cp + m[1] * sr * sp + m[2] * cr * sp;
  const float yh = m[1] * cr - m[2] * sr;
  return atan2f(-yh, xh);
}

// ---------------------------------------------------------------------------
// Main
// ---------------------------------------------------------------------------
void SensorManager::process(const FcSensorFrame& in, FcSensorFrame& out,
                            Params& p, uint32_t nowMs, float dt, bool airborne,
                            float roll, float pitch) {
  out = in;
  if (nowMs == 0) nowMs = 1;  // 0 means "never" in the timers

  // ---------------- IMU ----------------
  updateImu(imu1_, in.gyro, in.accel, in.imu_ok, in.imu_new, nowMs);
  updateImu(imu2_, in.gyro2, in.accel2, in.imu2_ok, in.imu2_new, nowMs);
  // A frozen IMU only counts as frozen when the other one is visibly alive
  // (a simulator or a perfectly still bench can repeat values honestly).
  bool ok1 = imu1_.ok, ok2 = imu2_.ok;
  if (imu1_.stuck >= kStuckSamples && imu2_.ok && imu2_.stuck < 5) ok1 = false;
  if (imu2_.stuck >= kStuckSamples && imu1_.ok && imu1_.stuck < 5) ok2 = false;

  if (ok1 && ok2) {
    // Learn the backup's offset while both agree, so a switch is seamless.
    float gd = 0.0f, ad = 0.0f;
    for (int i = 0; i < 3; ++i) {
      const float dg = in.gyro2[i] - in.gyro[i];
      const float da = in.accel2[i] - in.accel[i];
      gd += sqf(dg - gyroRel_[i]);
      ad += sqf(da - accRel_[i]);
      if (!st_.imu_disagree) {
        gyroRel_[i] += (dg - gyroRel_[i]) * clampf(dt * 0.2f, 0.0f, 1.0f);
        accRel_[i] += (da - accRel_[i]) * clampf(dt * 0.2f, 0.0f, 1.0f);
      }
    }
    const float k = clampf(dt * 5.0f, 0.0f, 1.0f);  // ~0.2 s smoothing
    gyroDiffLp_ += (sqrtf(gd) - gyroDiffLp_) * k;
    accDiffLp_ += (sqrtf(ad) - accDiffLp_) * k;
    const bool bad = gyroDiffLp_ > kGyroDisagree || accDiffLp_ > kAccDisagree;
    if (bad) {
      disagreeS_ += dt;
      agreeS_ = 0.0f;
    } else {
      agreeS_ += dt;
      if (agreeS_ > 2.0f) disagreeS_ = 0.0f;
    }
    if (!st_.imu_disagree && disagreeS_ > 0.75f) {
      st_.imu_disagree = 1;
      push(EV_IMU_DISAGREE, gyroDiffLp_ * kRadToDeg);
    } else if (st_.imu_disagree && agreeS_ > 5.0f) {
      st_.imu_disagree = 0;
    }
  }

  const uint8_t prev = active_;
  if (active_ == 0) {
    active_ = ok1 ? 1 : (ok2 ? 2 : 0);
  } else if (active_ == 1) {
    if (!ok1 && ok2) active_ = 2;
  } else {  // on the backup
    if (!ok2 && ok1) active_ = 1;
    else if (ok1 && !latchedBackup_) active_ = 1;
  }
  if (active_ == 2 && airborne) latchedBackup_ = true;  // never flip back in flight
  if (!airborne && ok1 && active_ == 2 && latchedBackup_ && !imu2_.ok) latchedBackup_ = false;
  if (prev != active_ && prev != 0) {
    if (active_ == 2) push(EV_IMU_BACKUP);
    else if (active_ == 1) push(EV_IMU_MAIN);
  }
  if (st_.imu2_ok && !ok2 && imu2_.everSeen) push(EV_IMU2_FAIL);

  if (active_ == 2) {
    for (int i = 0; i < 3; ++i) {
      out.gyro[i] = in.gyro2[i] - gyroRel_[i];
      out.accel[i] = in.accel2[i] - accRel_[i];
    }
    out.imu_ok = 1;
    out.imu_new = in.imu2_new;
  } else if (active_ == 1) {
    out.imu_ok = ok1 ? 1 : 0;
  } else {
    out.imu_ok = 0;
  }
  st_.imu_active = (active_ == 1 && ok1) || (active_ == 2 && ok2) ? active_ : 0;
  st_.imu1_ok = ok1;
  st_.imu2_ok = ok2;
  st_.imu2_present = imu2_.everSeen;
  st_.gyro_diff_dps = gyroDiffLp_ * kRadToDeg;

  // ---------------- Barometers / airspeed ----------------
  if (in.baro_ok && in.baro_new && baroPlausible(in.baro_pressure_pa)) {
    baro1Ms_ = nowMs;
    baro1Pa_ = in.baro_pressure_pa;
    baro1T_ = in.baro_temp_c;
  }
  if (in.baro2_ok && in.baro2_new && baroPlausible(in.baro2_pa)) {
    baro2Ms_ = nowMs;
    baro2Pa_ = in.baro2_pa;
    baro2Ever_ = true;
  }
  const bool b1 = in.baro_ok && fresh(baro1Ms_, nowMs, kBaroTimeoutMs);
  const bool b2 = in.baro2_ok && fresh(baro2Ms_, nowMs, kBaroTimeoutMs);
  if (baro2Ok_ && !b2) push(EV_BARO2_FAIL);

  // Dynamic pressure from whichever source is live.
  bool qLive = false;
  float q = 0.0f;
  if (p.as_src > 0.5f) {
    if (b1 && b2) {
      q = baro2Pa_ - baro1Pa_ - p.as_zero_pa;
      qLive = true;
      out.diff_pressure_pa = q;
      out.airspeed_ok = 1;
      out.airspeed_new = (in.baro_new || in.baro2_new) ? 1 : 0;
    } else {
      out.airspeed_ok = 0;
      out.airspeed_new = 0;
    }
  } else if (in.airspeed_ok && isfinite(in.diff_pressure_pa)) {
    q = in.diff_pressure_pa;
    qLive = true;
  }
  if (qLive) {
    qHold_ += (maxf(q, 0.0f) - qHold_) * clampf(dt * 2.0f, 0.0f, 1.0f);
    qValid_ = true;
  }
  // Airspeed zero for the two-barometer pitot.
  if (zeroUntilMs_ != 0) {
    if (b1 && b2 && (in.baro_new || in.baro2_new)) {
      const double d = static_cast<double>(baro2Pa_ - baro1Pa_);
      zeroSum_ += d;
      zeroSum2_ += d * d;
      ++zeroN_;
    }
    if ((int32_t)(nowMs - zeroUntilMs_) >= 0) {
      if (zeroN_ > 10) {
        const float mean = static_cast<float>(zeroSum_ / zeroN_);
        const float var = static_cast<float>(zeroSum2_ / zeroN_) - mean * mean;
        const float sd = sqrtf(maxf(var, 0.0f));
        // Strict (at arming, outdoors): a gust or a breeze on the pitot
        // shows as a spread or a jump from the last zero; keep the old one.
        if (zeroStrict_ && (sd > 2.0f || absf(mean - p.as_zero_pa) > 15.0f)) {
          push(EV_ASZERO_SKIPPED, mean - p.as_zero_pa);
        } else {
          p.as_zero_pa = mean;
          push(EV_ASZERO_DONE, p.as_zero_pa);
        }
      }
      zeroUntilMs_ = 0;
    }
  }

  uint8_t baroSrc = b1 ? 1 : 0;
  if (!b1 && b2 && baro1Ms_ != 0) {
    // Static port lost: pitot (total) pressure minus the dynamic pressure.
    // With as_src = 0 the differential sensor keeps q live. Otherwise it is
    // worked out from the navigation's airspeed. (It used to be held at its
    // last value: lost at 18 m/s and flown on at 10, the height read 13 m too
    // much, and the plane turned its circles into the ground.)
    if (qLive) qScale_ = 1.0f;
    if (!qLive && vGuess_ >= 0.0f) {
      qHold_ += (qScale_ * 0.6f * vGuess_ * vGuess_ - qHold_) * clampf(dt * 2.0f, 0.0f, 1.0f);
      qValid_ = true;
    }
    out.baro_pressure_pa = baro2Pa_ - (qValid_ ? qHold_ : 0.0f);
    out.baro_temp_c = baro1T_;
    out.baro_ok = 1;
    out.baro_new = in.baro2_new;
    baroSrc = 2;
  }
  if (st_.baro_src == 1 && baroSrc == 2) push(EV_BARO_BACKUP);
  st_.baro_src = baroSrc;
  st_.baro1_ok = b1;
  st_.baro2_ok = b2;
  st_.baro2_present = baro2Ever_;
  baro1Ok_ = b1;
  baro2Ok_ = b2;

  // ---------------- Magnetometers ----------------
  const float amps = in.current_ok ? in.battery_a : 0.0f;
  float m1[3] = {0, 0, 0}, m2[3] = {0, 0, 0};
  if (in.mag1_ok && in.mag1_new && finite3(in.mag1)) mag1Ms_ = nowMs;
  if (in.mag2_ok && in.mag2_new && finite3(in.mag2)) mag2Ms_ = nowMs;
  bool g1 = in.mag1_ok && finite3(in.mag1) && fresh(mag1Ms_, nowMs, kMagTimeoutMs);
  bool g2 = in.mag2_ok && finite3(in.mag2) && fresh(mag2Ms_, nowMs, kMagTimeoutMs);
  const bool calibrated = p.mag_field > 0.05f;
  if (g1) correctMag(in.mag1, 1, p, amps, m1);
  if (g2) correctMag(in.mag2, 2, p, amps, m2);
  st_.mag1_norm = calibrated && g1 ? norm3(m1) / p.mag_field : 0.0f;
  st_.mag2_norm = calibrated && g2 ? norm3(m2) / p.mag_field : 0.0f;
  if (calibrated) {
    // Wrong field strength = a magnet, a current loop or a bad calibration.
    // A rejected compass must read the right strength for 3 s to come back.
    if (g1 && (st_.mag1_norm < 0.8f || st_.mag1_norm > 1.2f)) mag1BadUntil_ = nowMs + 3000;
    if (g2 && (st_.mag2_norm < 0.8f || st_.mag2_norm > 1.2f)) mag2BadUntil_ = nowMs + 3000;
    if (mag1BadUntil_ && (int32_t)(nowMs - mag1BadUntil_) < 0) g1 = false; else mag1BadUntil_ = 0;
    if (mag2BadUntil_ && (int32_t)(nowMs - mag2BadUntil_) < 0) g2 = false; else mag2BadUntil_ = 0;
    if (mag1Ok_ && !g1) push(EV_MAG1_FAIL, st_.mag1_norm);
    if (mag2Ok_ && !g2) push(EV_MAG2_FAIL, st_.mag2_norm);
  }
  float h1 = g1 ? tiltHeading(m1, roll, pitch) : 0.0f;
  float h2 = g2 ? tiltHeading(m2, roll, pitch) : 0.0f;
  if (g1 && g2 && calibrated) {  // uncalibrated headings mean nothing
    st_.mag_hdg_diff_deg = wrapPi(h1 - h2) * kRadToDeg;
    if (absf(wrapPi(h1 - h2)) > kMagDisagree) magDisagreeS_ += dt;
    else magDisagreeS_ = maxf(0.0f, magDisagreeS_ - 2.0f * dt);
    if (!st_.mag_disagree && magDisagreeS_ > 3.0f) {
      st_.mag_disagree = 1;
      push(EV_MAG_DISAGREE, st_.mag_hdg_diff_deg);
    } else if (st_.mag_disagree && magDisagreeS_ <= 0.0f) {
      st_.mag_disagree = 0;
    }
  } else {
    st_.mag_hdg_diff_deg = 0.0f;
    magDisagreeS_ = 0.0f;
    st_.mag_disagree = 0;
  }
  // Two magnetometers that disagree cannot say which is right: trust neither
  // and let the gyro carry the heading (a short flight drifts only degrees).
  uint8_t act = 0;
  if (p.mag_use > 0.5f && calibrated && !st_.mag_disagree && st_.magcal != 1) {
    if (g1) act = 1;
    else if (g2) act = 2;
  }
  if (act) magHdg_ = wrapPi((act == 1 ? h1 : h2) + p.mag_decl_deg / kRadToDeg);
  if (magActive_ != 0 && act == 0 && calibrated && p.mag_use > 0.5f) push(EV_MAG_NONE);
  if (magActive_ == 0 && act != 0) push(EV_MAG_OK);
  magActive_ = act;
  mag1Ok_ = g1;
  mag2Ok_ = g2;
  st_.mag1_ok = g1;
  st_.mag2_ok = g2;
  st_.mag_active = act;
  st_.mag_hdg_deg = act ? magHdg_ * kRadToDeg : 0.0f;

  if (st_.magcal == 1) runMagCal(in);
  if (st_.magmot == 1) runMagMot(in, p, dt);
  // Calibration finishes by itself once every direction has been seen and
  // enough samples are in (about 12 s at 50 Hz).
  if (st_.magcal == 1 && st_.magcal_pct >= 100 && (calN_[0] > 600 || calN_[1] > 600)) {
    finishMagCal(p);
  }
}

// ---------------------------------------------------------------------------
// Compass calibration: min/max ellipsoid fit per axis.
// ---------------------------------------------------------------------------
void SensorManager::startMagCal() {
  memset(calM_, 0, sizeof(calM_));
  memset(calV_, 0, sizeof(calV_));
  for (int k = 0; k < 2; ++k) {
    for (int i = 0; i < 3; ++i) {
      calMin_[k][i] = 1e9f;
      calMax_[k][i] = -1e9f;
    }
    calBins_[k] = 0;
    calN_[k] = 0;
  }
  st_.magcal = 1;
  st_.magcal_pct = 0;
  push(EV_MAGCAL_START);
}

void SensorManager::cancelMagCal() {
  if (st_.magcal == 1) st_.magcal = 0;
}

void SensorManager::runMagCal(const FcSensorFrame& in) {
  const float* raw[2] = {in.mag1, in.mag2};
  const bool ok[2] = {in.mag1_ok && in.mag1_new && finite3(in.mag1) != 0,
                      in.mag2_ok && in.mag2_new && finite3(in.mag2) != 0};
  int best = 0;
  for (int k = 0; k < 2; ++k) {
    if (!ok[k]) continue;
    ++calN_[k];
    const double x = raw[k][0], y = raw[k][1], z = raw[k][2];
    const double phi[6] = {x * x, y * y, z * z, x, y, z};
    int idx = 0;
    for (int i = 0; i < 6; ++i) {
      calV_[k][i] += phi[i];
      for (int j = i; j < 6; ++j) calM_[k][idx++] += phi[i] * phi[j];
    }
    float c[3];
    for (int i = 0; i < 3; ++i) {
      calMin_[k][i] = minf(calMin_[k][i], raw[k][i]);
      calMax_[k][i] = maxf(calMax_[k][i], raw[k][i]);
      c[i] = raw[k][i] - 0.5f * (calMin_[k][i] + calMax_[k][i]);
    }
    // Octant of the field direction around the current centre; only count
    // readings well away from the centre planes.
    const float r = 0.25f * (calMax_[k][0] - calMin_[k][0] + calMax_[k][1] -
                             calMin_[k][1] + calMax_[k][2] - calMin_[k][2]) / 3.0f;
    if (r > 0.05f && absf(c[0]) > 0.2f * r && absf(c[1]) > 0.2f * r &&
        absf(c[2]) > 0.2f * r) {
      const int oct = (c[0] > 0) | ((c[1] > 0) << 1) | ((c[2] > 0) << 2);
      calBins_[k] |= static_cast<uint8_t>(1u << oct);
    }
    int n = 0;
    for (int b = 0; b < 8; ++b) n += (calBins_[k] >> b) & 1;
    best = n > best ? n : best;
  }
  st_.magcal_pct = static_cast<uint8_t>(best * 100 / 8);
}

// Solve the 6x6 normal equations (Gaussian elimination, partial pivoting).
static bool solve6(const double* packed, const double* rhs, double* x) {
  double a[6][7];
  int idx = 0;
  for (int i = 0; i < 6; ++i)
    for (int j = i; j < 6; ++j) { a[i][j] = a[j][i] = packed[idx++]; }
  for (int i = 0; i < 6; ++i) a[i][6] = rhs[i];
  for (int c = 0; c < 6; ++c) {
    int piv = c;
    for (int r = c + 1; r < 6; ++r) if (fabs(a[r][c]) > fabs(a[piv][c])) piv = r;
    if (fabs(a[piv][c]) < 1e-12) return false;
    if (piv != c) for (int k = 0; k < 7; ++k) { double t = a[c][k]; a[c][k] = a[piv][k]; a[piv][k] = t; }
    for (int r = 0; r < 6; ++r) {
      if (r == c) continue;
      const double f = a[r][c] / a[c][c];
      for (int k = c; k < 7; ++k) a[r][k] -= f * a[c][k];
    }
  }
  for (int i = 0; i < 6; ++i) x[i] = a[i][6] / a[i][i];
  return true;
}

bool SensorManager::finishMagCal(Params& p) {
  if (st_.magcal != 1) return false;
  float field = 0.0f;
  bool any = false;
  for (int k = 0; k < 2; ++k) {
    int n = 0;
    for (int b = 0; b < 8; ++b) n += (calBins_[k] >> b) & 1;
    if (calN_[k] < 200 || n < 6) continue;
    double q[6];
    if (!solve6(calM_[k], calV_[k], q)) continue;
    if (q[0] <= 0.0 || q[1] <= 0.0 || q[2] <= 0.0) continue;  // not an ellipsoid
    float o[3], r[3], s[3];
    double g = 1.0;
    for (int i = 0; i < 3; ++i) {
      o[i] = static_cast<float>(-q[3 + i] / (2.0 * q[i]));
      g += q[3 + i] * q[3 + i] / (4.0 * q[i]);
    }
    bool good = g > 0.0;
    for (int i = 0; i < 3 && good; ++i) {
      r[i] = static_cast<float>(sqrt(g / q[i]));
      if (!(r[i] > 0.1f && r[i] < 2.0f)) good = false;   // Earth: 0.25..0.65 G
    }
    if (!good) continue;
    const float avg = (r[0] + r[1] + r[2]) / 3.0f;
    if (maxf(maxf(r[0], r[1]), r[2]) > 1.5f * minf(minf(r[0], r[1]), r[2])) continue;
    // Both compasses are scaled to read the same strength as the first one
    // that calibrated, so their norms can be compared.
    if (field <= 0.0f) field = avg;
    for (int i = 0; i < 3; ++i) s[i] = clampf(field / r[i], 0.2f, 5.0f);
    setMagParams(p, k + 1, o, s);
    any = true;
  }
  if (!any) {
    st_.magcal = 3;
    push(EV_MAGCAL_FAIL, st_.magcal_pct);
    return false;
  }
  p.mag_field = field;
  st_.magcal = 2;
  push(EV_MAGCAL_DONE, field);
  return true;
}

// ---------------------------------------------------------------------------
// Compass motor test: interference per ampere, by least squares.
//   0-2 s   motor off, average the baseline
//   2-10 s  throttle ramps 0 -> 0.6
//   10-12 s hold, then stop and solve
// ---------------------------------------------------------------------------
bool SensorManager::startMagMot(bool currentOk) {
  if (!currentOk) {
    push(EV_MAGMOT_ABORT, 1);
    return false;
  }
  magmotT_ = 0.0f;
  magmotThr_ = 0.0f;
  memset(m0_, 0, sizeof(m0_));
  m0n_ = 0;
  memset(sIdm_, 0, sizeof(sIdm_));
  sI2_ = 0.0;
  i0_ = 0.0f;
  st_.magmot = 1;
  st_.magmot_pct = 0;
  push(EV_MAGMOT_START);
  return true;
}

void SensorManager::abortMagMot() {
  if (st_.magmot == 1) {
    st_.magmot = 3;
    magmotThr_ = 0.0f;
    push(EV_MAGMOT_ABORT);
  }
}

void SensorManager::runMagMot(const FcSensorFrame& in, Params& p, float dt) {
  magmotT_ += dt;
  st_.magmot_pct = static_cast<uint8_t>(clampf(magmotT_ / 12.0f, 0.0f, 1.0f) * 100.0f);
  if (!in.current_ok || norm3(in.gyro) > 0.6f) {  // sensor lost or plane moved
    abortMagMot();
    return;
  }
  const float* raw[2] = {in.mag1, in.mag2};
  const bool ok[2] = {in.mag1_ok && finite3(in.mag1), in.mag2_ok && finite3(in.mag2)};
  if (magmotT_ < 2.0f) {
    magmotThr_ = 0.0f;
    if (magmotT_ > 0.5f) {
      for (int k = 0; k < 2; ++k)
        for (int i = 0; i < 3; ++i) if (ok[k]) m0_[k][i] += raw[k][i];
      i0_ += in.battery_a;
      ++m0n_;
    }
    return;
  }
  magmotThr_ = magmotT_ < 10.0f ? 0.6f * (magmotT_ - 2.0f) / 8.0f : 0.6f;
  if (m0n_ == 0) {
    abortMagMot();
    return;
  }
  const float dI = in.battery_a - i0_ / m0n_;
  for (int k = 0; k < 2; ++k) {
    if (!ok[k]) continue;
    for (int i = 0; i < 3; ++i)
      sIdm_[k][i] += static_cast<double>(dI * (raw[k][i] - m0_[k][i] / m0n_));
  }
  sI2_ += static_cast<double>(dI * dI);
  if (magmotT_ >= 12.0f) {
    magmotThr_ = 0.0f;
    if (sI2_ < 1.0) {  // the current never rose: no motor, or no sensor
      st_.magmot = 3;
      push(EV_MAGMOT_ABORT, 2);
      return;
    }
    st_.magmot = 2;
    float worst = 0.0f;
    for (int k = 0; k < 2; ++k) {
      float c[3];
      for (int i = 0; i < 3; ++i) c[i] = static_cast<float>(sIdm_[k][i] / sI2_);
      if (ok[k]) {
        setMagCurrent(p, k + 1, c);
        worst = maxf(worst, norm3(c));
      }
    }
    push(EV_MAGMOT_DONE, worst);
  }
}

void SensorManager::startAirspeedZero(uint32_t nowMs, uint32_t ms, bool strict) {
  zeroSum_ = zeroSum2_ = 0.0;
  zeroStrict_ = strict;
  zeroN_ = 0;
  zeroUntilMs_ = (nowMs ? nowMs : 1) + ms;
}

}  // namespace fc
