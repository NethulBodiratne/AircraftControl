#include "session.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace vio {
namespace {
const double kG = 9.80665;
const double kDeg = 3.14159265358979 / 180.0;
const int64_t kMs = 1000000LL;

void mul(const double a[9], const double b[9], double o[9]) {
  double r[9];
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) r[3 * i + j] = a[3 * i] * b[j] + a[3 * i + 1] * b[3 + j] + a[3 * i + 2] * b[6 + j];
  std::memcpy(o, r, sizeof(r));
}
void rot(const double R[9], const double v[3], double o[3]) {
  double r[3];
  for (int i = 0; i < 3; ++i) r[i] = R[3 * i] * v[0] + R[3 * i + 1] * v[1] + R[3 * i + 2] * v[2];
  std::memcpy(o, r, sizeof(r));
}
void expSo3(const double w[3], double o[9]) {
  const double t2 = w[0] * w[0] + w[1] * w[1] + w[2] * w[2], t = std::sqrt(t2);
  const double a = t > 1e-6 ? std::sin(t) / t : 1.0 - t2 / 6, b = t > 1e-6 ? (1 - std::cos(t)) / t2 : 0.5 - t2 / 24;
  const double x = w[0], y = w[1], z = w[2];
  const double r[9] = {1 - b * (y * y + z * z), b * x * y - a * z, b * x * z + a * y,
                       b * x * y + a * z, 1 - b * (x * x + z * z), b * y * z - a * x,
                       b * x * z - a * y, b * y * z + a * x, 1 - b * (x * x + y * y)};
  std::memcpy(o, r, sizeof(r));
}
// Body (x ahead, y right, z down) in the world with z up, from the flight
// computer's angles (world there: z down; half a turn about x between them).
void fromRpy(double r, double p, double y, double o[9]) {
  const double cr = std::cos(r), sr = std::sin(r), cp = std::cos(p), sp = std::sin(p), cy = std::cos(y), sy = std::sin(y);
  const double R[9] = {cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy,
                       -(cp * sy), -(sr * sp * sy + cr * cy), -(cr * sp * sy - sr * cy),
                       sp, -sr * cp, -cr * cp};
  std::memcpy(o, R, sizeof(R));
}
// Angle between the two verticals seen from the body.
double leaning(const double A[9], const double B[9]) {
  const double c = A[6] * B[6] + A[7] * B[7] + A[8] * B[8];
  return std::acos(std::min(1.0, std::max(-1.0, c)));
}
double norm3(const double v[3]) { return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }
}  // namespace

bool VioSession::start(int quality, std::string* err) {
  imu_.clear();
  good_.clear();
  haveSt_ = false;
  id_ = 0;
  return restart(quality, err);
}

bool VioSession::restart(int quality, std::string* err) {
  b_->stop();
  rests_.clear();
  restN_ = 0;
  startT_ = 0;
  badFor_ = 0;
  how_ = "";
  return b_->start(quality, id_, err);
}

void VioSession::stop() { b_->stop(); }

void VioSession::state(const pilink::State& s, int64_t tNs) {
  st_ = s;
  stT_ = tNs;
  haveSt_ = true;
  // Compare with the estimate of the same moment (states come 5 times a
  // second, results 20 times, up to 0.1 s later: the previous state's moment
  // is always covered by then, so compare when a result is near enough).
  if (!b_->begun() || !s.airborne || good_.empty()) {
    badFor_ = 0;
    return;
  }
  const VioResult* best = nullptr;
  int64_t d = 150 * kMs;
  for (const Good& g : good_)
    if (std::llabs(g.r.tNs - tNs) < d) {
      d = std::llabs(g.r.tNs - tNs);
      best = &g.r;
    }
  if (!best) return;
  Mot m;
  m.t = best->tNs;
  std::memcpy(m.R, best->R, sizeof(m.R));
  for (int i = 0; i < 3; ++i) { m.p[i] = 0; m.v[i] = best->vel[i]; }
  if (tNs > m.t) carry(&m, best->bg, best->ba, id_, best->bg, tNs);
  double F[9];
  fromRpy(static_cast<double>(s.roll_rad), static_cast<double>(s.pitch_rad), static_cast<double>(s.yaw_rad), F);
  const double vf = std::hypot(static_cast<double>(s.vel[0]), static_cast<double>(s.vel[1]));
  const double vv = std::hypot(m.v[0], m.v[1]);
  const bool lean = leaning(F, m.R) > 20 * kDeg;
  const bool speed = s.vel_sd > 0 && std::fabs(vv - vf) > 8.0 + 3.0 * static_cast<double>(s.vel_sd);
  badFor_ = lean || speed ? badFor_ + 1 : 0;
}

bool VioSession::imu(int64_t tNs, int id, const float g[3], const float a[3]) {
  if (!imu_.empty() && tNs <= imu_.back().t) return true;  // out of order (clock re-synchronised)
  const bool same = id == id_;
  id_ = id;
  Sample s{tNs, id, {g[0], g[1], g[2]}, {a[0], a[1], a[2]}};
  imu_.push_back(s);
  while (imu_.back().t - imu_.front().t > 2500 * kMs) imu_.pop_front();
  if (same) b_->imu(tNs, g, a);
  return same;
}

void VioSession::frame(int64_t tNs, const uint8_t* img, int w, int h, int stride) {
  if (!b_->running()) return;
  if (!startT_) startT_ = tNs;
  if (!b_->begun()) begin();
  giveHeight(tNs);
  b_->frame(tNs, img, w, h, stride);
}

// The flight computer's height: the barometer above the take-off point, or
// what the rangefinder sees, moved on to this picture.
void VioSession::giveHeight(int64_t tNs) {
  double h = 0, sd = 0;
  if (haveSt_ && st_.airborne && tNs - stT_ < 1000 * kMs) {
    const double dt = static_cast<double>(tNs - stT_) * 1e-9;
    if (st_.agl_m >= 0) {
      h = static_cast<double>(st_.agl_m);
      sd = 0.15;
    } else if (st_.altitude_m > 2) {
      h = static_cast<double>(st_.altitude_m);
      sd = 0.8 + 0.05 * h;  // the barometer's drift, and ground that is not level
    }
    h += dt * -static_cast<double>(st_.vel[2]) + camHeight_;
  }
  b_->height(h, sd);
}

bool VioSession::poll(VioResult* r) {
  if (!b_->poll(r)) return false;
  good_.push_back({*r, id_});
  while (good_.back().r.tNs - good_.front().r.tNs > 2000 * kMs || good_.back().r.tNs < good_.front().r.tNs) good_.pop_front();
  return true;
}

// Carries a state on with the IMU. Samples of the IMU id0 are corrected with
// bg0, ba0; those of the other one with bg1. A gap is bridged with the
// reading after it.
void VioSession::carry(Mot* m, const double bg0[3], const double ba0[3], int id0, const double bg1[3], int64_t to) const {
  for (const Sample& s : imu_) {
    if (s.t <= m->t) continue;
    const int64_t t = std::min(s.t, to);
    const double dt = static_cast<double>(t - m->t) * 1e-9;
    double g[3], a[3];
    b_->corrected(s.id, s.g, s.a, true, g, a);
    for (int i = 0; i < 3; ++i) {
      g[i] -= s.id == id0 ? bg0[i] : bg1[i];
      a[i] -= s.id == id0 ? ba0[i] : 0.0;
    }
    double h[3] = {g[0] * dt / 2, g[1] * dt / 2, g[2] * dt / 2}, E[9], M[9], f[3];
    expSo3(h, E);
    mul(m->R, E, M);  // attitude in the middle of the step
    rot(M, a, f);
    f[2] -= kG;
    for (int i = 0; i < 3; ++i) {
      m->p[i] += m->v[i] * dt + 0.5 * f[i] * dt * dt;
      m->v[i] += f[i] * dt;
    }
    mul(M, E, m->R);
    m->t = t;
    if (s.t >= to) break;
  }
}

// Standing still: the readings of the last second only show noise, and its
// two halves say the same (a plane that starts to roll or is rocked by the
// wind differs there first).
bool VioSession::still(VioStart* s) const {
  if (imu_.empty() || (haveSt_ && (st_.airborne || st_.moving))) return false;
  int n[2] = {0, 0};
  double g[2][3] = {{0}}, a[2][3] = {{0}}, sg = 0, sa = 0;
  const int64_t from = imu_.back().t - 1000 * kMs, mid = imu_.back().t - 500 * kMs;
  if (imu_.front().t > from + 20 * kMs) return false;
  for (const Sample& x : imu_) {
    if (x.t < from || x.id != id_) continue;
    double G[3], A[3];
    b_->corrected(x.id, x.g, x.a, false, G, A);
    const int h = x.t < mid ? 0 : 1;
    ++n[h];
    for (int i = 0; i < 3; ++i) {
      g[h][i] += G[i];
      a[h][i] += A[i];
      sg += G[i] * G[i];
      sa += A[i] * A[i];
    }
  }
  if (n[0] < 25 || n[1] < 25) return false;
  double mg[3], ma[3];
  const double N = n[0] + n[1];
  for (int i = 0; i < 3; ++i) {
    mg[i] = (g[0][i] + g[1][i]) / N;
    ma[i] = (a[0][i] + a[1][i]) / N;
    sg -= N * mg[i] * mg[i];
    sa -= N * ma[i] * ma[i];
    if (std::fabs(g[0][i] / n[0] - g[1][i] / n[1]) > 0.004 || std::fabs(a[0][i] / n[0] - a[1][i] / n[1]) > 0.06) return false;
  }
  if (std::sqrt(std::max(0.0, sg) / (3 * N)) > 0.02 || std::sqrt(std::max(0.0, sa) / (3 * N)) > 0.3 || std::fabs(norm3(ma) - kG) > 0.6 || norm3(mg) > 0.15) return false;
  // Tilt from the direction of the reading (it points up), heading 0. The
  // start is given in the main IMU's axes: turn the reading there.
  double m[3] = {ma[0], ma[1], ma[2]};
  if (id_ != 0) b_->toMain(id_, m);
  const double roll = std::atan2(-m[1], -m[2]), pitch = std::atan2(m[0], std::hypot(m[1], m[2]));
  *s = VioStart();
  s->warm = true;
  s->tNs = imu_.back().t;
  fromRpy(roll, pitch, 0, s->R);
  for (int i = 0; i < 3; ++i) s->bg[i] = mg[i];
  s->velSd = 0.05;
  s->tiltSd = 0.5 * kDeg;
  s->bgSd = 0.002;
  s->baSd = 0.05;
  return true;
}

// Gyro bias of the IMU in use from the flight computer (which has it as the
// sensor reads it), as the calibration leaves it.
// false: it was still speaking of the other one.
static bool stateBias(const VioBackend* b, const pilink::State& st, int id, double out[3]) {
  if (st.imu != id) {
    for (int i = 0; i < 3; ++i) out[i] = 0;
    return false;
  }
  const float zero[3] = {0, 0, 0};
  double a[3];
  b->corrected(id, st.gyro_bias, zero, false, out, a);
  return true;
}

bool VioSession::fromState(VioStart* s) const {
  if (!haveSt_ || imu_.empty() || imu_.back().t - stT_ > 1500 * kMs) return false;
  Mot m;
  m.t = stT_;
  for (int i = 0; i < 3; ++i) m.p[i] = 0;
  if (!good_.empty())  // go on from about the last position: nothing jumps in the recording
    for (int i = 0; i < 3; ++i) m.p[i] = good_.back().r.pos[i];
  m.v[0] = static_cast<double>(st_.vel[0]);
  m.v[1] = -static_cast<double>(st_.vel[1]);
  m.v[2] = -static_cast<double>(st_.vel[2]);
  fromRpy(static_cast<double>(st_.roll_rad), static_cast<double>(st_.pitch_rad), static_cast<double>(st_.yaw_rad), m.R);
  double bg[3], bm[3];
  const double none[3] = {0, 0, 0};
  const bool own = stateBias(b_, st_, id_, bg);
  std::memcpy(bm, bg, sizeof(bm));
  if (id_ != 0) b_->toMain(id_, bm);
  carry(&m, bm, none, id_, bm, imu_.back().t);
  *s = VioStart();
  s->warm = true;
  s->tNs = imu_.back().t;
  std::memcpy(s->R, m.R, sizeof(m.R));
  std::memcpy(s->bg, bg, sizeof(bg));
  for (int i = 0; i < 3; ++i) { s->pos[i] = m.p[i]; s->vel[i] = m.v[i]; }
  s->velSd = st_.vel_sd > 0 ? std::max(0.5, static_cast<double>(st_.vel_sd)) : 5.0;
  s->tiltSd = 3 * kDeg;
  s->bgSd = own ? 0.01 : 0.03;
  s->baSd = 0.05;
  return true;
}

bool VioSession::fromVio(VioStart* s) const {
  if (good_.empty() || imu_.empty()) return false;
  const int64_t now = imu_.back().t;
  // The readings just before a fault may be wrong already (a frozen IMU is
  // noticed after 0.2 s): when the IMU changed, take a state from before that.
  int64_t last = now;
  for (size_t i = imu_.size(); i-- > 0;)
    if (imu_[i].id != id_) { last = imu_[i].t - 250 * kMs; break; }
  const Good* g = nullptr;
  for (const Good& x : good_)
    if (x.r.tNs <= last) g = &x;
  if (!g || now - g->r.tNs > 1200 * kMs || !(norm3(g->r.vel) < 60)) return false;
  double bg[3], bm[3];
  const bool own = haveSt_ && g->id != id_ && stateBias(b_, st_, id_, bg);
  if (!own) for (double& b : bg) b = 0;
  std::memcpy(bm, bg, sizeof(bm));
  if (id_ != 0) b_->toMain(id_, bm);
  Mot m;
  m.t = g->r.tNs;
  std::memcpy(m.R, g->r.R, sizeof(m.R));
  for (int i = 0; i < 3; ++i) { m.p[i] = g->r.pos[i]; m.v[i] = g->r.vel[i]; }
  // Results are in the main IMU's axes; so must be the biases to carry on with.
  double b0[3], a0[3];
  std::memcpy(b0, g->r.bg, sizeof(b0));
  std::memcpy(a0, g->r.ba, sizeof(a0));
  if (g->id != 0) { b_->toMain(g->id, b0); b_->toMain(g->id, a0); }
  // While the wrong readings lasted the plane kept its course, more or less:
  // the flight computer's attitude decides below whether that was so.
  carry(&m, b0, a0, g->id, bm, now);
  *s = VioStart();
  s->warm = true;
  s->tNs = now;
  std::memcpy(s->R, m.R, sizeof(m.R));
  for (int i = 0; i < 3; ++i) { s->pos[i] = m.p[i]; s->vel[i] = m.v[i]; }
  const double age = static_cast<double>(now - g->r.tNs) * 1e-9;
  if (g->id == id_) {
    for (int i = 0; i < 3; ++i) { s->bg[i] = g->r.bg[i]; s->ba[i] = g->r.ba[i]; }
    s->bgSd = 0.003;
    s->baSd = 0.03;
    s->velSd = 0.3 + 0.07 * norm3(s->vel) + 0.5 * age;  // its speed is good to its scale
    s->tiltSd = 1.0 * kDeg;
  } else {
    std::memcpy(s->bg, bg, sizeof(bg));
    s->bgSd = own ? 0.006 : 0.03;
    s->baSd = 0.05;
    s->velSd = 0.4 + 0.07 * norm3(s->vel) + 1.0 * age;
    s->tiltSd = 1.5 * kDeg;
  }
  return true;
}

void VioSession::begin() {
  if (imu_.empty()) return;
  // The flight computer says at least whether the plane flies: 5 times a second.
  if (!haveSt_ && good_.empty() && imu_.back().t - startT_ < 1000 * kMs) return;
  VioStart a, b;
  // Straight and steady flight feels exactly like standing still.
  const bool flying = fromVio(&a) && norm3(a.vel) > 2;
  if (!flying && still(&a)) {
    // Nothing moves: a camera learns nothing now, and the estimator would
    // only wander off on the IMU's noise. It starts with the first movement,
    // from here.
    if (rests_.empty() || a.tNs - rests_.back().tNs >= 100 * kMs) rests_.push_back(a);
    // The gyro bias from all the time it has stood, not only the last second.
    if (rests_.size() > 1) {
      const VioStart& p = rests_[rests_.size() - 2];
      restN_ = std::min(restN_ + 1, 30);
      for (int i = 0; i < 3; ++i) rests_.back().bg[i] = p.bg[i] + (a.bg[i] - p.bg[i]) / restN_;
    } else {
      restN_ = 1;
    }
    while (rests_.size() > 12) rests_.pop_front();
    return;
  }
  // The last of them may have felt the first shake already: half a second back.
  while (!rests_.empty() && rests_.size() > 1 && rests_.back().tNs > imu_.back().t - 600 * kMs) rests_.pop_back();
  if (!rests_.empty() && imu_.back().t - rests_.back().tNs < 1800 * kMs) {
    const VioStart& rest = rests_.back();
    how_ = "at the first movement";
    Mot m;
    m.t = rest.tNs;
    std::memcpy(m.R, rest.R, sizeof(m.R));
    for (int i = 0; i < 3; ++i) m.p[i] = m.v[i] = 0;
    double bm[3];
    const double none[3] = {0, 0, 0};
    std::memcpy(bm, rest.bg, sizeof(bm));
    if (id_ != 0) b_->toMain(id_, bm);
    carry(&m, bm, none, id_, bm, imu_.back().t);
    start_ = rest;
    start_.tNs = m.t;
    std::memcpy(start_.R, m.R, sizeof(m.R));
    for (int i = 0; i < 3; ++i) { start_.pos[i] = m.p[i]; start_.vel[i] = m.v[i]; }
  } else {
    const bool vio = fromVio(&a), fc = fromState(&b);
    // A state from before the fault is the better one (VIO's own axes, and
    // its speed to a few percent) unless the flight computer disagrees.
    const double va = std::hypot(a.vel[0], a.vel[1]), vb = std::hypot(b.vel[0], b.vel[1]);
    const bool agree = !fc || (leaning(a.R, b.R) < 12 * kDeg && (st_.vel_sd <= 0 || std::fabs(va - vb) < 4.0 + 3.0 * static_cast<double>(st_.vel_sd)));
    if (vio && agree) {
      how_ = "from the last estimate";
      start_ = a;
      // One camera's speed is off by its scale, the flight computer's by the
      // wind: together they are better than either.
      if (fc && st_.vel_sd > 0 && va > 3) {
        const double wa = 1 / (a.velSd * a.velSd), wb = 1 / (b.velSd * b.velSd);
        const double k = (wa + wb * vb / va) / (wa + wb);
        for (double& v : start_.vel) v *= k;
        start_.velSd = 1 / std::sqrt(wa + wb);
      }
    } else if (fc && (st_.airborne || st_.moving)) {
      how_ = "from the flight computer";
      start_ = b;
    } else {
      // On the ground but shaking (wind, handling): wait a moment for it to
      // hold still, then start as Basalt does.
      if (imu_.back().t - startT_ < 3000 * kMs) return;
      how_ = "unknown motion";
      start_ = VioStart();
      start_.tNs = imu_.back().t;
      if (haveSt_ && stateBias(b_, st_, id_, start_.bg)) start_.bgSd = 0.01;
    }
  }
  b_->begin(start_);
}

bool VioSession::known(int64_t* tNs, double vel[3], double R[9]) const {
  VioStart s;
  if (!fromVio(&s) && !fromState(&s)) return false;
  *tNs = s.tNs;
  std::memcpy(vel, s.vel, sizeof(s.vel));
  std::memcpy(R, s.R, sizeof(s.R));
  return true;
}

}  // namespace vio
