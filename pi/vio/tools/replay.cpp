// replay.cpp - Runs a recording (a flight from the Pi, or one drawn by
// synth.cpp) through the same VIO code the plane uses, as fast as it goes and
// without dropping a picture.
//
//   replay RECORDING calib.json [options]
//     --backup FILE    calibration of the backup IMU
//     --quality 0|1    light (default) or medium
//     --set LIST       Basalt settings, "kfs=7,iterations=5"
//     --readout MS     the camera's first to last row (10)
//     --double         double-precision estimator (builds with BASALT_DOUBLE)
//     --fail-imu T     T s into the recording the main IMU freezes; 0.2 s later
//                      its samples come from the backup one
//     --restart T      VIO starts again at T (tracking lost)
//     --crash T        the program starts anew at T: nothing remembered
//     --cold           every start as Basalt does it: zero speed (comparison)
//     --cold-restart   only the ones after the first
//     --no-fc          no states from the flight computer
//     --baro           with the barometer's height in those states (wrong by
//     --baro-off M     this much, 0.5 m, and wandering)
//     --out FILE       the estimate, one line per picture
//     --max-drift PCT  exit code 1 if the error at the end is more than PCT %
//                      of the way, or the speed is off by more than that
// With RECORDING/truth.csv (synth.cpp) it prints how far off the estimate is.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <random>
#include <sstream>
#include <string>
#include <vector>
#include <sys/resource.h>

#include "session.h"

namespace {
struct Row { int64_t t; double v[12]; };
std::vector<Row> readCsv(const std::string& f, size_t n) {
  std::vector<Row> o;
  std::ifstream is(f);
  std::string line;
  while (std::getline(is, line)) {
    if (line.empty() || line[0] == '#' || line[0] == 't') continue;
    Row r{};
    char* p = nullptr;
    r.t = std::strtoll(line.c_str(), &p, 10);
    size_t i = 0;
    while (*p == ',' && i < n && i < 12) r.v[i++] = std::strtod(p + 1, &p);
    if (i == n) o.push_back(r);
  }
  return o;
}
bool readPgm(const std::string& f, std::vector<uint8_t>* a, int* w, int* h) {
  FILE* fp = std::fopen(f.c_str(), "rb");
  if (!fp) return false;
  int mx = 0;
  bool ok = std::fscanf(fp, "P5 %d %d %d", w, h, &mx) == 3 && mx == 255 && std::fgetc(fp) != EOF && *w > 0 && *h > 0 && *w <= 4096 && *h <= 4096;
  if (ok) {
    a->resize(static_cast<size_t>(*w) * static_cast<size_t>(*h));
    ok = std::fread(a->data(), 1, a->size(), fp) == a->size();
  }
  std::fclose(fp);
  return ok;
}
void quatToR(const double* q, double R[9]) {  // x y z w
  const double x = q[0], y = q[1], z = q[2], w = q[3];
  const double r[9] = {1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
                       2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
                       2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)};
  std::memcpy(R, r, sizeof(r));
}
double cpuSeconds() {
  rusage u;
  getrusage(RUSAGE_SELF, &u);
  return static_cast<double>(u.ru_utime.tv_sec + u.ru_stime.tv_sec) + 1e-6 * static_cast<double>(u.ru_utime.tv_usec + u.ru_stime.tv_usec);
}
struct Pair { double t; double p[3], v[3], P[3], V[3]; double tilt; int feat, part; };

// Turns the estimate about the vertical (and moves it) onto the truth.
double align(const std::vector<Pair>& a, size_t i0, size_t i1, double c[3], double C[3], bool vel) {
  for (int k = 0; k < 3; ++k) c[k] = C[k] = 0;
  const double n = static_cast<double>(i1 - i0);
  if (!vel)
    for (size_t i = i0; i < i1; ++i)
      for (int k = 0; k < 3; ++k) { c[k] += a[i].p[k] / n; C[k] += a[i].P[k] / n; }
  double s = 0, co = 0;
  for (size_t i = i0; i < i1; ++i) {
    const double* e = vel ? a[i].v : a[i].p;
    const double* t = vel ? a[i].V : a[i].P;
    const double x = e[0] - c[0], y = e[1] - c[1], X = t[0] - C[0], Y = t[1] - C[1];
    co += x * X + y * Y;
    s += x * Y - y * X;
  }
  return std::atan2(s, co);
}
}  // namespace

int main(int argc, char** argv) {
  std::vector<std::string> pos;
  vio::Config cfg;
  cfg.realtime = false;
  cfg.calibBackup.clear();
  int quality = 0;
  double failAt = -1, restartAt = -1, maxDrift = -1;
  bool crash = false, cold = false, coldAgain = false, fc = true, baro = false;
  double baroOff = 0.5;
  std::string outFile;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    const char* v = i + 1 < argc ? argv[i + 1] : "";
    if (a == "--backup") { cfg.calibBackup = v; ++i; }
    else if (a == "--quality") { quality = std::atoi(v); ++i; }
    else if (a == "--set") { cfg.basaltSet = v; ++i; }
    else if (a == "--readout") { cfg.readoutMs = static_cast<float>(std::atof(v)); ++i; }
    else if (a == "--double") cfg.vioDouble = true;
    else if (a == "--fail-imu") { failAt = std::atof(v); ++i; }
    else if (a == "--restart") { restartAt = std::atof(v); ++i; }
    else if (a == "--crash") { restartAt = std::atof(v); crash = true; ++i; }
    else if (a == "--cold") cold = true;
    else if (a == "--cold-restart") coldAgain = true;
    else if (a == "--no-fc") fc = false;
    else if (a == "--baro") baro = true;
    else if (a == "--baro-off") { baroOff = std::atof(v); ++i; }
    else if (a == "--out") { outFile = v; ++i; }
    else if (a == "--max-drift") { maxDrift = std::atof(v); ++i; }
    else pos.push_back(a);
  }
  if (pos.size() != 2) { std::fprintf(stderr, "usage: replay RECORDING calib.json [options] (see replay.cpp)\n"); return 2; }
  cfg.calib = pos[1];
  const std::string d = pos[0];
  const std::vector<Row> imu0 = readCsv(d + "/mav0/imu0/data.csv", 6), imu1 = readCsv(d + "/mav0/imu1/data.csv", 6);
  std::vector<Row> cam = readCsv(d + "/mav0/cam0/data.csv", 0), truth = readCsv(d + "/truth.csv", 10);
  if (imu0.empty() || cam.empty()) { std::fprintf(stderr, "nothing to replay in %s\n", d.c_str()); return 1; }
  std::unique_ptr<vio::VioBackend> b = vio::makeBackend(cfg);
  vio::VioSession s(b.get());
  std::string err;
  if (!s.start(quality, &err)) { std::fprintf(stderr, "%s\n", err.c_str()); return 1; }
  const int64_t t0 = cam.front().t;
  const int64_t tFail = failAt >= 0 ? t0 + static_cast<int64_t>(failAt * 1e9) : INT64_MAX / 2;
  const int64_t tRestart = restartAt >= 0 ? t0 + static_cast<int64_t>(restartAt * 1e9) : INT64_MAX / 2;
  std::vector<vio::VioResult> res;
  std::vector<int> part;
  std::vector<int64_t> starts;
  std::vector<std::string> how;
  size_t i0 = 0, i1 = 0, it = 0;
  int64_t lastState = 0;
  bool restarted = false;
  int nPart = 0;
  double baroWalk = 0;
  std::mt19937 rng(5);
  std::normal_distribution<double> N(0, 1);
  const double lean[2] = {0.03 * N(rng), 0.03 * N(rng)}, dv[2] = {0.9 * N(rng), 0.9 * N(rng)};
  FILE* out = outFile.empty() ? nullptr : std::fopen(outFile.c_str(), "w");
  if (out) std::fputs("t_ns,x,y,z,vx,vy,vz,bgx,bgy,bgz,bax,bay,baz,features,part\n", out);

  auto drain = [&](bool all) {
    vio::VioResult r;
    // All: until nothing has come for a while.
    for (int quiet = 0; quiet < (all ? 300 : 1);) {
      if (s.poll(&r)) {
        quiet = 0;
        res.push_back(r);
        part.push_back(nPart);
        if (out) std::fprintf(out, "%lld,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f,%d,%d\n", static_cast<long long>(r.tNs), r.pos[0], r.pos[1],
                              r.pos[2], r.vel[0], r.vel[1], r.vel[2], r.bg[0], r.bg[1], r.bg[2], r.ba[0], r.ba[1], r.ba[2], r.features, nPart);
      } else {
        ++quiet;
        if (all) { timespec ts{0, 1000000}; nanosleep(&ts, nullptr); }
      }
    }
  };
  auto again = [&](int64_t t, const char* why) {
    drain(true);
    ++nPart;
    starts.push_back(t);
    std::printf("  %.2f s: %s\n", static_cast<double>(t - t0) * 1e-9, why);
    if (!(crash ? s.start(quality, &err) : s.restart(quality, &err))) std::fprintf(stderr, "%s\n", err.c_str());
  };
  auto feed = [&](const Row& r, int id, const Row* frozen) {
    float g[3], a[3];
    const Row& q = frozen ? *frozen : r;
    for (int k = 0; k < 3; ++k) { g[k] = static_cast<float>(q.v[k]); a[k] = static_cast<float>(q.v[3 + k]); }
    if (!s.imu(r.t, id, g, a)) again(r.t, "samples from the other IMU: restart");
  };
  const double cpu0 = cpuSeconds();
  const Row* frozen = nullptr;
  int cams = 0;
  for (const Row& c : cam) {
    const int64_t tc = c.t + b->cameraOffsetNs();
    // Every IMU sample up to a little after the picture, as it is on the plane.
    for (;;) {
      const bool h0 = i0 < imu0.size() && imu0[i0].t <= tc + 5000000 && imu0[i0].t < tFail + 200000000;
      const bool h1 = !h0 && tFail != INT64_MAX / 2 && i1 < imu1.size() && imu1[i1].t <= tc + 5000000;
      if (!h0 && !h1) break;
      if (h0) {
        if (imu0[i0].t >= tFail && !frozen) frozen = &imu0[i0];
        feed(imu0[i0], 0, frozen);
        ++i0;
      } else {
        if (imu1[i1].t >= tFail + 200000000) feed(imu1[i1], 1, nullptr);
        ++i1;
      }
    }
    if (!restarted && c.t >= tRestart) { restarted = true; again(c.t, "restart"); }
    if (fc && !cold && !truth.empty() && c.t - lastState >= 200000000) {
      lastState = c.t;
      while (it + 1 < truth.size() && truth[it].t < tc) ++it;
      double R[9];
      quatToR(truth[it].v + 3, R);
      pilink::State st;
      std::memset(&st, 0, sizeof(st));
      const double* v = truth[it].v + 7;
      const double sp = std::hypot(v[0], v[1]);
      st.moving = sp > 0.3;
      st.airborne = sp > 6;
      // z up -> the flight computer's angles, with its usual errors
      st.pitch_rad = static_cast<float>(std::asin(std::min(1.0, std::max(-1.0, R[6]))) + lean[0]);
      st.roll_rad = static_cast<float>(std::atan2(-R[7], -R[8]) + lean[1]);
      st.yaw_rad = static_cast<float>(std::atan2(-R[3], R[0]));
      st.vel[0] = static_cast<float>(v[0] + dv[0]);
      st.vel[1] = static_cast<float>(-v[1] + dv[1]);
      st.vel[2] = static_cast<float>(-v[2]);
      st.vel_sd = 1.0f;
      st.imu = static_cast<uint8_t>(s.imuId());
      baroWalk += 0.02 * N(rng);
      st.agl_m = -1;
      st.altitude_m = baro ? static_cast<float>(truth[it].v[2] - truth[0].v[2] + baroOff + baroWalk + 0.1 * N(rng)) : 0.0f;
      // Its gyro bias: here from the first half second, standing still.
      const std::vector<Row>& im = s.imuId() ? imu1 : imu0;
      for (int k = 0; k < 3; ++k) {
        double m = 0;
        for (size_t j = 0; j < 50; ++j) m += im[j].v[k] / 50;
        st.gyro_bias[k] = static_cast<float>(m);
      }
      s.state(st, truth[it].t);
      if (s.wrong()) again(c.t, "the estimate disagrees with the flight computer: restart");
    }
    std::vector<uint8_t> img;
    int w, h;
    if (!readPgm(d + "/mav0/cam0/data/" + std::to_string(c.t) + ".pgm", &img, &w, &h)) continue;
    ++cams;
    const bool had = b->begun();
    if ((cold || (coldAgain && nPart > 0)) && !had) {
      vio::VioStart z;
      z.tNs = tc - 1;
      b->begin(z);
    }
    s.frame(tc, img.data(), w, h, w);
    if (!had && b->begun()) {
      how.push_back(cold || (coldAgain && nPart > 0) ? "cold" : s.how());
      const vio::VioStart& q = s.lastStart();
      std::printf("  %.2f s: started %s, speed %.2f m/s, gyro bias %.4f %.4f %.4f rad/s\n", static_cast<double>(c.t - t0) * 1e-9, how.back().c_str(),
                  std::hypot(q.vel[0], q.vel[1]), q.bg[0], q.bg[1], q.bg[2]);
    }
    drain(false);
  }
  drain(true);
  const double cpu = cpuSeconds() - cpu0;
  s.stop();
  if (out) std::fclose(out);
  std::printf("%d pictures, %zu results, %.2f ms CPU each (this computer)\n", cams, res.size(), 1e3 * cpu / std::max(1, cams));
  if (truth.empty()) return res.size() * 2 > cam.size() ? 0 : 1;

  std::vector<Pair> a;
  size_t j = 0;
  for (size_t i = 0; i < res.size(); ++i) {
    while (j < truth.size() && truth[j].t < res[i].tNs - 1000000) ++j;
    if (j >= truth.size()) break;
    if (std::llabs(truth[j].t - res[i].tNs) > 1000000) continue;
    Pair p;
    double R[9];
    quatToR(truth[j].v + 3, R);
    p.t = static_cast<double>(res[i].tNs - t0) * 1e-9;
    for (int k = 0; k < 3; ++k) { p.p[k] = res[i].pos[k]; p.v[k] = res[i].vel[k]; p.P[k] = truth[j].v[k]; p.V[k] = truth[j].v[7 + k]; }
    const double* E = res[i].R;
    p.tilt = std::acos(std::min(1.0, E[6] * R[6] + E[7] * R[7] + E[8] * R[8])) * 57.29578;
    p.feat = res[i].features;
    p.part = part[i];
    a.push_back(p);
  }
  bool bad = a.empty();
  for (int q = 0; q <= nPart; ++q) {
    size_t x0 = a.size(), x1 = 0;
    for (size_t i = 0; i < a.size(); ++i)
      if (a[i].part == q) { x0 = std::min(x0, i); x1 = i + 1; }
    if (x1 < x0 + 20) { std::printf("part %d: no result\n", q); bad = true; continue; }
    double c[3], C[3];
    const double yaw = align(a, x0, x1, c, C, false), cy = std::cos(yaw), sy = std::sin(yaw);
    // The start of a run stands: judge speeds only where it flies.
    double way = 0, ate = 0, tilt = 0, ve = 0, feat = 0;
    std::vector<double> ratio;
    int nv = 0;
    for (size_t i = x0; i < x1; ++i) {
      const Pair& p = a[i];
      const double x = p.p[0] - c[0], y = p.p[1] - c[1];
      const double e[3] = {cy * x - sy * y + C[0] - p.P[0], sy * x + cy * y + C[1] - p.P[1], p.p[2] - c[2] + C[2] - p.P[2]};
      ate += e[0] * e[0] + e[1] * e[1] + e[2] * e[2];
      tilt += p.tilt * p.tilt;
      feat += p.feat;
      if (i > x0) way += std::hypot(p.P[0] - a[i - 1].P[0], p.P[1] - a[i - 1].P[1]);
      const double V = std::hypot(p.V[0], p.V[1]);
      if (V > 5) {
        ratio.push_back(std::hypot(p.v[0], p.v[1]) / V);
        const double f[3] = {cy * p.v[0] - sy * p.v[1] - p.V[0], sy * p.v[0] + cy * p.v[1] - p.V[1], p.v[2] - p.V[2]};
        ve += f[0] * f[0] + f[1] * f[1] + f[2] * f[2];
        ++nv;
      }
    }
    const double n = static_cast<double>(x1 - x0);
    std::sort(ratio.begin(), ratio.end());
    const double sc = ratio.empty() ? 1 : ratio[ratio.size() / 2];
    // Drift: heading fixed over the first part of the way (30 m), then where
    // it ends up.
    size_t k = x0;
    double w0 = 0;
    size_t s0 = x0;
    while (s0 + 1 < x1 && std::hypot(a[s0].V[0], a[s0].V[1]) < 3) ++s0;
    for (k = s0 + 1; k < x1 && w0 < 60; ++k) w0 += std::hypot(a[k].P[0] - a[k - 1].P[0], a[k].P[1] - a[k - 1].P[1]);
    double c2[3], C2[3];
    const double y2 = align(a, s0, k, c2, C2, true);
    const Pair &A = a[x0], &Z = a[x1 - 1];
    const double ex = std::cos(y2) * (Z.p[0] - A.p[0]) - std::sin(y2) * (Z.p[1] - A.p[1]) - (Z.P[0] - A.P[0]);
    const double ey = std::sin(y2) * (Z.p[0] - A.p[0]) + std::cos(y2) * (Z.p[1] - A.p[1]) - (Z.P[1] - A.P[1]);
    const double ez = Z.p[2] - A.p[2] - (Z.P[2] - A.P[2]);
    const double drift = 100 * std::hypot(ex, ey) / std::max(way, 1.0);
    std::printf("part %d: way %.0f m, position rms %.2f m, end off %.1f m (%.2f %%) height %.1f m, speed x%.3f, velocity rms %.2f m/s, tilt rms %.2f deg, %.0f features\n",
                q, way, std::sqrt(ate / n), std::hypot(ex, ey), drift, ez, sc, nv ? std::sqrt(ve / nv) : 0.0, std::sqrt(tilt / n), feat / n);
    if (q > 0) {
      std::printf("        speed after the start:");
      for (double dt : {0.3, 1.0, 2.0, 5.0, 10.0, 20.0})
        for (size_t i = x0; i < x1; ++i)
          if (a[i].t >= a[x0].t + dt) {
            std::printf("  %.1f s x%.2f", dt, std::hypot(a[i].v[0], a[i].v[1]) / std::max(0.1, std::hypot(a[i].V[0], a[i].V[1])));
            break;
          }
      std::printf("\n");
    }
    if (maxDrift > 0 && (drift > maxDrift || std::fabs(sc - 1) * 100 > maxDrift || !std::isfinite(drift))) bad = true;
  }
  if (maxDrift > 0) std::printf("%s\n", bad ? "FAIL" : "PASS");
  return bad && maxDrift > 0 ? 1 : 0;
}
