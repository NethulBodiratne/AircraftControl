// synth.cpp - Draws what the plane's camera would have seen, as a recording
// in the Pi's own layout (recorder.h), so that the VIO and the calibration
// can be tested without flying and with the right answer known.
//
//   synth flight truth.csv OUT        truth.csv from sim/sil.py --truth
//   synth calib  grid.pgm W_m H_m OUT the camera moved in front of a printed grid
//
// Options (after the positional ones):
//   --fx F           focal length at the middle, pixels        (273)
//   --readout MS     first to last row                         (10)
//   --offset MS      IMU clock minus camera time stamps        (0)
//   --mount R,P,Y    camera turned in its mount, degrees       (0,0,0)
//   --mount2 R,P,Y   backup IMU turned against the main one    (0,0,0)
//   --nose DEG       the plane's own nose fills the picture further down than
//                    this below straight ahead (26; 90 = none), flight only
//   --noise DN       picture noise                             (2.5)
//   --from S --to S  part of the flight                        (all)
//   --seconds S      calib: length                             (60)
//   --seed N
// Writes OUT/mav0/... , OUT/truth.csv (camera times, IMU pose and velocity
// in the world, z up) and OUT/camera.json (the true calibration).
//
// The world: grass with paths (a tiled picture, sampled at the size a pixel
// covers), round trees, a far tree line and a cloudy sky. Rows are taken one
// after the other, as the real sensor does. No propeller, no motion blur.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <random>
#include <sstream>
#include <string>
#include <thread>
#include <vector>
#include <sys/stat.h>

namespace {
const int W = 376, H = 240;
const double kPi = 3.14159265358979;

struct V3 { double x = 0, y = 0, z = 0; };
V3 operator+(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
V3 operator-(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
V3 operator*(V3 a, double k) { return {a.x * k, a.y * k, a.z * k}; }
double dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

struct M3 {
  double m[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  V3 operator*(V3 v) const {
    return {m[0] * v.x + m[1] * v.y + m[2] * v.z, m[3] * v.x + m[4] * v.y + m[5] * v.z, m[6] * v.x + m[7] * v.y + m[8] * v.z};
  }
  M3 operator*(const M3& b) const {
    M3 r;
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) r.m[3 * i + j] = m[3 * i] * b.m[j] + m[3 * i + 1] * b.m[3 + j] + m[3 * i + 2] * b.m[6 + j];
    return r;
  }
  M3 t() const {
    M3 r;
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) r.m[3 * i + j] = m[3 * j + i];
    return r;
  }
};
M3 rpy(double r, double p, double y) {  // body to world, z down (roll, pitch, yaw)
  const double cr = cos(r), sr = sin(r), cp = cos(p), sp = sin(p), cy = cos(y), sy = sin(y);
  M3 q;
  const double v[9] = {cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy, cp * sy, sr * sp * sy + cr * cy,
                       cr * sp * sy - sr * cy, -sp, sr * cp, cr * cp};
  std::memcpy(q.m, v, sizeof(v));
  return q;
}
void quat(const M3& R, double q[4]) {  // x y z w
  const double* m = R.m;
  const double tr = m[0] + m[4] + m[8];
  if (tr > 0) {
    const double s = sqrt(tr + 1) * 2;
    q[3] = s / 4; q[0] = (m[7] - m[5]) / s; q[1] = (m[2] - m[6]) / s; q[2] = (m[3] - m[1]) / s;
  } else if (m[0] > m[4] && m[0] > m[8]) {
    const double s = sqrt(1 + m[0] - m[4] - m[8]) * 2;
    q[3] = (m[7] - m[5]) / s; q[0] = s / 4; q[1] = (m[1] + m[3]) / s; q[2] = (m[2] + m[6]) / s;
  } else if (m[4] > m[8]) {
    const double s = sqrt(1 + m[4] - m[0] - m[8]) * 2;
    q[3] = (m[2] - m[6]) / s; q[0] = (m[1] + m[3]) / s; q[1] = s / 4; q[2] = (m[5] + m[7]) / s;
  } else {
    const double s = sqrt(1 + m[8] - m[0] - m[4]) * 2;
    q[3] = (m[3] - m[1]) / s; q[0] = (m[2] + m[6]) / s; q[1] = (m[5] + m[7]) / s; q[2] = s / 4;
  }
}

struct Pose { V3 p; double r, pi, y; };  // IMU in the world (z down), angles unwrapped

struct Opt {
  double fx = 273, readout = 0.010, offset = 0, noise = 2.5, from = 0, to = 1e9, seconds = 60, nose = 26;
  double mount[3] = {0, 0, 0}, mount2[3] = {0, 0, 0};
  int seed = 1;
};
const double kXi = -0.22, kAlpha = 0.58;       // double sphere, a wide lens
const V3 kCam = {0.05, 0.0, -0.04};            // camera from the IMU, body axes

// ---- textures ----
struct Mip {
  std::vector<std::vector<uint8_t>> l;
  int n = 0;  // side of level 0, power of two
  void build(std::vector<uint8_t> a, int side) {
    n = side;
    l.clear();
    l.push_back(std::move(a));
    for (int s = side / 2; s >= 1; s /= 2) {
      const std::vector<uint8_t>& p = l.back();
      std::vector<uint8_t> q(static_cast<size_t>(s) * s);
      for (int y = 0; y < s; ++y)
        for (int x = 0; x < s; ++x)
          q[y * s + x] = static_cast<uint8_t>((p[4 * y * s + 2 * x] + p[4 * y * s + 2 * x + 1] + p[(2 * y + 1) * 2 * s + 2 * x] + p[(2 * y + 1) * 2 * s + 2 * x + 1] + 2) / 4);
      l.push_back(std::move(q));
    }
  }
  float bil(int k, float u, float v) const {  // u, v in level-0 texels, tiled
    const int s = n >> k;
    const float f = 1.0f / static_cast<float>(1 << k);
    u = u * f - 0.5f; v = v * f - 0.5f;
    const float fu = floorf(u), fv = floorf(v);
    const int x = static_cast<int>(fu) & (s - 1), y = static_cast<int>(fv) & (s - 1), x1 = (x + 1) & (s - 1), y1 = (y + 1) & (s - 1);
    const float a = u - fu, b = v - fv;
    const uint8_t* t = l[k].data();
    return (1 - b) * ((1 - a) * t[y * s + x] + a * t[y * s + x1]) + b * ((1 - a) * t[y1 * s + x] + a * t[y1 * s + x1]);
  }
  float at(float u, float v, float size) const {  // size: texels a sample covers
    const float k = std::min(std::max(log2f(std::max(size, 1.0f)), 0.0f), static_cast<float>(l.size() - 1) - 0.001f);
    const int i = static_cast<int>(k);
    return (1 - (k - i)) * bil(i, u, v) + (k - i) * bil(i + 1, u, v);
  }
};

std::vector<uint8_t> noiseTex(int n, std::mt19937& g, float rough) {  // tiled, several sizes of patch
  std::vector<float> a(static_cast<size_t>(n) * n, 0.0f);
  float amp = 1.0f, sum = 0.0f;
  for (int cell = n / 8; cell >= 1; cell /= 2) {
    const int m = n / cell;
    std::vector<float> r(static_cast<size_t>(m) * m);
    std::uniform_real_distribution<float> U(-1, 1);
    for (float& v : r) v = U(g);
    for (int y = 0; y < n; ++y)
      for (int x = 0; x < n; ++x) {
        const int cx = x / cell, cy = y / cell;
        float u = static_cast<float>(x % cell) / cell, v = static_cast<float>(y % cell) / cell;
        u = u * u * (3 - 2 * u); v = v * v * (3 - 2 * v);
        const int c1 = (cx + 1) % m, r1 = (cy + 1) % m;
        a[y * n + x] += amp * ((1 - v) * ((1 - u) * r[cy * m + cx] + u * r[cy * m + c1]) + v * ((1 - u) * r[r1 * m + cx] + u * r[r1 * m + c1]));
      }
    sum += amp * amp / 3;
    amp *= rough;
  }
  std::vector<uint8_t> o(a.size());
  const float k = 34.0f / sqrtf(sum);
  for (size_t i = 0; i < a.size(); ++i) o[i] = static_cast<uint8_t>(std::min(std::max(118.0f + k * a[i], 0.0f), 255.0f));
  return o;
}

struct Ball { V3 c; double r; float tone; };

struct World {
  Mip tex;             // 2048 x 2048
  std::vector<Ball> trees;
  bool grid = false;
  Mip gridTex;
  int gw = 0, gh = 0;  // grid picture inside gridTex
  double gwm = 0, ghm = 0;
};

void bodyToPixelRays(const Opt& o, std::vector<V3>* d, const M3& Ric, int ss) {
  // directions of ss x ss samples per pixel, body axes
  const double fx = o.fx * (1 + kXi), cx = W / 2.0 - 0.5 + 1.7, cy = H / 2.0 - 0.5 - 2.3;
  d->resize(static_cast<size_t>(W * H * ss * ss));
  for (int v = 0; v < H; ++v)
    for (int u = 0; u < W; ++u)
      for (int k = 0; k < ss * ss; ++k) {
        const double mx = (u + (k % ss + 0.5) / ss - 0.5 - cx) / fx, my = (v + (k / ss + 0.5) / ss - 0.5 - cy) / fx;
        const double r2 = mx * mx + my * my;
        const double mz = (1 - kAlpha * kAlpha * r2) / (kAlpha * sqrt(1 - (2 * kAlpha - 1) * r2) + 1 - kAlpha);
        const double s = (mz * kXi + sqrt(mz * mz + (1 - kXi * kXi) * r2)) / (mz * mz + r2);
        V3 c = {s * mx, s * my, s * mz - kXi};
        c = c * (1 / sqrt(dot(c, c)));
        (*d)[(v * W + u) * ss * ss + k] = Ric * c;
      }
}

float shade(const World& w, V3 o, V3 d, float px) {  // px: angle one sample covers
  if (w.grid) {  // the grid stands at y..., facing the camera: plane x = 0, seen along +x
    const double t = -o.x / d.x;
    if (d.x <= 1e-6 || t <= 0) return 90;
    const V3 h = o + d * t;
    const double gx = h.y / w.gwm + 0.5, gy = h.z / w.ghm + 0.5;
    if (gx < 0 || gx >= 1 || gy < 0 || gy >= 1) return 70.0f + 0.25f * w.tex.at(static_cast<float>(h.y * 300), static_cast<float>(h.z * 300), static_cast<float>(t * px * 300));
    return 25.0f + 0.78f * w.gridTex.at(static_cast<float>(gx * w.gw), static_cast<float>(gy * w.gh), static_cast<float>(t * px * w.gw / w.gwm));
  }
  double best = 1e9;
  int hit = -1;
  for (size_t i = 0; i < w.trees.size(); ++i) {
    const V3 oc = w.trees[i].c - o;
    const double b = dot(oc, d);
    if (b <= 0) continue;
    const double q = dot(oc, oc) - b * b, r2 = w.trees[i].r * w.trees[i].r;
    if (q > r2) continue;
    const double t = b - sqrt(r2 - q);
    if (t > 0 && t < best) { best = t; hit = static_cast<int>(i); }
  }
  double tg = d.z > 1e-4 ? -o.z / d.z : 1e9;
  if (hit >= 0 && best < tg) {
    const Ball& b = w.trees[hit];
    const V3 n = (o + d * best - b.c) * (1 / b.r);
    const float u = static_cast<float>((atan2(n.y, n.x) + hit) * b.r / 0.03), v = static_cast<float>((n.z + 1) * b.r / 0.03);
    const float s = static_cast<float>(best * px / 0.03);
    return b.tone * (0.55f + 0.45f * static_cast<float>(0.5 - 0.5 * n.z)) * (0.2f + w.tex.at(u, v, s) / 118.0f * 0.8f);
  }
  if (tg < 900) {
    const V3 h = o + d * tg;
    const float fp = static_cast<float>(tg * px / sqrt(std::max(d.z, 0.02)));  // between the short and the long side
    float g = 0.55f * (w.tex.at(static_cast<float>(h.x / 0.02), static_cast<float>(h.y / 0.02), fp / 0.02f) - 118.0f) +
              0.8f * (w.tex.at(static_cast<float>(h.x / 0.23) + 700, static_cast<float>(h.y / 0.23), fp / 0.23f) - 118.0f);
    float base = 105;
    // paths: two crossing the field, sharp edges
    const double a = fabs(h.y + 14 + 6 * sin(h.x * 0.03)), b = fabs(h.x - 35 - 9 * sin(h.y * 0.025));
    if (a < 1.3 || b < 1.3) { base = 165; g *= 0.5f; }
    const float haze = static_cast<float>(std::min(tg / 900, 1.0));
    return (base + g) * (1 - haze) + 150 * haze;
  }
  const double az = atan2(d.y, d.x), el = -d.z;
  const float line = 0.025f + 0.0004f * (w.tex.at(static_cast<float>(az * 326), 300, px * 326) - 100.0f);
  if (el < line) return 62.0f + 0.35f * w.tex.at(static_cast<float>(az * 1300), static_cast<float>(el * 1300), px * 1300);
  return std::min(255.0f, 205.0f - 40.0f * static_cast<float>(el) + 0.25f * w.tex.at(static_cast<float>(az * 326), static_cast<float>(el * 700), 4 + px * 326));
}

bool mkdirs(const std::string& p) {
  for (size_t i = 1; i <= p.size(); ++i)
    if (i == p.size() || p[i] == '/') mkdir(p.substr(0, i).c_str(), 0755);
  struct stat s;
  return stat(p.c_str(), &s) == 0;
}

bool loadPgm(const char* f, std::vector<uint8_t>* a, int* w, int* h) {
  FILE* fp = std::fopen(f, "rb");
  if (!fp) return false;
  int mx = 0;
  const bool ok = std::fscanf(fp, "P5 %d %d %d", w, h, &mx) == 3 && mx == 255 && std::fgetc(fp) != EOF && *w > 0 && *h > 0 && *w < 20000 && *h < 20000;
  if (ok) {
    a->resize(static_cast<size_t>(*w) * *h);
    if (std::fread(a->data(), 1, a->size(), fp) != a->size()) { std::fclose(fp); return false; }
  }
  std::fclose(fp);
  return ok;
}

struct Imu { double t; V3 g, a, g2, a2; bool ok, has2; };

}  // namespace

int main(int argc, char** argv) {
  std::vector<std::string> pos;
  Opt o;
  auto three = [](const char* s, double v[3]) { std::sscanf(s, "%lf,%lf,%lf", &v[0], &v[1], &v[2]); };
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a.rfind("--", 0) != 0) { pos.push_back(a); continue; }
    if (i + 1 >= argc) break;
    const char* v = argv[++i];
    if (a == "--fx") o.fx = atof(v);
    else if (a == "--readout") o.readout = atof(v) * 1e-3;
    else if (a == "--offset") o.offset = atof(v) * 1e-3;
    else if (a == "--nose") o.nose = atof(v);
    else if (a == "--noise") o.noise = atof(v);
    else if (a == "--from") o.from = atof(v);
    else if (a == "--to") o.to = atof(v);
    else if (a == "--seconds") o.seconds = atof(v);
    else if (a == "--seed") o.seed = atoi(v);
    else if (a == "--mount") three(v, o.mount);
    else if (a == "--mount2") three(v, o.mount2);
    else { std::fprintf(stderr, "unknown option %s\n", a.c_str()); return 2; }
  }
  const bool calib = !pos.empty() && pos[0] == "calib";
  if (pos.size() != (calib ? 5u : 3u)) { std::fprintf(stderr, "see the top of synth.cpp\n"); return 2; }
  const std::string out = pos.back();
  std::mt19937 rng(static_cast<unsigned>(o.seed));
  std::normal_distribution<double> N(0, 1);
  std::uniform_real_distribution<double> U(0, 1);

  World w;
  w.tex.build(noiseTex(2048, rng, 0.72f), 2048);
  std::vector<Pose> pose;   // at the IMU's times
  std::vector<Imu> imu;
  V3 bias[4];               // calib: the true ones, gyro and accelerometer, main and backup
  double dt = 0.005;
  if (calib) {
    std::vector<uint8_t> g;
    if (!loadPgm(pos[1].c_str(), &g, &w.gw, &w.gh)) { std::fprintf(stderr, "cannot read %s\n", pos[1].c_str()); return 1; }
    w.grid = true;
    w.gwm = atof(pos[2].c_str());
    w.ghm = atof(pos[3].c_str());
    int n = 1;
    while (n < w.gw || n < w.gh) n *= 2;
    std::vector<uint8_t> sq(static_cast<size_t>(n) * n, 255);
    for (int y = 0; y < w.gh; ++y) std::memcpy(&sq[static_cast<size_t>(y) * n], &g[static_cast<size_t>(y) * w.gw], w.gw);
    w.gridTex.build(std::move(sq), n);
    // By hand: every axis turned and pushed, the grid kept in the picture.
    const double dist = std::max(w.gwm / (W / o.fx), w.ghm / (H / o.fx)) * 1.12;
    double ph[12];
    for (double& p : ph) p = U(rng) * 2 * kPi;
    auto at = [&](double t) {
      const double e = std::min(1.0, std::min(t, o.seconds - t) / 2.0), s = e * e * (3 - 2 * e);
      Pose q;
      q.p = {-dist + s * 0.22 * dist * sin(2 * kPi * 0.43 * t + ph[0]) , s * 0.32 * w.gwm * sin(2 * kPi * 0.31 * t + ph[1]) + s * 0.05 * sin(2 * kPi * 1.3 * t + ph[6]),
             s * 0.30 * w.ghm * sin(2 * kPi * 0.37 * t + ph[2]) + s * 0.05 * sin(2 * kPi * 1.1 * t + ph[7])};
      q.r = s * 0.45 * sin(2 * kPi * 0.47 * t + ph[3]);
      q.pi = atan2(q.p.z, -q.p.x) * 0.8 + s * 0.16 * sin(2 * kPi * 0.71 * t + ph[4]);
      q.y = -atan2(q.p.y, -q.p.x) * 0.8 + s * 0.16 * sin(2 * kPi * 0.59 * t + ph[5]);
      return q;
    };
    const V3 bg = {0.012 * N(rng), 0.012 * N(rng), 0.012 * N(rng)}, ba = {0.08 * N(rng), 0.08 * N(rng), 0.08 * N(rng)};
    const V3 bg2 = {0.015 * N(rng), 0.015 * N(rng), 0.015 * N(rng)}, ba2 = {0.12 * N(rng), 0.12 * N(rng), 0.12 * N(rng)};
    bias[0] = bg; bias[1] = ba; bias[2] = bg2; bias[3] = ba2;
    const int n2 = static_cast<int>(o.seconds / dt);
    for (int i = 0; i < n2; ++i) {
      const double t = i * dt, h = 1e-3;
      const Pose a = at(t), l = at(t - h), r = at(t + h);
      const M3 R = rpy(a.r, a.pi, a.y), dR = rpy(l.r, l.pi, l.y).t() * rpy(r.r, r.pi, r.y);
      const V3 om = V3{(dR.m[7] - dR.m[5]) / 2, (dR.m[2] - dR.m[6]) / 2, (dR.m[3] - dR.m[1]) / 2} * (1 / (2 * h));
      const V3 acc = (l.p + r.p - a.p * 2) * (1 / (h * h));
      const V3 f = R.t() * (acc - V3{0, 0, 9.80665});
      auto nz = [&](double s) { return V3{s * N(rng), s * N(rng), s * N(rng)}; };
      pose.push_back(a);
      imu.push_back({t, om + bg + nz(0.003), f + ba + nz(0.04), om + bg2 + nz(0.005), f + ba2 + nz(0.06), true, i % 2 == 0});
    }
  } else {
    std::ifstream is(pos[1]);
    std::string line;
    std::getline(is, line);
    double py = 0, prevYaw = 0;
    bool first = true;
    while (std::getline(is, line)) {
      std::stringstream ss(line);
      std::vector<double> v;
      std::string c;
      while (std::getline(ss, c, ',')) v.push_back(atof(c.c_str()));
      if (v.size() < 27) continue;
      if (!first) py += remainder(v[6] - prevYaw, 2 * kPi); else py = v[6];
      prevYaw = v[6];
      first = false;
      if (v[0] < o.from || v[0] > o.to) continue;
      // The simulated accelerometer sits at JSBSim's EYEPOINT, not at the CG.
      const M3 R = rpy(v[4], v[5], py);
      Pose q;
      q.p = V3{v[1], v[2], v[3]} + R * V3{0.228, 0, -0.035};
      q.r = v[4]; q.pi = v[5]; q.y = py;
      pose.push_back(q);
      imu.push_back({v[0], {v[14], v[15], v[16]}, {v[17], v[18], v[19]}, {v[21], v[22], v[23]}, {v[24], v[25], v[26]}, v[13] > 0.5, v[20] > 0.5});
    }
    if (pose.size() < 100) { std::fprintf(stderr, "no motion in %s\n", pos[1].c_str()); return 1; }
    dt = (imu.back().t - imu.front().t) / static_cast<double>(imu.size() - 1);
    // Trees around the field, none on the way.
    for (int k = 0; k < 4000 && w.trees.size() < 130; ++k) {
      const double x = -330 + 480 * U(rng), y = -200 + 480 * U(rng), r = 1.8 + 2.8 * U(rng);
      bool ok = true;
      for (size_t i = 0; i < pose.size() && ok; i += 20) ok = hypot(pose[i].p.x - x, pose[i].p.y - y) > r + 7;
      if (ok) w.trees.push_back({{x, y, -(0.9 * r + 2.5 * U(rng))}, r, static_cast<float>(60 + 50 * U(rng))});
    }
  }
  if (!mkdirs(out + "/mav0/cam0/data") || !mkdirs(out + "/mav0/imu0") || !mkdirs(out + "/mav0/imu1")) return 1;

  const double D = kPi / 180;
  M3 axes;  // camera (x right, y down, z ahead) in body axes
  const double ax[9] = {0, 0, 1, 1, 0, 0, 0, 1, 0};
  std::memcpy(axes.m, ax, sizeof(ax));
  const M3 Ric = rpy(o.mount[0] * D, o.mount[1] * D, o.mount[2] * D) * axes;
  const M3 R2 = rpy(o.mount2[0] * D, o.mount2[1] * D, o.mount2[2] * D);  // backup IMU axes in body axes
  const int ss = 2;
  std::vector<V3> rays;
  bodyToPixelRays(o, &rays, Ric, ss);
  const float px = static_cast<float>(1.0 / (o.fx * ss));

  // IMU files: the clock starts at 1000 s.
  const double T0 = 1000.0;
  auto ns = [&](double t) { return static_cast<long long>(llround((t + T0) * 1e9)); };
  FILE* f0 = std::fopen((out + "/mav0/imu0/data.csv").c_str(), "w");
  FILE* f1 = std::fopen((out + "/mav0/imu1/data.csv").c_str(), "w");
  FILE* fc = std::fopen((out + "/mav0/cam0/data.csv").c_str(), "w");
  FILE* ft = std::fopen((out + "/truth.csv").c_str(), "w");
  if (!f0 || !f1 || !fc || !ft) return 1;
  std::fputs("#timestamp [ns],w_x,w_y,w_z,a_x,a_y,a_z\n", f0);
  std::fputs("#timestamp [ns],w_x,w_y,w_z,a_x,a_y,a_z\n", f1);
  std::fputs("#timestamp [ns],filename\n", fc);
  std::fputs("#t_ns,x,y,z,qx,qy,qz,qw,vx,vy,vz\n", ft);
  for (const Imu& m : imu) {
    if (m.ok) std::fprintf(f0, "%lld,%.7f,%.7f,%.7f,%.6f,%.6f,%.6f\n", ns(m.t), m.g.x, m.g.y, m.g.z, m.a.x, m.a.y, m.a.z);
    const V3 g = R2.t() * m.g2, a = R2.t() * m.a2;
    if (m.has2) std::fprintf(f1, "%lld,%.7f,%.7f,%.7f,%.6f,%.6f,%.6f\n", ns(m.t), g.x, g.y, g.z, a.x, a.y, a.z);
  }
  auto poseAt = [&](double t) {
    const double u = std::min(std::max((t - imu.front().t) / dt, 0.0), static_cast<double>(pose.size()) - 1.001);
    const size_t i = static_cast<size_t>(u);
    const double f = u - static_cast<double>(i);
    const Pose &a = pose[i], &b = pose[i + 1];
    Pose q;
    q.p = a.p * (1 - f) + b.p * f;
    q.r = a.r + remainder(b.r - a.r, 2 * kPi) * f;
    q.pi = a.pi * (1 - f) + b.pi * f;
    q.y = a.y * (1 - f) + b.y * f;
    return q;
  };
  std::vector<double> times;
  for (double t = imu.front().t + 0.1; t < imu.back().t - 0.1; t += 0.05) times.push_back(t);
  for (double t : times) {
    std::fprintf(fc, "%lld,%lld.pgm\n", ns(t - o.offset), ns(t - o.offset));
    const Pose q = poseAt(t);
    const V3 v = (poseAt(t + 0.01).p - poseAt(t - 0.01).p) * 50.0;
    M3 up;  // z down -> z up (half a turn about x), as frames.h
    up.m[4] = up.m[8] = -1;
    double k[4];
    quat(up * rpy(q.r, q.pi, q.y), k);
    std::fprintf(ft, "%lld,%.5f,%.5f,%.5f,%.7f,%.7f,%.7f,%.7f,%.4f,%.4f,%.4f\n", ns(t), q.p.x, -q.p.y, -q.p.z, k[0], k[1], k[2], k[3], v.x, -v.y, -v.z);
  }
  std::fclose(f0); std::fclose(f1); std::fclose(fc); std::fclose(ft);
  // The true calibration, in the format of Basalt.
  {
    const M3 Ric2 = R2.t() * Ric;
    const V3 p2 = R2.t() * kCam;
    for (int b = 0; b < 2; ++b) {
      double k[4];
      quat(b ? Ric2 : Ric, k);
      const V3 p = b ? p2 : kCam;
      const V3 sg = b ? R2.t() * bias[2] : bias[0], sa = b ? R2.t() * bias[3] : bias[1];
      std::ofstream js(out + (b ? "/camera-backup.json" : "/camera.json"));
      js.precision(9);
      js << "{\"value0\": {\"T_imu_cam\": [{\"px\": " << p.x << ", \"py\": " << p.y << ", \"pz\": " << p.z << ", \"qx\": " << k[0] << ", \"qy\": " << k[1]
         << ", \"qz\": " << k[2] << ", \"qw\": " << k[3] << "}], \"intrinsics\": [{\"camera_type\": \"ds\", \"intrinsics\": {\"fx\": " << o.fx * (1 + kXi)
         << ", \"fy\": " << o.fx * (1 + kXi) << ", \"cx\": " << W / 2.0 - 0.5 + 1.7 << ", \"cy\": " << H / 2.0 - 0.5 - 2.3 << ", \"xi\": " << kXi
         << ", \"alpha\": " << kAlpha << "}}], \"resolution\": [[" << W << ", " << H << "]], \"vignette\": [], "
         << "\"calib_accel_bias\": [" << sa.x << "," << sa.y << "," << sa.z << ",0,0,0,0,0,0], \"calib_gyro_bias\": [" << sg.x << "," << sg.y << "," << sg.z
         << ",0,0,0,0,0,0,0,0,0], \"imu_update_rate\": " << (b ? 100 : 200) << ".0, "
         << "\"accel_noise_std\": [0.03,0.03,0.03], \"gyro_noise_std\": [0.002,0.002,0.002], \"accel_bias_std\": [0.002,0.002,0.002], "
         << "\"gyro_bias_std\": [0.0001,0.0001,0.0001], \"cam_time_offset_ns\": " << static_cast<long long>(o.offset * 1e9) << "}}\n";
    }
  }
  const int nt = std::max(1u, std::thread::hardware_concurrency());
  std::vector<std::thread> th;
  for (int k = 0; k < nt; ++k)
    th.emplace_back([&, k] {
      std::vector<uint8_t> img(W * H);
      World lw = w;  // only the trees near enough to matter, picked per picture
      for (size_t i = k; i < times.size(); i += nt) {
        std::mt19937 g(static_cast<unsigned>(o.seed * 7919 + i));
        std::normal_distribution<float> nn(0, static_cast<float>(o.noise));
        const Pose mid = poseAt(times[i]);
        lw.trees.clear();
        const V3 fwd = rpy(mid.r, mid.pi, mid.y) * V3{1, 0, 0};
        for (const Ball& b : w.trees)
          if (dot(b.c - mid.p, fwd) > -b.r && dot(b.c - mid.p, b.c - mid.p) < 300 * 300) lw.trees.push_back(b);
        for (int v = 0; v < H; ++v) {
          const Pose q = poseAt(times[i] + ((v + 0.5) / H - 0.5) * o.readout);
          const M3 R = rpy(q.r, q.pi, q.y);
          const V3 c = q.p + R * kCam;
          for (int u = 0; u < W; ++u) {
            float s = 0;
            const V3* d = &rays[(v * W + u) * ss * ss];
            // The nose moves with the camera: painted, with seams and dirt on
            // it that a tracker likes only too well.
            for (int j = 0; j < ss * ss; ++j) {
              const double down = asin(d[j].z);
              if (!calib && down > o.nose * kPi / 180)
                s += 80.0f + 0.9f * lw.tex.at(static_cast<float>(atan2(d[j].y, d[j].z) * 700), static_cast<float>(down * 500), 700 * px) - 40.0f;
              else
                s += shade(lw, c, R * d[j], px);
            }
            const float e = s / (ss * ss) + nn(g);
            img[v * W + u] = static_cast<uint8_t>(std::min(std::max(e + 0.5f, 0.0f), 255.0f));
          }
        }
        FILE* f = std::fopen((out + "/mav0/cam0/data/" + std::to_string(ns(times[i] - o.offset)) + ".pgm").c_str(), "wb");
        if (!f) return;
        std::fprintf(f, "P5\n%d %d\n255\n", W, H);
        std::fwrite(img.data(), 1, img.size(), f);
        std::fclose(f);
      }
    });
  for (std::thread& t : th) t.join();
  std::printf("%zu pictures, %zu IMU samples in %s\n", times.size(), imu.size(), out.c_str());
  return 0;
}
