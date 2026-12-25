// calibrate.cpp - Camera and camera-IMU calibration from one recording.
//
//   calibrate RECORDING grid.json [options]
//     --tag-mm MM      the printed tag's black edge as measured with a ruler
//     --out DIR        where calib.json etc. go (.)
//     --truth FILE     compare with a known calibration (synth.cpp); exit code
//                      1 if it is not met
//
// RECORDING is what the Pi writes after "pi calib" on the flight computer's
// console: pictures of a printed grid (make_grid.py) and the readings of both
// IMUs while the plane is moved by hand in front of it. Out come
//   calib.json            lens, where the camera sits from the main IMU and how
//                         it is turned, time between camera and IMU, IMU biases
//   calib-backup.json     the same for the backup IMU
//   calib.json.camera     the camera settings it is good for
//
// The optimisers are Basalt's (corner detection, lens, then a smooth motion
// through all pictures and IMU readings). Around them here: one camera (its
// own reader wants two), both IMUs from one recording, the rolling shutter
// (a hand moves the picture by pixels while it is read out), a limit on the
// iterations, and checks that say what to do better instead of writing a bad
// calibration. No window, so it runs on the Pi as well as on a PC.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <map>
#include <set>
#include <sstream>

#include <basalt/calibration/aprilgrid.h>
#include <basalt/calibration/calibration_helper.h>
#include <basalt/io/dataset_io.h>
#include <basalt/optimization/poses_optimize.h>
#include <basalt/optimization/spline_optimize.h>
#include <basalt/serialization/headers_serialization.h>
#include <basalt/utils/common_types.h>

using basalt::TimeCamId;

namespace {
const double kDeg = 180.0 / M_PI;

struct ImuRow { int64_t t; Eigen::Vector3d g, a; };

// One camera, the folder layout of the Pi's recorder.
class Recording : public basalt::VioDataset {
 public:
  bool read(const std::string& dir, int maxPictures) {
    dir_ = dir;
    std::ifstream is(dir + "/mav0/cam0/data.csv");
    std::string line;
    while (std::getline(is, line))
      if (!line.empty() && line[0] != '#') times_.push_back(std::strtoll(line.c_str(), nullptr, 10));
    std::sort(times_.begin(), times_.end());
    times_.erase(std::unique(times_.begin(), times_.end()), times_.end());
    const size_t step = times_.size() / static_cast<size_t>(maxPictures) + 1;
    std::vector<int64_t> some;
    for (size_t i = 0; i < times_.size(); i += step) some.push_back(times_[i]);
    times_.swap(some);
    for (int k = 0; k < 2; ++k) {
      std::ifstream im(dir + "/mav0/imu" + std::to_string(k) + "/data.csv");
      while (std::getline(im, line)) {
        if (line.empty() || line[0] == '#') continue;
        long long t;
        double v[6];
        if (std::sscanf(line.c_str(), "%lld,%lf,%lf,%lf,%lf,%lf,%lf", &t, &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) != 7) continue;
        if (!imu[k].empty() && t <= imu[k].back().t) continue;
        imu[k].push_back({t, {v[0], v[1], v[2]}, {v[3], v[4], v[5]}});
      }
    }
    return !times_.empty();
  }
  size_t get_num_cams() const override { return 1; }
  std::vector<int64_t>& get_image_timestamps() override { return times_; }
  const Eigen::aligned_vector<basalt::AccelData>& get_accel_data() const override { return acc_; }
  const Eigen::aligned_vector<basalt::GyroData>& get_gyro_data() const override { return gyr_; }
  const std::vector<int64_t>& get_gt_timestamps() const override { return gt_; }
  const Eigen::aligned_vector<Sophus::SE3d>& get_gt_pose_data() const override { return gtp_; }
  int64_t get_mocap_to_imu_offset_ns() const override { return 0; }
  std::vector<basalt::ImageData> get_image_data(int64_t t) override {
    std::vector<basalt::ImageData> r(1);
    FILE* f = std::fopen((dir_ + "/mav0/cam0/data/" + std::to_string(t) + ".pgm").c_str(), "rb");
    if (!f) return r;
    int w = 0, h = 0, mx = 0;
    if (std::fscanf(f, "P5 %d %d %d", &w, &h, &mx) == 3 && mx == 255 && std::fgetc(f) != EOF && w > 0 && h > 0 && w <= 4096 && h <= 4096) {
      std::vector<uint8_t> b(static_cast<size_t>(w) * h);
      if (std::fread(b.data(), 1, b.size(), f) == b.size()) {
        r[0].img.reset(new basalt::ManagedImage<uint16_t>(w, h));
        for (size_t i = 0; i < b.size(); ++i) r[0].img->ptr[i] = static_cast<uint16_t>(b[i] << 8);
      }
    }
    std::fclose(f);
    return r;
  }
  std::vector<ImuRow> imu[2];

 private:
  std::string dir_;
  std::vector<int64_t> times_, gt_;
  Eigen::aligned_vector<basalt::AccelData> acc_;
  Eigen::aligned_vector<basalt::GyroData> gyr_;
  Eigen::aligned_vector<Sophus::SE3d> gtp_;
};

// Basalt's optimisers print every step; only the summary below is wanted.
struct Quiet {
  Quiet() : old(std::cout.rdbuf(sink.rdbuf())) {}
  ~Quiet() { std::cout.rdbuf(old); }
  std::ostringstream sink;
  std::streambuf* old;
};

const size_t kMinCorners = 15;
int gProblems = 0;
void problem(const char* fmt, double v = 0) {
  std::printf("  !! ");
  std::printf(fmt, v);
  std::printf("\n");
  ++gProblems;
}

struct Lens {
  basalt::Calibration<double>::Ptr calib;
  basalt::CalibInitPoseMap poses;
  double error = 0;  // mean, pixels
};

bool lens(const std::shared_ptr<Recording>& rec, const basalt::AprilGrid& grid, basalt::CalibCornerMap& corners, int w, int h,
          const basalt::Calibration<double>* from, Lens* out) {
  Quiet q;
  basalt::PosesOptimization opt;
  opt.resetCalib(1, {"ds"});
  if (from) {
    opt.calib->intrinsics[0] = from->intrinsics[0];
  } else {
    // A first guess of the lens from the pictures with most of the grid.
    std::vector<std::pair<size_t, const basalt::CalibCornerData*>> best;
    for (const auto& kv : corners) best.push_back({kv.second.corners.size(), &kv.second});
    std::sort(best.begin(), best.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
    std::vector<double> f;
    Eigen::Vector4d init;
    for (size_t i = 0; i < best.size() && i < 60; ++i)
      if (basalt::CalibHelper::initializeIntrinsics(best[i].second->corners, best[i].second->corner_ids, grid, w, h, init) && std::isfinite(init[0]) &&
          init[0] > 0.2 * w && init[0] < 5 * w)
        f.push_back(init[0]);
    if (f.size() < 3) f.assign(1, 0.5 * w);  // the wide lens of the plan
    std::nth_element(f.begin(), f.begin() + f.size() / 2, f.end());
    init << f[f.size() / 2], f[f.size() / 2], w / 2.0 - 0.5, h / 2.0 - 0.5;
    opt.calib->intrinsics[0].setFromInit(init);
  }
  Eigen::aligned_vector<Eigen::Vector2i> res;
  res.emplace_back(w, h);
  opt.setResolution(res);
  opt.setAprilgridCorners3d(grid.aprilgrid_corner_pos_3d);
  basalt::CalibHelper::initCamPoses(opt.calib, grid.aprilgrid_corner_pos_3d, corners, out->poses);
  size_t used = 0;
  for (const auto& kv : corners) {
    const auto it = out->poses.find(kv.first);
    if (kv.second.corner_ids.size() < kMinCorners || it == out->poses.end() || it->second.num_inliers < kMinCorners * 2 / 3) continue;
    opt.addPoseMeasurement(kv.first.frame_id, it->second.T_a_c);
    opt.addAprilgridMeasurement(kv.first.frame_id, 0, kv.second.corners, kv.second.corner_ids);
    ++used;
  }
  if (used < 20) return false;
  opt.init();
  double e = 0, rep = 0;
  int n = 0;
  for (double huber : {4.0, 1.0})
    for (int i = 0; i < 40; ++i)
      if (opt.optimize(true, huber, 1e-8, e, n, rep)) break;
  out->error = n ? rep / n : 1e9;
  out->calib = opt.calib;
  for (auto& kv : out->poses) {  // the refined ones
    const Sophus::SE3d T = opt.getT_w_i(kv.first.frame_id);
    if (kv.second.num_inliers >= kMinCorners * 2 / 3) kv.second.T_a_c = T * opt.calib->T_i_c[0];
  }
  return std::isfinite(out->error);
}

struct CamImu {
  std::shared_ptr<basalt::SplineOptimization<5, double>> opt;
  double error = 0;
  bool ok = false;
};

bool turning(const Lens& l, const std::vector<ImuRow>& imu, Eigen::Matrix3d* R_i_c, double* corr) {
  // Same turns seen by the camera and felt by the gyro: how one is mounted
  // in the other's axes (least squares).
  std::map<int64_t, const Sophus::SE3d*> p;
  for (const auto& kv : l.poses)
    if (kv.second.num_inliers >= kMinCorners * 2 / 3) p[kv.first.frame_id] = &kv.second.T_a_c;
  std::vector<Eigen::Vector3d> C, G;
  Eigen::Vector3d mc = Eigen::Vector3d::Zero(), mg = mc;
  size_t i = 0;
  for (auto a = p.begin(), b = a; a != p.end() && ++b != p.end(); a = b) {
    const double dt = static_cast<double>(b->first - a->first) * 1e-9;
    if (dt > 0.3) continue;
    Eigen::Vector3d s = Eigen::Vector3d::Zero();
    int n = 0;
    while (i > 0 && imu[i].t > a->first) --i;
    while (i < imu.size() && imu[i].t < a->first) ++i;
    for (; i < imu.size() && imu[i].t <= b->first; ++i, ++n) s += imu[i].g;
    if (n < 3) continue;
    C.push_back((a->second->so3().inverse() * b->second->so3()).log() / dt);
    G.push_back(s / n);
    mc += C.back();
    mg += G.back();
  }
  if (C.size() < 50) return false;
  mc /= static_cast<double>(C.size());
  mg /= static_cast<double>(C.size());
  Eigen::Matrix3d H = Eigen::Matrix3d::Zero();
  for (size_t k = 0; k < C.size(); ++k) H += (C[k] - mc) * (G[k] - mg).transpose();
  const Eigen::JacobiSVD<Eigen::Matrix3d> svd(H, Eigen::ComputeFullU | Eigen::ComputeFullV);
  Eigen::Matrix3d D = Eigen::Matrix3d::Identity();
  D(2, 2) = (svd.matrixV() * svd.matrixU().transpose()).determinant() < 0 ? -1 : 1;
  *R_i_c = svd.matrixV() * D * svd.matrixU().transpose();
  double e = 0, t = 0;
  for (size_t k = 0; k < C.size(); ++k) {
    e += (*R_i_c * (C[k] - mc) - (G[k] - mg)).squaredNorm();
    t += (G[k] - mg).squaredNorm();
  }
  *corr = 1 - e / t;
  return true;
}

CamImu camImu(const std::shared_ptr<Recording>& rec, const std::vector<ImuRow>& imu, const basalt::AprilGrid& grid, const basalt::CalibCornerMap& corners,
              const Lens& l, const Eigen::Matrix3d& R_i_c, int64_t offset0) {
  Quiet q;
  CamImu r;
  r.opt.reset(new basalt::SplineOptimization<5, double>(10000000));
  basalt::SplineOptimization<5, double>& o = *r.opt;
  o.calib.reset(new basalt::Calibration<double>(*l.calib));
  o.resetMocapCalib();
  o.calib->T_i_c[0] = Sophus::SE3d(Eigen::Quaterniond(R_i_c).normalized(), Eigen::Vector3d::Zero());
  o.calib->cam_time_offset_ns = offset0;
  o.calib->accel_noise_std.setConstant(0.016);
  o.calib->gyro_noise_std.setConstant(0.0005);
  o.calib->accel_bias_std.setConstant(0.001);
  o.calib->gyro_bias_std.setConstant(0.0001);
  o.calib->imu_update_rate = static_cast<double>(imu.size() - 1) * 1e9 / static_cast<double>(imu.back().t - imu.front().t);
  o.setAprilgridCorners3d(grid.aprilgrid_corner_pos_3d);
  const std::vector<int64_t>& ts = rec->get_image_timestamps();
  const int64_t t0 = ts.front() - 200000000, t1 = ts.back() + 200000000;
  for (const ImuRow& m : imu) {
    if (m.t < t0 || m.t > t1) continue;
    o.addAccelMeasurement(m.t, m.a);
    o.addGyroMeasurement(m.t, m.g);
  }
  bool g0 = false;
  size_t j = 0;
  for (int64_t t : ts) {
    const auto c = corners.find(TimeCamId(t, 0));
    const auto p = l.poses.find(TimeCamId(t, 0));
    if (c == corners.end() || p == l.poses.end() || c->second.corner_ids.size() < kMinCorners || p->second.num_inliers < kMinCorners * 2 / 3) continue;
    if (t < imu.front().t + 50000000 || t > imu.back().t - 50000000) continue;
    o.addAprilgridMeasurement(t, 0, c->second.corners, c->second.corner_ids);
    const Sophus::SE3d T = p->second.T_a_c * o.calib->T_i_c[0].inverse();
    o.addPoseMeasurement(t, T);
    if (!g0) {
      while (j < imu.size() && imu[j].t < t) ++j;
      if (j < imu.size()) { o.setG(T.so3() * imu[j].a); g0 = true; }
    }
  }
  if (!g0) return r;
  o.init();
  double e = 0, rep = 0;
  int n = 0;
  // First onto the pictures' poses, then the corners themselves, then with
  // the time offset, the lens a last time.
  for (int i = 0; i < 30; ++i)
    if (o.optimize(false, true, false, false, false, false, 4.0, 1e-6, e, n, rep, false)) break;
  for (int i = 0; i < 30; ++i)
    if (o.optimize(false, false, true, false, false, false, 4.0, 1e-6, e, n, rep, false)) break;
  for (int i = 0; i < 40; ++i)
    if (o.optimize(false, false, true, true, false, false, 1.0, 1e-7, e, n, rep, false)) break;
  r.error = n ? rep / n : 1e9;
  r.ok = std::isfinite(r.error) && o.calib->T_i_c[0].matrix().allFinite();
  return r;
}

// Moves every corner to where it would have been had the whole picture been
// taken at once: the rows' own times are known, and so by now is the motion.
void unroll(basalt::CalibCornerMap& seen, basalt::CalibCornerMap* out, CamImu& m, const basalt::AprilGrid& grid, double readoutS, int h) {
  auto& o = *m.opt;
  out->clear();
  const Sophus::SE3d Tci = o.getCamT_i_c(0).inverse();
  for (const auto& kv : seen) {
    basalt::CalibCornerData d = kv.second;
    const int64_t t = kv.first.frame_id + o.getCamTimeOffsetNs(), half = static_cast<int64_t>(readoutS * 0.5e9) + 20000000;
    if (t - half > o.getMinTimeNs() && t + half < o.getMaxTimeNs()) {
      const Sophus::SE3d mid = Tci * o.getT_w_i(t).inverse();
      for (size_t i = 0; i < d.corners.size(); ++i) {
        const Eigen::Vector4d& P = grid.aprilgrid_corner_pos_3d[d.corner_ids[i]];
        const int64_t dt = static_cast<int64_t>(((d.corners[i][1] + 0.5) / h - 0.5) * readoutS * 1e9);
        const Sophus::SE3d row = Tci * o.getT_w_i(t + dt).inverse();
        Eigen::Vector2d a, b;
        if (o.calib->intrinsics[0].project(Eigen::Vector4d(mid * P), a) && o.calib->intrinsics[0].project(Eigen::Vector4d(row * P), b)) d.corners[i] += a - b;
      }
    }
    out->emplace(kv.first, d);
  }
}

// How long the camera takes from the first to the last row: the time that
// explains best how far each corner is from where the motion puts it.
double readoutTime(basalt::CalibCornerMap& seen, CamImu& m, const basalt::AprilGrid& grid, int h) {
  auto& o = *m.opt;
  const Sophus::SE3d Tci = o.getCamT_i_c(0).inverse();
  double ds = 0, ss = 0;
  for (const auto& kv : seen) {
    const int64_t t = kv.first.frame_id + o.getCamTimeOffsetNs();
    if (t - 50000000 < o.getMinTimeNs() || t + 50000000 > o.getMaxTimeNs()) continue;
    const Sophus::SE3d mid = Tci * o.getT_w_i(t).inverse(), later = Tci * o.getT_w_i(t + 1000000).inverse();
    for (size_t i = 0; i < kv.second.corners.size(); ++i) {
      const Eigen::Vector4d& P = grid.aprilgrid_corner_pos_3d[kv.second.corner_ids[i]];
      Eigen::Vector2d a, b;
      if (!o.calib->intrinsics[0].project(Eigen::Vector4d(mid * P), a) || !o.calib->intrinsics[0].project(Eigen::Vector4d(later * P), b)) continue;
      const Eigen::Vector2d d = kv.second.corners[i] - a, s = (b - a) * 1000.0 * ((kv.second.corners[i][1] + 0.5) / h - 0.5);  // per second of read-out
      if (d.norm() > 8) continue;
      ds += d.dot(s);
      ss += s.dot(s);
    }
  }
  return ss > 0 ? ds / ss : 0;
}

double angle(const Sophus::SO3d& a, const Sophus::SO3d& b) { return (a.inverse() * b).log().norm() * kDeg; }

bool save(const std::string& f, const basalt::Calibration<double>& c) {
  std::ofstream os(f);
  cereal::JSONOutputArchive ar(os);
  ar(c);
  return static_cast<bool>(os);
}

}  // namespace

int main(int argc, char** argv) {
  std::vector<std::string> pos;
  double tagMm = 0, readout = 0;
  std::string out = ".", truth;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    const char* v = i + 1 < argc ? argv[i + 1] : "";
    if (a == "--tag-mm") { tagMm = std::atof(v); ++i; }
    else if (a == "--out") { out = v; ++i; }
    else if (a == "--truth") { truth = v; ++i; }
    else pos.push_back(a);
  }
  if (pos.size() != 2) { std::fprintf(stderr, "usage: calibrate RECORDING grid.json [--tag-mm MM] [--out DIR]\n"); return 2; }
  if (!std::ifstream(pos[1])) { std::fprintf(stderr, "no grid description at %s (make_grid.py writes it)\n", pos[1].c_str()); return 2; }
  basalt::AprilGrid grid(pos[1]);
  if (tagMm > 0) {
    const double as = (grid.aprilgrid_corner_pos_3d[1] - grid.aprilgrid_corner_pos_3d[0]).head<3>().norm();
    const double k = tagMm * 1e-3 / as;
    if (k < 0.8 || k > 1.2) { std::fprintf(stderr, "--tag-mm %.1f does not fit the grid (%.1f mm): wrong grid.json, or not millimetres?\n", tagMm, as * 1e3); return 2; }
    for (Eigen::Vector4d& p : grid.aprilgrid_corner_pos_3d) p.head<3>() *= k;
  }
  std::shared_ptr<Recording> rec(new Recording);
  if (!rec->read(pos[0], 700)) { std::fprintf(stderr, "no pictures in %s\n", pos[0].c_str()); return 1; }
  const auto first = rec->get_image_data(rec->get_image_timestamps()[0]);
  if (!first[0].img) { std::fprintf(stderr, "cannot read the pictures in %s\n", pos[0].c_str()); return 1; }
  const int w = static_cast<int>(first[0].img->w), h = static_cast<int>(first[0].img->h);

  std::printf("Looking for the grid in %zu pictures (%d x %d) ...\n", rec->get_image_timestamps().size(), w, h);
  basalt::CalibCornerMap seen, bad;
  {
    Quiet q;
    basalt::CalibHelper::detectCorners(rec, grid, seen, bad);
  }
  size_t good = 0;
  std::set<int> cells;  // 8 x 5 parts of the picture that had corners in them
  for (const auto& kv : seen) {
    if (kv.second.corners.size() < kMinCorners) continue;
    ++good;
    for (const Eigen::Vector2d& c : kv.second.corners)
      cells.insert(std::min(7, static_cast<int>(c[0] * 8 / w)) + 8 * std::min(4, static_cast<int>(c[1] * 5 / h)));
  }
  std::printf("  found in %zu, covering %zu of 40 parts of the picture\n", good, cells.size());
  if (good < 60) { problem("too few pictures with the grid (60 needed): nearer, more light, slower"); return 1; }
  if (cells.size() < 34) problem("the grid was hardly ever in some parts (%.0f of 40 seen): bring it into every corner of the picture", static_cast<double>(cells.size()));

  std::printf("Lens ...\n");
  Lens l;
  if (!lens(rec, grid, seen, w, h, nullptr, &l)) { problem("no lens fits these pictures: is it this grid?"); return 1; }
  std::printf("  corners off by %.3f pixels on average, rolling shutter included\n", l.error);

  bool have[2] = {false, false};
  CamImu ci[2];
  basalt::CalibCornerMap flat;
  for (int k = 0; k < 2; ++k) {
    const char* name = k ? "Backup IMU" : "Main IMU";
    const std::vector<ImuRow>& imu = rec->imu[k];
    if (imu.size() < 1000) {
      if (k == 0) { problem("no readings of the main IMU in the recording"); return 1; }
      std::printf("%s: not in the recording. In flight it is taken as mounted exactly like the main one.\n", name);
      continue;
    }
    Eigen::Vector3d lo = imu[0].g, hi = lo, al = imu[0].a, ah = al;
    for (const ImuRow& m : imu) { lo = lo.cwiseMin(m.g); hi = hi.cwiseMax(m.g); al = al.cwiseMin(m.a); ah = ah.cwiseMax(m.a); }
    std::printf("%s (%zu readings) ...\n", name, imu.size());
    Eigen::Matrix3d R;
    double corr = 0;
    if (!turning(l, imu, &R, &corr) || corr < 0.7) {
      problem("camera and gyro do not see the same turns (%.0f %%): turn it more about all three axes", 100 * std::max(corr, 0.0));
      if (k == 0) return 1;
      continue;
    }
    if ((hi - lo).minCoeff() < 0.8) problem("little turning about one axis (%.1f rad/s from end to end): turn it more", (hi - lo).minCoeff());
    if ((ah - al).minCoeff() < 3) problem("little pushing along one axis (%.1f m/s^2 from end to end): move it faster to and fro, up and down", (ah - al).minCoeff());
    ci[k] = camImu(rec, imu, grid, k ? flat : seen, l, R, 0);
    if (!ci[k].ok) { problem("the fit failed"); if (k == 0) return 1; continue; }
    if (k == 0) {
      // Now the motion is known: take the rolling shutter out, and again.
      for (int again = 0; again < 4; ++again) {
        const double ro = 1e3 * readoutTime(seen, ci[0], grid, h);
        if (again > 1 && std::fabs(ro - readout) < 0.15) break;
        readout = std::max(0.0, ro);
        unroll(seen, &flat, ci[0], grid, readout * 1e-3, h);
        Lens l2;
        if (!lens(rec, grid, flat, w, h, l.calib.get(), &l2)) break;
        l.calib = l2.calib;
        l.poses.swap(l2.poses);
        l.error = l2.error;
        const int64_t off = ci[0].opt->getCamTimeOffsetNs();
        CamImu c2 = camImu(rec, imu, grid, flat, l, ci[0].opt->getCamT_i_c(0).so3().matrix(), off);
        if (!c2.ok) break;
        ci[0] = c2;
      }
      std::printf("  corners off by %.3f pixels, lens alone %.3f (rolling shutter taken out: %.1f ms from the first row to the last)\n", ci[0].error, l.error, readout);
      if (readout < 2 || readout > 35) problem("%.1f ms for a picture cannot be: more turning, please", readout);
      if (ci[0].error > 0.5) problem("that is much (%.2f, good is under 0.3): grid not flat, or blurred pictures", ci[0].error);
    } else {
      std::printf("  corners off by %.3f pixels\n", ci[k].error);
      if (ci[k].error > 0.5) problem("that is much (%.2f)", ci[k].error);
    }
    have[k] = true;
    const auto& c = *ci[k].opt->calib;
    const Sophus::SE3d& T = c.T_i_c[0];
    Eigen::Matrix3d nominal;  // picture right = plane right, picture down = plane down
    nominal << 0, 0, 1, 1, 0, 0, 0, 1, 0;
    const Eigen::Matrix3d M = T.so3().matrix() * nominal.transpose();
    std::printf("  camera %.0f mm ahead of the IMU, %.0f right, %.0f above; tilted %.2f up, %.2f right, rolled %.2f deg\n", 1e3 * T.translation()[0],
                1e3 * T.translation()[1], -1e3 * T.translation()[2], std::asin(std::max(-1.0, std::min(1.0, -M(2, 0)))) * kDeg, std::atan2(M(1, 0), M(0, 0)) * kDeg,
                std::atan2(M(2, 1), M(2, 2)) * kDeg);
    Eigen::Vector3d bg, ba;
    Eigen::Matrix3d s;
    c.calib_gyro_bias.getBiasAndScale(bg, s);
    c.calib_accel_bias.getBiasAndScale(ba, s);
    std::printf("  camera pictures are %.2f ms %s the IMU's clock; gyro off by %.3f %.3f %.3f deg/s, accelerometer by %.3f %.3f %.3f m/s^2\n",
                std::fabs(static_cast<double>(c.cam_time_offset_ns)) * 1e-6, c.cam_time_offset_ns >= 0 ? "behind" : "ahead of", bg[0] * kDeg, bg[1] * kDeg,
                bg[2] * kDeg, ba[0], ba[1], ba[2]);
    if (std::fabs(static_cast<double>(c.cam_time_offset_ns)) > 30e6) problem("%.0f ms between camera and IMU is more than expected", static_cast<double>(c.cam_time_offset_ns) * 1e-6);
    if (T.translation().norm() > 0.5) problem("the camera would be %.2f m from the IMU", T.translation().norm());
    if (ba.norm() > 1.0) problem("the accelerometer would be off by %.1f m/s^2", ba.norm());
  }
  if (have[0] && have[1]) {
    const double a = angle(ci[0].opt->getCamT_i_c(0).so3() , ci[1].opt->getCamT_i_c(0).so3());
    std::printf("The two IMUs are turned %.2f deg against each other.\n", a);
    if (a > 10) problem("%.0f deg between the IMUs: are the axes in the firmware's settings right?", a);
  }

  // For flying: Basalt's noise figures include the motor's shaking and the
  // accelerometer drifting with its temperature (docs/vio.md).
  const std::string name[2] = {out + "/calib.json", out + "/calib-backup.json"};
  for (int k = 0; k < 2; ++k) {
    if (!have[k]) continue;
    basalt::Calibration<double> c = *ci[k].opt->calib;
    c.intrinsics = ci[0].opt->calib->intrinsics;
    c.accel_noise_std.setConstant(0.05);
    c.gyro_noise_std.setConstant(0.002);
    c.accel_bias_std.setConstant(0.0003);
    c.gyro_bias_std.setConstant(0.00003);
    if (gProblems == 0 && !save(name[k], c)) { problem("cannot write there"); break; }
  }
  if (gProblems == 0) {
    std::ifstream cam(pos[0] + "/camera.txt");
    std::string line;
    std::getline(cam, line);
    std::ofstream(name[0] + ".camera") << line << "\n" << "rows_ms " << readout << "\n";
    std::printf("Written: %s%s. Copy to /home/pi/aircraft-vio/ on the Pi.\n", name[0].c_str(), have[1] ? (" and " + name[1]).c_str() : "");
  } else {
    std::printf("%d thing(s) to do better: nothing written.\n", gProblems);
  }

  if (!truth.empty()) {
    bool fail = gProblems > 0;
    for (int k = 0; k < 2; ++k) {
      if (!have[k]) continue;
      std::string tf = truth;
      if (k) tf.replace(tf.rfind(".json"), 5, "-backup.json");
      basalt::Calibration<double> t;
      {
        std::ifstream is(tf);
        cereal::JSONInputArchive ar(is);
        ar(t);
      }
      const auto& c = *ci[k].opt->calib;
      const double turn = angle(c.T_i_c[0].so3(), t.T_i_c[0].so3()), place = (c.T_i_c[0].translation() - t.T_i_c[0].translation()).norm();
      double px = 0;  // the lens: largest difference over the picture
      for (int v = 5; v < h; v += 10)
        for (int u = 5; u < w; u += 10) {
          Eigen::Vector4d b;
          Eigen::Vector2d p;
          if (t.intrinsics[0].unproject(Eigen::Vector2d(u, v), b) && c.intrinsics[0].project(b, p)) px = std::max(px, (p - Eigen::Vector2d(u, v)).norm());
        }
      Eigen::Vector3d g0, g1, a0, a1;
      Eigen::Matrix3d s;
      c.calib_gyro_bias.getBiasAndScale(g0, s);
      t.calib_gyro_bias.getBiasAndScale(g1, s);
      c.calib_accel_bias.getBiasAndScale(a0, s);
      t.calib_accel_bias.getBiasAndScale(a1, s);
      const double ms = std::fabs(static_cast<double>(c.cam_time_offset_ns - t.cam_time_offset_ns)) * 1e-6;
      std::printf("against the truth (%s): turned %.3f deg, placed %.1f mm, lens up to %.2f pixels, time %.2f ms, gyro %.4f deg/s, accelerometer %.3f m/s^2\n",
                  k ? "backup" : "main", turn, place * 1e3, px, ms, (g0 - g1).norm() * kDeg, (a0 - a1).norm());
      fail = fail || !(turn < 0.2) || !(place < 0.01) || !(px < 1.0) || !(ms < 1.0) || !((g0 - g1).norm() * kDeg < 0.05) || !((a0 - a1).norm() < 0.05);
    }
    std::printf("%s\n", fail ? "FAIL" : "PASS");
    return fail ? 1 : 0;
  }
  return gProblems ? 1 : 0;
}
