// backend_basalt.cpp - Basalt (TU Munich) monocular-inertial VIO.
//
// Built only with -DWITH_BASALT=ON on the Pi (see README). Basalt runs its
// optical flow and its estimator on their own threads (TBB, limited to
// cfg.threads); this class feeds them and collects the results.
//
// "Light" (the default): one point per 40 x 40 pixels (about 40 of them),
// 5 key frames, 3 iterations. "Medium": 28 x 28, 7 and 5. docs/vio.md has the
// comparison on drawn flights that chose them (tools/synth.cpp, replay.cpp).
// Basalt itself is built from basalt/ with plane.patch. A Basalt JSON file
// (basalt_config) replaces the built-in values, basalt_set single ones.
#ifdef WITH_BASALT
#include <atomic>
#include <deque>
#include <mutex>
#include <sys/eventfd.h>
#include <unistd.h>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <thread>

#include <basalt/calibration/calibration.hpp>
#include <basalt/optical_flow/optical_flow.h>
#include <basalt/serialization/headers_serialization.h>
#include <basalt/utils/vio_config.h>
#include <basalt/vi_estimator/vio_estimator.h>
#include <tbb/concurrent_queue.h>
#include <tbb/global_control.h>
#include <tbb/task_scheduler_observer.h>

#include "affinity.h"
#include "pool.h"
#include "vio_backend.h"

namespace vio {
namespace {

// TBB's worker threads (Basalt's parallel loops) go to cores 2-3 with the
// estimator, away from the tracking thread (core 1) and the main loop (0).
class WorkerPinner : public tbb::task_scheduler_observer {
 public:
  WorkerPinner() { observe(true); }
  ~WorkerPinner() override { observe(false); }
  void on_scheduler_entry(bool worker) override {
    if (worker) pinThisThread({2, 3});
  }
};

class BasaltBackend : public VioBackend {
 public:
  explicit BasaltBackend(const Config& cfg) : cfg_(cfg) { efd_ = eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC); }
  ~BasaltBackend() override {
    stop();
    if (efd_ >= 0) close(efd_);
  }
  int resultFd() const override { return efd_; }
  const char* name() const override { return "basalt"; }

  bool start(int quality, int imuId, std::string* err) override {
    stop();
    if (!calibLoaded_) {
      if (!load(cfg_.calib, &calib_[0], err)) return false;
      std::string none;
      backupOwn_ = !cfg_.calibBackup.empty() && load(cfg_.calibBackup, &calib_[1], &none);
      if (!backupOwn_) {  // no calibration of its own: take it as mounted exactly like the main one
        calib_[1] = calib_[0];
        calib_[1].calib_accel_bias.getParam().setZero();
        calib_[1].calib_gyro_bias.getParam().setZero();
        calib_[1].imu_update_rate = 100;
      }
      // The calibration measured the camera's read-out time too.
      rowsMs_ = static_cast<double>(cfg_.readoutMs);
      std::ifstream cam(cfg_.calib + ".camera");
      std::string line;
      while (std::getline(cam, line))
        if (line.compare(0, 8, "rows_ms ") == 0) rowsMs_ = std::atof(line.c_str() + 8);
      toMain_ = (calib_[0].T_i_c[0].so3() * calib_[1].T_i_c[0].so3().inverse()).matrix();
      calibLoaded_ = true;
    }
    id_ = imuId ? 1 : 0;
    basalt::VioConfig& vc = vc_;
    vc = basalt::VioConfig();  // Basalt's defaults, then the Pi settings
    if (!cfg_.basaltConfig.empty()) {
      vc.load(cfg_.basaltConfig);
    } else {
      vc.optical_flow_type = "frame_to_frame";
      vc.optical_flow_detection_grid_size = quality ? cfg_.mediumGrid : cfg_.lightGrid;
      vc.optical_flow_levels = 3;
      vc.optical_flow_max_iterations = 5;
      vc.vio_max_states = 3;
      vc.vio_max_kfs = quality ? 7 : 5;
      vc.vio_max_iterations = quality ? 5 : 3;
      // Corners weaker than this are the sensor's noise; they are tracked
      // from picture to picture all the same and pull the estimate about.
      vc.optical_flow_min_threshold = 10;
      // Basalt fixes the first position and heading with a weight of 1e8. In
      // single precision that drowns what the later pictures say.
      vc.vio_init_pose_weight = 1e4;
      vc.vio_debug = false;
    }
    if (!overrides(cfg_.basaltSet, &vc, err)) return false;
    vc.vio_enforce_realtime = cfg_.realtime;  // live camera: drop work rather than lag
    if (cfg_.vioSkipFrames > 1) vc.optical_flow_skip_frames = cfg_.vioSkipFrames;
    tbb_.reset(new tbb::global_control(tbb::global_control::max_allowed_parallelism, cfg_.threads));
    pin_ = cfg_.pinThreads && onlineCores() >= 4;
    if (pin_ && !pinner_) pinner_.reset(new WorkerPinner());
    // Each Basalt thread starts inside its constructor or initialize() and
    // takes the cores of the thread that started it: pin around those calls.
    if (pin_) pinThisThread({1});
    flow_ = basalt::OpticalFlowFactory::getOpticalFlow(vc, calib_[id_]);
    flow_->input_queue.set_capacity(2);  // Basalt's own 10 would be half a second of old pictures
    if (pin_) pinThisThread({0});  // back to the main loop's core (the two helper threads below stay here)
    begun_ = false;
    startNs_ = INT64_MAX;
    // Optical flow -> our tap (counts features) -> estimator.
    flow_->output_queue = &flowOut_;
    quit_ = false;
    tap_ = std::thread([this] {
      basalt::OpticalFlowResult::Ptr r;
      for (;;) {
        flowOut_.pop(r);
        if (!r || quit_) {
          if (begun_) {
            basalt::OpticalFlowResult::Ptr o;
            while (!est_->vision_data_queue.try_push(nullptr)) est_->vision_data_queue.try_pop(o);
          }
          return;
        }
        r = outside(r);
        features_ = r->observations.empty() ? 0 : static_cast<int>(r->observations[0].size());
        // Tracked before the estimator starts: the points are there when it does.
        if (r->t_ns > startNs_) est_->vision_data_queue.push(unroll(r));
      }
    });
    // Results: wait for Basalt's output here and wake the main loop.
    out_ = std::thread([this] {
      basalt::PoseVelBiasState<double>::Ptr st;
      for (;;) {
        stateOut_.pop(st);
        if (!st || quit_) return;
        {
          std::lock_guard<std::mutex> l(m_);
          if (results_.size() > 8) results_.pop_front();  // main loop stalled: keep the newest
          results_.push_back(st);
        }
        const uint64_t one = 1;
        if (write(efd_, &one, sizeof(one)) < 0) {
        }
      }
    });
    running_ = true;
    return true;
  }

  // The estimator, from a known motion (known-start.patch) or, if s.warm is
  // false, as Basalt starts by itself.
  void begin(const VioStart& s) override {
    if (!running_ || begun_) return;
    basalt::VioConfig vc = vc_;
    auto weight = [](double sd) { return 1.0 / (sd * sd); };
    vc.vio_init_bg_weight = weight(s.bgSd);
    // An accelerometer that was never calibrated is off by more.
    const bool measured = !calib_[id_].calib_accel_bias.getParam().isZero();
    vc.vio_init_ba_weight = weight((measured ? s.baSd : std::max(s.baSd, 0.2)) * tuneBa_);
    vc.vio_init_vel_weight = s.velSd > 0 ? weight(s.velSd) : 0;
    vc.vio_init_tilt_weight = s.tiltSd > 0 ? weight(s.tiltSd) : 0;
    if (pin_) pinThisThread({2, 3});
    // Single precision (Basalt's own default): the Cortex-A53 does four
    // floats per NEON instruction against two doubles. As accurate as double
    // with the starting weight above, and only with it (docs/vio.md).
    est_ = basalt::VioEstimatorFactory::getVioEstimator(vc, calib_[id_], basalt::constants::g, true, cfg_.vioDouble);
    est_->out_state_queue = &stateOut_;
    const Eigen::Vector3d bg(s.bg[0], s.bg[1], s.bg[2]), ba(s.ba[0], s.ba[1], s.ba[2]);
    if (s.warm) {
      Eigen::Matrix3d R;
      for (int i = 0; i < 9; ++i) R(i / 3, i % 3) = s.R[i];
      if (id_) R = R * toMain_;  // body axes of the IMU in use
      const Sophus::SE3d T(Eigen::Quaterniond(R).normalized(), Eigen::Vector3d(s.pos[0], s.pos[1], s.pos[2]));
      est_->initialize(s.tNs, T, Eigen::Vector3d(s.vel[0], s.vel[1], s.vel[2]), bg, ba);
    } else {
      est_->initialize(bg, ba);
    }
    if (pin_) pinThisThread({0});
    begun_ = true;
    startNs_ = s.tNs;  // last: from here on the tap passes pictures
  }
  bool begun() const override { return running_ && begun_; }

  void stop() override {
    if (!running_) return;
    quit_ = true;
    // An end mark into each input, also when it is full (Basalt behind or
    // stuck behind it): what still waits there is thrown away. Then every
    // thread is waited for BEFORE its queues are emptied: emptying them first
    // takes the end mark away from a thread that has not seen it yet, and it
    // waits for ever, and the main loop with it.
    basalt::OpticalFlowInput::Ptr in;
    while (!flow_->input_queue.try_push(nullptr)) flow_->input_queue.try_pop(in);
    if (begun_) {
      basalt::ImuData<double>::Ptr d;
      while (!est_->imu_data_queue.try_push(nullptr)) est_->imu_data_queue.try_pop(d);
    }
    if (tap_.joinable()) tap_.join();  // ends with the flow's own end mark, passes one on
    if (begun_) {
      est_->maybe_join();
      est_->drain_input_queues();
    }
    stateOut_.push(nullptr);
    if (out_.joinable()) out_.join();
    basalt::PoseVelBiasState<double>::Ptr s;
    while (stateOut_.try_pop(s)) {
    }
    {
      std::lock_guard<std::mutex> l(m_);
      results_.clear();
    }
    est_.reset();
    flow_.reset();
    basalt::OpticalFlowResult::Ptr f;
    while (flowOut_.try_pop(f)) {
    }
    tbb_.reset();
    begun_ = false;
    running_ = false;
  }

  bool running() const override { return running_; }

  void imu(int64_t tNs, const float g[3], const float a[3]) override {
    if (!running_) return;
    {
      double G[3], A[3];
      corrected(id_, g, a, false, G, A);
      std::lock_guard<std::mutex> l(gm_);
      gyros_.push_back({tNs, Eigen::Vector3d(G[0], G[1], G[2])});
      if (gyros_.size() > 100) gyros_.pop_front();
    }
    if (!begun_) return;
    // Basalt's IMU queue takes ImuData<double>: the type is fixed by Basalt.
    basalt::ImuData<double>::Ptr d = imuPool_.get([] { return new basalt::ImuData<double>; }, 512);
    d->t_ns = tNs;
    d->gyro = Eigen::Vector3d(g[0], g[1], g[2]);
    d->accel = Eigen::Vector3d(a[0], a[1], a[2]);
    if (cfg_.realtime) est_->imu_data_queue.try_push(d);
    else est_->imu_data_queue.push(d);
  }

  void height(double h, double sd) override {
    if (!running_ || !begun_) return;
    est_->ground_height = h;
    est_->ground_height_sd = sd;
  }

  void frame(int64_t tNs, const uint8_t* img, int w, int h, int stride) override {
    if (!running_) return;
    basalt::OpticalFlowInput::Ptr in(new basalt::OpticalFlowInput);
    in->t_ns = tNs;
    in->img_data.resize(1);
    auto make = [w, h] { return new basalt::ManagedImage<uint16_t>(w, h); };
    in->img_data[0].img = imgPool_.get(make, 8);
    if (static_cast<int>(in->img_data[0].img->w) != w || static_cast<int>(in->img_data[0].img->h) != h) {
      imgPool_.clear();  // image size changed: start the pool again
      in->img_data[0].img = imgPool_.get(make, 8);
    }
    basalt::ManagedImage<uint16_t>& m = *in->img_data[0].img;
    for (int y = 0; y < h; ++y) {
      const uint8_t* s = img + y * stride;
      uint16_t* d = m.ptr + y * m.pitch / sizeof(uint16_t);
      for (int x = 0; x < w; ++x) d[x] = static_cast<uint16_t>(s[x] << 8);
    }
    // Basalt is behind: the oldest waiting picture makes room. What is worked
    // on next is always the newest there is.
    if (!cfg_.realtime) {
      flow_->input_queue.push(in);
      return;
    }
    basalt::OpticalFlowInput::Ptr old;
    while (!flow_->input_queue.try_push(in) && flow_->input_queue.try_pop(old)) {
    }
  }

  bool poll(VioResult* r) override {
    if (!running_) return false;
    uint64_t v;
    if (read(efd_, &v, sizeof(v)) < 0) {
    }
    basalt::PoseVelBiasState<double>::Ptr s;
    {
      std::lock_guard<std::mutex> l(m_);
      if (results_.empty()) return false;
      s = results_.front();
      results_.pop_front();
    }
    if (!s) return false;
    r->tNs = s->t_ns;
    const Eigen::Vector3d p = s->T_w_i.translation();
    Eigen::Matrix3d R = s->T_w_i.so3().matrix();
    if (id_) R = R * toMain_.transpose();  // the main IMU's axes, whichever is in use
    for (int i = 0; i < 3; ++i) {
      r->pos[i] = p[i];
      r->vel[i] = s->vel_w_i[i];
      r->bg[i] = s->bias_gyro[i];
      r->ba[i] = s->bias_accel[i];
      for (int j = 0; j < 3; ++j) r->R[i * 3 + j] = R(i, j);
    }
    r->features = features_;
    return true;
  }

  int lastFeatures() const override { return features_; }

  void corrected(int imuId, const float gyro[3], const float accel[3], bool turn, double g[3], double a[3]) const override {
    Eigen::Vector3d G(gyro[0], gyro[1], gyro[2]), A(accel[0], accel[1], accel[2]);
    if (calibLoaded_) {
      const basalt::Calibration<double>& c = calib_[imuId ? 1 : 0];
      G = c.calib_gyro_bias.getCalibrated(G);
      A = c.calib_accel_bias.getCalibrated(A);
      if (turn && imuId) { G = toMain_ * G; A = toMain_ * A; }
    }
    for (int i = 0; i < 3; ++i) { g[i] = G[i]; a[i] = A[i]; }
  }
  void toMain(int imuId, double v[3]) const override {
    if (!imuId || !calibLoaded_) return;
    const Eigen::Vector3d r = toMain_ * Eigen::Vector3d(v[0], v[1], v[2]);
    for (int i = 0; i < 3; ++i) v[i] = r[i];
  }
  int64_t cameraOffsetNs() const override { return calibLoaded_ ? calib_[id_].cam_time_offset_ns : 0; }

  bool cameraRays(int w, int h, std::vector<float>* dir, float arm[3]) const override {
    if (!calibLoaded_ || calib_[0].intrinsics.empty() || calib_[0].resolution[0][0] != w || calib_[0].resolution[0][1] != h) return false;
    const Eigen::Matrix3d R = calib_[0].T_i_c[0].so3().matrix();
    dir->resize(static_cast<size_t>(3 * w) * h);
    for (int v = 0; v < h; ++v)
      for (int u = 0; u < w; ++u) {
        Eigen::Vector4d p(0, 0, 1, 0);
        const bool ok = calib_[0].intrinsics[0].unproject(Eigen::Vector2d(u, v), p);
        const Eigen::Vector3d d = ok ? Eigen::Vector3d(R * p.head<3>().normalized()) : Eigen::Vector3d(0, 0, 1);  // (straight down: never used)
        for (int k = 0; k < 3; ++k) (*dir)[static_cast<size_t>(3 * (v * w + u) + k)] = static_cast<float>(d[k]);
      }
    for (int k = 0; k < 3; ++k) arm[k] = static_cast<float>(calib_[0].T_i_c[0].translation()[k]);
    return true;
  }

 private:
  static bool load(const std::string& path, basalt::Calibration<double>* c, std::string* err) {
    std::ifstream is(path, std::ios::binary);
    if (!is) {
      if (err) *err = "no camera-IMU calibration at " + path;
      return false;
    }
    try {
      cereal::JSONInputArchive ar(is);
      ar(*c);
    } catch (const std::exception& e) {
      if (err) *err = path + " cannot be read: " + e.what();
      return false;
    }
    if (c->intrinsics.size() != 1 || c->T_i_c.size() != 1 || c->resolution.size() != 1) {
      if (err) *err = path + " is not a one-camera calibration";
      return false;
    }
    return true;
  }
  // "name=value,name=value" over the settings above (tests, basalt_set).
  bool overrides(const std::string& list, basalt::VioConfig* v, std::string* err) {
    std::stringstream ss(list);
    std::string item;
    while (std::getline(ss, item, ',')) {
      const size_t e = item.find('=');
      const std::string k = item.substr(0, e);
      const double x = e == std::string::npos ? 0 : std::atof(item.c_str() + e + 1);
      if (k == "grid") v->optical_flow_detection_grid_size = static_cast<int>(x);
      else if (k == "corner") v->optical_flow_min_threshold = static_cast<int>(x);
      else if (k == "levels") v->optical_flow_levels = static_cast<int>(x);
      else if (k == "flow_iterations") v->optical_flow_max_iterations = static_cast<int>(x);
      else if (k == "recovered_dist2") v->optical_flow_max_recovered_dist2 = static_cast<float>(x);
      else if (k == "pattern") v->optical_flow_pattern = static_cast<int>(x);
      else if (k == "states") v->vio_max_states = static_cast<int>(x);
      else if (k == "kfs") v->vio_max_kfs = static_cast<int>(x);
      else if (k == "iterations") v->vio_max_iterations = static_cast<int>(x);
      else if (k == "kf_after") v->vio_min_frames_after_kf = static_cast<int>(x);
      else if (k == "kf_thresh") v->vio_new_kf_keypoints_thresh = static_cast<float>(x);
      else if (k == "obs_sd") v->vio_obs_std_dev = x;
      else if (k == "huber") v->vio_obs_huber_thresh = x;
      else if (k == "triang") v->vio_min_triangulation_dist = x;
      else if (k == "marg_ratio") v->vio_kf_marg_feature_ratio = x;
      else if (k == "marg_lost") v->vio_marg_lost_landmarks = x > 0.5;
      else if (k == "loosen") v->vio_height_loosen = x;
      else if (k == "ba_sd") tuneBa_ = x;
      else if (k == "pose_weight") v->vio_init_pose_weight = x;
      else if (k == "lm") v->vio_use_lm = x > 0.5;
      else {
        if (err) *err = "basalt_set: unknown name " + k;
        return false;
      }
    }
    return true;
  }

  // Points on the plane's own nose stand still in the picture whatever it
  // does: with them the estimate would say the plane does too.
  basalt::OpticalFlowResult::Ptr outside(const basalt::OpticalFlowResult::Ptr& r) {
    if (r->observations.empty()) return r;
    const Eigen::Matrix3d R = calib_[0].T_i_c[0].so3().matrix();  // body axes
    const double limit = static_cast<double>(cfg_.noseDownDeg) * M_PI / 180.0;
    basalt::OpticalFlowResult::Ptr o(new basalt::OpticalFlowResult(*r));
    auto& m = o->observations[0];
    for (auto it = m.begin(); it != m.end();) {
      Eigen::Vector4d b;
      bool keep = calib_[0].intrinsics[0].unproject(Eigen::Vector2d(it->second.translation().template cast<double>()), b);
      if (keep) {
        const Eigen::Vector3d d = R * Eigen::Vector3d(b.head<3>());
        keep = d.z() < std::sin(limit) * d.norm();  // as runway_map.cpp has it
      }
      if (keep) ++it;
      else it = m.erase(it);
    }
    return o;
  }

  // Rolling shutter: the rows of a picture are taken one after the other
  // (readout_ms from first to last), Basalt takes them as one moment. While
  // the plane turns that bends the picture by up to several pixels. The gyro
  // says by how much: each point is moved to where it would have been in the
  // middle of the picture's time. The tracker goes on with the points as seen.
  basalt::OpticalFlowResult::Ptr unroll(const basalt::OpticalFlowResult::Ptr& r) {
    if (rowsMs_ <= 0 || r->observations.empty()) return r;
    Eigen::Vector3d w = Eigen::Vector3d::Zero();
    int n = 0;
    {
      std::lock_guard<std::mutex> l(gm_);
      const int64_t half = static_cast<int64_t>(rowsMs_ * 0.5e6) + 5000000;
      for (const auto& g : gyros_)
        if (std::llabs(g.first - r->t_ns) <= half) { w += g.second; ++n; }
    }
    if (n == 0) return r;
    const basalt::Calibration<double>& c = calib_[id_];
    const Eigen::Vector3d wc = c.T_i_c[0].so3().inverse() * (w / n);  // camera axes
    const double h = c.resolution[0][1], T = rowsMs_ * 1e-3;
    if (wc.norm() * T * 0.5 < 2e-4) return r;
    basalt::OpticalFlowResult::Ptr o(new basalt::OpticalFlowResult(*r));
    for (auto& kv : o->observations[0]) {
      const Eigen::Vector2d p = kv.second.translation().template cast<double>();
      Eigen::Vector4d b;
      if (!c.intrinsics[0].unproject(p, b)) continue;
      const double dt = ((p[1] + 0.5) / h - 0.5) * T;
      Eigen::Vector4d q(0, 0, 0, 0);
      q.head<3>() = Sophus::SO3d::exp(wc * dt) * Eigen::Vector3d(b.head<3>());
      Eigen::Vector2d u;
      if (c.intrinsics[0].project(q, u)) kv.second.translation() = u.cast<float>();
    }
    return o;
  }

  const Config& cfg_;
  double rowsMs_ = 0;  // first to last row
  double tuneBa_ = 1;
  std::mutex gm_;
  std::deque<std::pair<int64_t, Eigen::Vector3d>> gyros_;
  basalt::Calibration<double> calib_[2];  // main IMU, backup IMU
  Eigen::Matrix3d toMain_ = Eigen::Matrix3d::Identity();  // main <- backup IMU axes
  bool calibLoaded_ = false, backupOwn_ = false;
  int id_ = 0;
  basalt::VioConfig vc_;
  bool pin_ = false;
  std::atomic<bool> begun_{false};
  std::atomic<int64_t> startNs_{INT64_MAX};
  std::unique_ptr<tbb::global_control> tbb_;
  basalt::OpticalFlowBase::Ptr flow_;
  basalt::VioEstimatorBase::Ptr est_;
  tbb::concurrent_bounded_queue<basalt::OpticalFlowResult::Ptr> flowOut_;
  tbb::concurrent_bounded_queue<basalt::PoseVelBiasState<double>::Ptr> stateOut_;
  std::thread tap_, out_;
  std::unique_ptr<WorkerPinner> pinner_;
  Pool<basalt::ManagedImage<uint16_t>> imgPool_;
  Pool<basalt::ImuData<double>> imuPool_;
  std::mutex m_;
  std::deque<basalt::PoseVelBiasState<double>::Ptr> results_;
  int efd_ = -1;
  std::atomic<bool> quit_{false};
  std::atomic<int> features_{0};
  bool running_ = false;
};

}  // namespace

std::unique_ptr<VioBackend> makeBackend(const Config& cfg) {
  return std::unique_ptr<VioBackend>(new BasaltBackend(cfg));
}

}  // namespace vio
#endif
