// backend_basalt.cpp - Basalt (TU Munich) monocular-inertial VIO.
//
// Built only with -DWITH_BASALT=ON on the Pi (see README). Basalt runs its
// optical flow and its estimator on their own threads (TBB, limited to
// cfg.threads); this class feeds them and collects the results.
//
// The "light" and "medium" settings follow the Pi Zero 2 W benchmark
// (376 x 240, about 40 / 90 features, a short window): the optical-flow
// grid sets the feature count; vio_max_states / vio_max_kfs set the window.
// A Basalt JSON file (basalt_config) replaces the built-in values.
#ifdef WITH_BASALT
#include <atomic>
#include <deque>
#include <mutex>
#include <sys/eventfd.h>
#include <unistd.h>
#include <fstream>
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

  bool start(int quality, std::string* err) override {
    stop();
    if (!calibLoaded_) {
      std::ifstream is(cfg_.calib, std::ios::binary);
      if (!is) {
        if (err) *err = "no camera-IMU calibration at " + cfg_.calib;
        return false;
      }
      cereal::JSONInputArchive ar(is);
      ar(calib_);
      calibLoaded_ = true;
    }
    basalt::VioConfig vc;  // Basalt's defaults, then the Pi settings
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
      vc.vio_debug = false;
    }
    vc.vio_enforce_realtime = true;  // live camera: drop work rather than lag
    if (cfg_.vioSkipFrames > 1) vc.optical_flow_skip_frames = cfg_.vioSkipFrames;
    tbb_.reset(new tbb::global_control(tbb::global_control::max_allowed_parallelism, cfg_.threads));
    const bool pin = cfg_.pinThreads && onlineCores() >= 4;
    if (pin && !pinner_) pinner_.reset(new WorkerPinner());
    // Each Basalt thread starts inside its constructor or initialize() and
    // takes the cores of the thread that started it: pin around those calls.
    if (pin) pinThisThread({1});
    flow_ = basalt::OpticalFlowFactory::getOpticalFlow(vc, calib_);
    flow_->input_queue.set_capacity(2);  // Basalt's own 10 would be half a second of old pictures
    if (pin) pinThisThread({2, 3});
    est_ = basalt::VioEstimatorFactory::getVioEstimator(vc, calib_, basalt::constants::g, true,
                                                        /*use_double=*/false);
    // Single precision (Basalt's own default): the Cortex-A53 does four
    // floats per NEON instruction against two doubles, so the estimator runs
    // markedly faster for the same accuracy at these distances.
    est_->initialize(Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
    if (pin) pinThisThread({0});  // back to the main loop's core (the two helper threads below stay here)
    // Optical flow -> our tap (counts features) -> estimator.
    flow_->output_queue = &flowOut_;
    est_->out_state_queue = &stateOut_;
    quit_ = false;
    tap_ = std::thread([this] {
      basalt::OpticalFlowResult::Ptr r;
      for (;;) {
        flowOut_.pop(r);
        if (!r || quit_) {
          est_->vision_data_queue.push(nullptr);
          return;
        }
        features_ = r->observations.empty() ? 0 : static_cast<int>(r->observations[0].size());
        est_->vision_data_queue.push(r);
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

  void stop() override {
    if (!running_) return;
    quit_ = true;
    flow_->input_queue.push(nullptr);
    est_->imu_data_queue.push(nullptr);
    flowOut_.push(nullptr);
    if (tap_.joinable()) tap_.join();
    est_->drain_input_queues();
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
    tbb_.reset();
    running_ = false;
  }

  bool running() const override { return running_; }

  void imu(int64_t tNs, const float g[3], const float a[3]) override {
    if (!running_) return;
    // Basalt's IMU queue takes ImuData<double>: the type is fixed by Basalt.
    basalt::ImuData<double>::Ptr d = imuPool_.get([] { return new basalt::ImuData<double>; }, 512);
    d->t_ns = tNs;
    d->gyro = Eigen::Vector3d(g[0], g[1], g[2]);
    d->accel = Eigen::Vector3d(a[0], a[1], a[2]);
    est_->imu_data_queue.try_push(d);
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
    const Eigen::Matrix3d R = s->T_w_i.so3().matrix();
    for (int i = 0; i < 3; ++i) {
      r->pos[i] = p[i];
      r->vel[i] = s->vel_w_i[i];
      for (int j = 0; j < 3; ++j) r->R[i * 3 + j] = R(i, j);
    }
    r->features = features_;
    return true;
  }

  int lastFeatures() const override { return features_; }

  bool cameraRays(int w, int h, std::vector<float>* dir, float arm[3]) const override {
    if (!calibLoaded_ || calib_.intrinsics.empty() || calib_.resolution[0][0] != w || calib_.resolution[0][1] != h) return false;
    const Eigen::Matrix3d R = calib_.T_i_c[0].so3().matrix();
    dir->resize(static_cast<size_t>(3 * w) * h);
    for (int v = 0; v < h; ++v)
      for (int u = 0; u < w; ++u) {
        Eigen::Vector4d p(0, 0, 1, 0);
        const bool ok = calib_.intrinsics[0].unproject(Eigen::Vector2d(u, v), p);
        const Eigen::Vector3d d = ok ? Eigen::Vector3d(R * p.head<3>().normalized()) : Eigen::Vector3d(0, 0, 1);  // (straight down: never used)
        for (int k = 0; k < 3; ++k) (*dir)[static_cast<size_t>(3 * (v * w + u) + k)] = static_cast<float>(d[k]);
      }
    for (int k = 0; k < 3; ++k) arm[k] = static_cast<float>(calib_.T_i_c[0].translation()[k]);
    return true;
  }

 private:
  const Config& cfg_;
  basalt::Calibration<double> calib_;
  bool calibLoaded_ = false;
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
