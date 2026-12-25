#include "app.h"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <poll.h>
#include <unistd.h>

#include "affinity.h"
#include "frames.h"

namespace vio {

namespace {
const int64_t kSec = 1000000000LL;
const int64_t kStateTimeoutNs = 10 * kSec;  // link silent this long while running: stop
const int64_t kLostAfterNs = 1500000000LL;  // frames going in, no result: VIO lost
const float kMaxSpeed = 80.0f;              // m/s: faster than this = VIO diverged
const int kDegradedFeatures = 20;
}  // namespace

App::App(const Config& cfg) : cfg_(cfg), backend_(makeBackend(cfg_)), vio_(backend_.get(), static_cast<double>(cfg.camHeightM)), runway_(cfg_) {
  blade_.configure(cfg.blade);
  ae_.configure(cfg.exposure);
}

App::~App() { stopRun(); }

void App::log(const char* fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  std::fprintf(stderr, "[vio] ");
  std::vfprintf(stderr, fmt, ap);
  std::fputc('\n', stderr);
  va_end(ap);
}

bool App::open(std::string* err) {
  // Main loop (and the recorder and camera threads started from it) on
  // core 0, beside the UART and camera interrupts; Basalt gets cores 1-3.
  if (cfg_.pinThreads && onlineCores() >= 4) pinThisThread({0});
  if (!uart_.open(cfg_.uart, cfg_.baud, err)) return false;
  std::string cerr;
  cameraOk_ = camera_.open(cfg_, &cerr);
  cameraTriedNs_ = monotonicNs();
  if (!cameraOk_) log("camera not available yet: %s", cerr.c_str());
  sys_.setMaxFreqMhz(cfg_.standbyMaxMhz);
  log("ready: uart %s at %d, backend %s", cfg_.uart.c_str(), cfg_.baud, backend_->name());
  return true;
}

void App::send(const uint8_t* buf, size_t n) {
  if (n) uart_.write(buf, n);
}

void App::loop() {
  uint8_t buf[4096];
  while (!quit_) {
    pollfd fds[5];
    int nf = 0;
    fds[nf++] = {uart_.fd(), POLLIN, 0};
    const int camIdx = running_ && cameraOk_ ? nf : -1;
    if (camIdx >= 0) fds[nf++] = {camera_.eventFd(), POLLIN, 0};
    const int encIdx = running_ && enc_.isOpen() ? nf : -1;
    if (encIdx >= 0) fds[nf++] = {enc_.fd(), POLLIN | POLLOUT, 0};
    const int jencIdx = running_ && jenc_.isOpen() ? nf : -1;
    if (jencIdx >= 0) fds[nf++] = {jenc_.fd(), POLLIN, 0};
    const int resIdx = running_ && backend_->resultFd() >= 0 ? nf : -1;
    if (resIdx >= 0) fds[nf++] = {backend_->resultFd(), POLLIN, 0};
    // Every source wakes the loop by itself (UART, camera, encoder, VIO
    // result), so the timeout only paces the 5 Hz status and the 1 Hz
    // health: the loop never spins.
    const int timeoutMs = running_ ? 200 : 1000;
    if (poll(fds, nf, timeoutMs) < 0 && errno != EINTR) break;
    const int64_t now = monotonicNs();
    if (fds[0].revents & POLLIN) {
      for (;;) {
        const long n = uart_.read(buf, sizeof(buf));
        if (n <= 0) break;
        onUart(monotonicNs(), buf, n);
      }
    }
    if (camIdx >= 0 && (fds[camIdx].revents & POLLIN))
      camera_.dispatch([this](const CameraFrame& f) { return onFrame(f); });
    if ((encIdx >= 0 && (fds[encIdx].revents & (POLLIN | POLLOUT))) ||
        (jencIdx >= 0 && (fds[jencIdx].revents & POLLIN)))
      serviceEncoder();
    if (running_) pollVio(now);
    if (testFeed_ > 0 && running_) {
      --testFeed_;
      testFrames_ = true;
      const std::vector<uint8_t> grey(static_cast<size_t>(cfg_.width) * cfg_.height, 105);
      CameraFrame f;
      std::memset(&f, 0, sizeof(f));
      f.tNs = now;
      f.grey = grey.data();
      f.width = f.stride = cfg_.width;
      f.height = cfg_.height;
      f.videoFd = -1;
      onFrame(f);
    }

    // Link watchdog: if the flight computer goes quiet, stop the heavy work.
    if (haveState_ && now - stateNs_ > kStateTimeoutNs) {
      haveState_ = false;
      if (running_) {
        log("no STATE for %d s: stopping", static_cast<int>(kStateTimeoutNs / kSec));
        stopRun();
      }
    }
    // Readiness is what the take-off waits for: tell it at once.
    if (now - healthNs_ >= kSec || (ready() != readySent_ && now - healthNs_ >= kSec / 10)) sendHealth(now);
  }
  stopRun();
}

void App::onUart(int64_t readNs, const uint8_t* data, long n) {
  const double bt = uart_.byteTime() * 1e9;
  for (long i = 0; i < n; ++i) {
    if (!parser_.feed(data[i])) continue;
    // The last byte of this frame arrived about (n-1-i) byte times before read() returned.
    const int64_t arrival = readNs - static_cast<int64_t>((n - 1 - i) * bt);
    const uint8_t* p = parser_.payload();
    const size_t len = parser_.length();
    switch (parser_.type()) {
      case pilink::MSG_STATE: {
        pilink::State s;
        if (pilink::decodeState(p, len, &s)) {
          stateNs_ = arrival;
          onState(s);
        }
        break;
      }
      case pilink::MSG_IMU: {
        pilink::ImuSample s;
        if (pilink::decodeImu(p, len, &s)) onImu(s, arrival, len + 6);
        break;
      }
      default: break;
    }
  }
}

void App::onState(const pilink::State& s) {
  const bool first = !haveState_;
  haveState_ = true;
  const pilink::State prev = state_;
  state_ = s;
  // Never while armed or flying, and only when asked twice in a row.
  if (s.vio_req == pilink::VIO_SHUTDOWN && !s.armed && !s.airborne) {
    if (++shutdownAsked_ >= 2) powerOff();
    if (running_) stopRun();
    return;
  }
  shutdownAsked_ = 0;
  const bool wantCalib = s.vio_req == pilink::VIO_CALIB && !s.armed && !s.airborne;
  const bool want = s.vio_req == pilink::VIO_RUN || wantCalib;
  if (running_ && (!want || calib_ != wantCalib)) {
    stopRun();
    return;
  }
  if (want && !running_) {
    fcResetSeq_ = s.reset_seq;
    quality_ = s.quality;
    calib_ = wantCalib;
    startRun();
  }
  if (running_ && !calib_ && clock_.valid()) {
    const int64_t t = clock_.nanoToPi(s.t_us);
    runway_.state(s, t);
    vio_.state(s, t);
    if (vio_.wrong()) restartVio("the estimate disagrees with the flight computer");
  }
  if (calib_) return;
  // The recording starts with the flight, not with the wait before it.
  if (running_ && s.armed && !prev.armed) {
    startRecording();
    pathM_ = 0;  // the drift model counts distance flown, not jitter while waiting
  }
  if (running_ && !first) {
    if (s.reset_seq != fcResetSeq_) {
      fcResetSeq_ = s.reset_seq;
      restartVio("flight computer asked for a restart");
    } else if (s.quality != quality_) {
      const int before = effectiveQuality();
      quality_ = s.quality;
      if (effectiveQuality() != before) restartVio(quality_ ? "switching to medium" : "switching to light");
    }
  }
  if (running_ && rec_.active() && (prev.phase != s.phase || prev.armed != s.armed || first)) {
    char line[160];
    std::snprintf(line, sizeof(line), "%lld,%d,%d,%d,%d,%d,%.2f,%.2f,%.2f\n",
                  static_cast<long long>(stateNs_), s.phase, s.vio_req, s.armed, s.airborne, s.quality,
                  s.altitude_m, s.agl_m, s.throttle);
    rec_.line("state.csv", line);
  }
}

void App::onImu(const pilink::ImuSample& s, int64_t arrivalNs, size_t frameBytes) {
  const int64_t wire = static_cast<int64_t>(frameBytes * uart_.byteTime() * 1e9);
  clock_.add(s.t_us, arrivalNs, wire);
  if (!running_ || !clock_.valid()) return;
  const int64_t t = clock_.nanoToPi(s.t_us);
  if (rec_.active()) rec_.imu(t, s.imu_id, s.gyro, s.accel);
  if (calib_) return;
  if (!vio_.imu(t, s.imu_id, s.gyro, s.accel))
    restartVio(s.imu_id ? "the flight computer went over to its backup IMU" : "the main IMU is back");
}

bool App::onFrame(const CameraFrame& f) {
  ++framesSec_;
  // Exposure from the camera image (before masking), applied to later frames.
  if (ae_.update(f.grey, f.width, f.height, f.stride)) {
    camera_.setExposure(ae_.exposureUs(), ae_.gain());
    aeSteady_ = 0;
  } else {
    ++aeSteady_;
  }
  if (rec_.active()) rec_.frame(f.tNs, f.grey, f.width, f.height, f.stride);
  if (calib_) return false;
  bool held = false;
  // H.264 for the recording and, if chosen, the live video (one encoder,
  // one bitstream for both).
  const int keyFrames = liveH264() ? std::max(1, static_cast<int>(cfg_.liveKeyS * cfg_.fps + 0.5f)) : 0;
  if (f.video && (rec_.active() || liveH264()) && !encTried_) {
    encTried_ = true;
    std::string err;
    // Zero copy first (the encoder reads the camera's buffer); a copy if the
    // kernel refuses to import it.
    if (!enc_.open(cfg_.videoWidth, cfg_.videoHeight, f.videoStride, f.videoBytes, cfg_.fps, cfg_.videoKbps,
                   f.videoFd >= 0, &err, VideoCodec::H264, 0, keyFrames) &&
        !enc_.open(cfg_.videoWidth, cfg_.videoHeight, f.videoStride, f.videoBytes, cfg_.fps, cfg_.videoKbps, false,
                   &err, VideoCodec::H264, 0, keyFrames))
      log("video off: %s", err.c_str());
  }
  // Live MJPEG: every n-th frame copied into the JPEG encoder (the H.264
  // encoder may still hold the camera buffer itself).
  if (f.video && liveJpeg() && !jencTried_) {
    jencTried_ = true;
    std::string err;
    if (!jenc_.open(cfg_.videoWidth, cfg_.videoHeight, f.videoStride, f.videoBytes, cfg_.fps, 0, false, &err,
                    VideoCodec::JPEG, cfg_.liveJpegQuality))
      log("live MJPEG off: %s", err.c_str());
  }
  if (f.video && jenc_.isOpen() && ++liveCount_ >= liveEvery_) {
    liveCount_ = 0;
    if (!jenc_.encode(f.video, f.videoBytes, f.tNs)) ++dropped_;
  }
  if (f.video && enc_.isOpen()) {
    if (enc_.dmabuf()) {
      held = enc_.encodeDmabuf(f.videoFd, f.videoBytes, f.videoBufLen, f.tNs, f.token);
      if (!held) {
        ++dropped_;  // encoder busy (or refused the buffer): skip this video frame
        // Refused again and again: the kernel cannot import camera buffers.
        if (++encFails_ == 20) {
          std::string err;
          log("video: zero-copy refused, copying frames instead");
          enc_.close([this](void* t) { camera_.release(t); });
          if (!enc_.open(cfg_.videoWidth, cfg_.videoHeight, f.videoStride, f.videoBytes, cfg_.fps, cfg_.videoKbps,
                         false, &err, VideoCodec::H264, 0, keyFrames))
            log("video off: %s", err.c_str());
        }
      } else {
        encFails_ = 0;
      }
    } else if (!enc_.encode(f.video, f.videoBytes, f.tNs)) {
      ++dropped_;
    }
  }
  if (!clock_.valid()) return held;  // no IMU time base yet: VIO would only fail
  // VIO gets a cleaned copy (propeller blades become background), made in
  // the same pass that reads the camera buffer.
  work_.resize(static_cast<size_t>(f.width) * f.height);
  const float masked = blade_.apply(f.grey, f.stride, work_.data(), f.width, f.width, f.height);
  bladeMax_ = std::max(bladeMax_, masked);
  // On the IMU's clock (the offset the calibration found).
  const int64_t t = f.tNs + backend_->cameraOffsetNs();
  runway_.frame(t, work_.data());
  const bool begun = backend_->begun();
  vio_.frame(t, work_.data(), f.width, f.height, f.width);
  if (!begun && backend_->begun()) {
    const VioStart& v = vio_.lastStart();
    beganNs_ = monotonicNs();
    log("VIO started %s: IMU %d, %.1f m/s", vio_.how(), vio_.imuId(), std::hypot(v.vel[0], v.vel[1]));
  }
  lastFrameFedNs_ = monotonicNs();
  ++framesFed_;
  if (aeSteady_ >= 5 || framesFed_ > 3 * cfg_.fps) aeSettled_ = true;  // once per run: later changes are normal flying
  return held;
}

void App::serviceEncoder() {
  enc_.reclaim([this](void* token) { camera_.release(token); });
  const int64_t t = monotonicNs();
  enc_.drain([this, t](const uint8_t* d, size_t n) {
    if (rec_.active()) rec_.video(d, n);
    if (liveH264()) live_.send(LiveCodec::H264, d, n, t);
  });
  jenc_.reclaim(nullptr);
  jenc_.drain([this, t](const uint8_t* d, size_t n) { live_.send(LiveCodec::JPEG, d, n, t); });
}

void App::pollVio(int64_t now) {
  if (calib_) return;
  VioResult r;
  while (vio_.poll(&r)) {
    const double speed = std::sqrt(r.vel[0] * r.vel[0] + r.vel[1] * r.vel[1] + r.vel[2] * r.vel[2]);
    if (!std::isfinite(speed) || speed > kMaxSpeed) {
      restartVio("estimate diverged");
      return;
    }
    if (haveResult_) {
      const double dx = r.pos[0] - lastPos_[0], dy = r.pos[1] - lastPos_[1];
      pathM_ += std::sqrt(dx * dx + dy * dy);
    }
    std::memcpy(lastPos_, r.pos, sizeof(lastPos_));
    runway_.result(r);
    haveResult_ = true;
    lastResultNs_ = now;
    lagMaxMs_ = std::max(lagMaxMs_, static_cast<int>((now - r.tNs) / 1000000));
    pilink::Vio m;
    std::memset(&m, 0, sizeof(m));
    m.t_us = clock_.piToNano(r.tNs);
    worldToV(r.pos, m.pos);
    worldToV(r.vel, m.vel);
    m.yaw_rad = yawInV(r.R);
    // Basalt gives no covariance cheaply: a drift model (about 2 % of the
    // path flown, the Pi Zero benchmark figure) stands in for it.
    m.pos_sd = static_cast<float>(0.3 + 0.02 * pathM_);
    m.features = static_cast<uint16_t>(std::min(r.features, 65535));
    m.vel_sd = m.features >= 40 ? 0.15f : 0.4f;
    m.status = m.features < kDegradedFeatures ? pilink::VIO_ST_DEGRADED : pilink::VIO_ST_OK;
    m.reset_seq = seq_;
    status_ = m.status;
    uint8_t buf[pilink::kMaxFrame];
    send(buf, pilink::encodeVio(m, buf, sizeof(buf)));
    if (rec_.active()) {
      char line[200];
      std::snprintf(line, sizeof(line), "%lld,%u,%d,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.4f,%d\n",
                    static_cast<long long>(r.tNs), m.t_us, m.status, m.features, m.pos[0], m.pos[1], m.pos[2],
                    m.vel[0], m.vel[1], m.vel[2], m.yaw_rad, m.reset_seq);
      rec_.line("vio.csv", line);
    }
  }
  sendRunwayFix();
  // Frames are going in but nothing comes out: tracking lost.
  if (haveResult_ && lastFrameFedNs_ - lastResultNs_ > kLostAfterNs) {
    restartVio("no output");
    return;
  }
  if (!haveResult_ && backend_->begun() && now - beganNs_ > 2 * kLostAfterNs) {
    restartVio("nothing came out");
    return;
  }
  // Before the first result, tell the flight computer we are starting (5 Hz).
  if (!haveResult_ && now - lastStatusNs_ > kSec / 5) sendVioStatus(now, pilink::VIO_ST_INIT);
}

void App::sendRunwayFix() {
  int64_t t;
  RunwayFix f;
  if (!runway_.fix(&t, &f)) return;
  pilink::Fix m;
  std::memset(&m, 0, sizeof(m));
  m.t_us = clock_.piToNano(t);
  m.pos[0] = f.x;
  m.pos[1] = f.y;
  m.sd = f.sdx;
  m.sd_y = f.sdy;
  m.reset_seq = seq_;
  uint8_t buf[pilink::kMaxFrame];
  // First the runway as this picture showed it (its far end), then the position.
  pilink::Runway rw;
  if (runway_.runway(&rw)) send(buf, pilink::encodeRunway(rw, buf, sizeof(buf)));
  send(buf, pilink::encodeFix(m, buf, sizeof(buf)));
  if (rec_.active()) {
    char line[160];
    std::snprintf(line, sizeof(line), "%lld,%u,%.3f,%.3f,%.3f,%.3f\n", static_cast<long long>(t), m.t_us, f.x, f.y, f.sdx, f.sdy);
    rec_.line("runway.csv", line);
  }
}

void App::sendVioStatus(int64_t now, uint8_t status) {
  lastStatusNs_ = now;
  status_ = status;
  pilink::Vio m;
  std::memset(&m, 0, sizeof(m));
  m.t_us = clock_.valid() ? clock_.piToNano(now) : 0;
  m.status = status;
  m.reset_seq = seq_;
  m.pos_sd = 1e3f;
  m.vel_sd = 1e3f;
  m.features = static_cast<uint16_t>(backend_->lastFeatures());
  uint8_t buf[pilink::kMaxFrame];
  send(buf, pilink::encodeVio(m, buf, sizeof(buf)));
}

void App::sendHealth(int64_t now) {
  healthNs_ = now;
  pilink::Health h;
  std::memset(&h, 0, sizeof(h));
  h.cpu_pct = static_cast<uint8_t>(std::min(100, std::max(0, sys_.cpuPercent())));
  h.temp_c = static_cast<int8_t>(std::max(-128, std::min(127, sys_.temperatureC())));
  h.freq_mhz = static_cast<uint16_t>(sys_.freqMhz());
  h.lag_ms = static_cast<uint16_t>(std::min(lagMaxMs_, 65535));
  // Frames the camera should have given but VIO did not get.
  const int expected = running_ && cameraOk_ ? (hot_ ? cfg_.thermalFps : cfg_.fps) : 0;
  h.dropped = static_cast<uint16_t>(std::max(0, expected - framesSec_) + dropped_);
  h.blade_pct = static_cast<uint8_t>(std::min(100.0f, bladeMax_ * 100.0f));
  h.recording = rec_.active() ? 1 : 0;
  h.throttled = static_cast<uint8_t>((sys_.throttled() & 0xF) | ((sys_.throttled() >> 12) & 0xF0));
  // Heat: step down before the Pi's firmware throttles at 80 C.
  if (!hot_ && h.temp_c >= cfg_.thermalStepC) setHot(true, h.temp_c);
  else if (hot_ && h.temp_c < cfg_.thermalResumeC) setHot(false, h.temp_c);
  h.mode = static_cast<uint8_t>(effectiveQuality() | (hot_ ? pilink::HEALTH_MODE_HOT : 0) |
                                (ready() ? pilink::HEALTH_MODE_READY : 0) | (fault() ? pilink::HEALTH_MODE_FAULT : 0) |
                                (powerOff_ ? pilink::HEALTH_MODE_POWEROFF : 0) | (runway_.running() && runway_.learned() ? pilink::HEALTH_MODE_RUNWAY : 0));
  if (runway_.running()) {
    int ms, due;
    runway_.times(&ms, &due);
    h.look_ms = static_cast<uint16_t>(std::min(ms, 65535));
    h.look_due_ms = static_cast<uint16_t>(std::min(due, 65535));
  }
  h.video_ms = static_cast<uint16_t>(std::min<int64_t>(std::max(enc_.slowestNs(), jenc_.slowestNs()) / 1000000, 65535));
  readySent_ = ready();
  uint8_t buf[pilink::kMaxFrame];
  send(buf, pilink::encodeHealth(h, buf, sizeof(buf)));
  pilink::Runway rw;
  if (runway_.running() && runway_.runway(&rw)) send(buf, pilink::encodeRunway(rw, buf, sizeof(buf)));
  lagMaxMs_ = 0;
  dropped_ = 0;
  bladeMax_ = 0;
  framesSec_ = 0;
}

// Half a second of frames fed to a started VIO (which has its calibration),
// on a synchronised clock, with the exposure steady - or, in changing light,
// after 3 s of adjusting.
bool App::ready() const {
  const int fps = std::max(1, hot_ ? cfg_.thermalFps : cfg_.fps);
  if (!running_ || calib_ || powerOff_ || !(cameraOk_ || testFrames_) || !clock_.valid() || !backend_->running()) return false;
  if (framesFed_ < fps / 2 || monotonicNs() - lastFrameFedNs_ > kSec) return false;
  return aeSettled_;
}

bool App::fault() const { return running_ && !calib_ && (!(cameraOk_ || testFrames_) || !backend_->running()); }

void App::powerOff() {
  if (powerOff_) return;
  powerOff_ = true;
  log("flight computer is about to cut the power: shutting down");
  if (running_) stopRun();
  sync();
  sendHealth(monotonicNs());  // the answer, before anything stops
  if (!cfg_.poweroffCmd.empty() && std::system(cfg_.poweroffCmd.c_str()) != 0) log("poweroff command failed");
}

// Everything that changes which part of the world falls on which pixel. A
// calibration is only good for the settings it was made with.
std::string App::cameraSettings() const {
  char b[160];
  std::snprintf(b, sizeof(b), "sensor %dx%d picture %dx%d video %s lens %.2f hdr %d", cfg_.sensorWidth, cfg_.sensorHeight, cfg_.width,
                cfg_.height, cfg_.video ? (std::to_string(cfg_.videoWidth) + "x" + std::to_string(cfg_.videoHeight)).c_str() : "off",
                static_cast<double>(cfg_.lensPosition), cfg_.hdr ? 1 : 0);
  return b;
}

void App::startRecording() {
  if ((!cfg_.record && !calib_) || recTried_) return;
  recTried_ = true;
  std::string err;
  if (!rec_.start(calib_ ? cfg_.calibDir : cfg_.recordDir, cfg_.recordFrames || calib_, &err)) log("recorder: %s", err.c_str());
  else {
    log("recording to %s", rec_.dir().c_str());
    rec_.line("camera.txt", cameraSettings() + "\n");
  }
}

void App::setHot(bool hot, int tempC) {
  const int before = effectiveQuality();
  hot_ = hot;
  if (hot) log("Pi at %d C: VIO light, %d fps", tempC, cfg_.thermalFps);
  else log("Pi back to %d C: normal settings", tempC);
  camera_.setFrameRate(hot ? cfg_.thermalFps : cfg_.fps);
  if (running_ && effectiveQuality() != before) restartVio(hot ? "Pi hot" : "Pi cooled");
}

void App::startRun() {
  if (calib_) log("recording for the calibration");
  else log("RUN: start (quality %s%s)", effectiveQuality() ? "medium" : "light", hot_ ? ", Pi hot" : "");
  sys_.setMaxFreqMhz(cfg_.runMaxMhz);
  if (cfg_.wifiOffInFlight) sys_.setWifi(false);
  std::string err;
  // Opening the camera blocks for about a second, while IMU bytes pile up
  // in the UART buffer: retry a missing camera at most every 30 s.
  if (!cameraOk_ && monotonicNs() - cameraTriedNs_ > 30 * kSec) {
    cameraTriedNs_ = monotonicNs();
    cameraOk_ = camera_.open(cfg_, &err);
    if (!cameraOk_) log("camera: %s", err.c_str());
  }
  recTried_ = false;
  framesFed_ = aeSteady_ = 0;
  aeSettled_ = false;
  if (state_.armed || calib_) startRecording();  // otherwise when it arms (onState)
  if (cameraOk_) {
    ae_ = ExposureControl();
    ae_.configure(cfg_.exposure);
    camera_.setExposure(ae_.exposureUs(), ae_.gain());
    encTried_ = false;  // the encoder opens on the first frame (needs the real stride)
    encFails_ = 0;
    jencTried_ = false;
    liveCount_ = 0;
    liveEvery_ = std::max(1, cfg_.fps / std::max(1, cfg_.liveFps));
    if (cfg_.live && !calib_) {
      if (!cfg_.video) log("live video needs video = 1");
      if (cfg_.wifiOffInFlight) log("live video: wifi_off_in_flight switches Wi-Fi off, nothing will arrive");
      if (!live_.open(cfg_.liveTransport, cfg_.liveHost, cfg_.livePort, &err)) log("live video: %s", err.c_str());
      else log("live video: %s over %s to %s:%d", cfg_.liveCodec.c_str(), cfg_.liveTransport.c_str(),
               cfg_.liveHost.c_str(), cfg_.livePort);
    }
    if (!camera_.start(&err)) log("camera: %s", err.c_str());
  }
  running_ = true;
  runStartNs_ = monotonicNs();
  ++seq_;
  blade_.reset();
  haveResult_ = false;
  pathM_ = 0;
  lastFrameFedNs_ = lastResultNs_ = 0;
  if (calib_) return;
  // The calibration was made with these camera settings?
  std::string made;
  std::ifstream mf(cfg_.calib + ".camera");
  std::getline(mf, made);
  if (!made.empty() && made != cameraSettings()) {
    log("VIO off: calibrated with \"%s\", the camera now runs \"%s\"", made.c_str(), cameraSettings().c_str());
    sendVioStatus(runStartNs_, pilink::VIO_ST_INIT);
    return;
  }
  if (!vio_.start(effectiveQuality(), &err)) log("VIO: %s", err.c_str());
  std::vector<float> rays;
  float arm[3] = {0, 0, 0};
  if (cfg_.runway && backend_->cameraRays(cfg_.width, cfg_.height, &rays, arm)) runway_.start(rays, cfg_.width, cfg_.height, arm);
  sendVioStatus(runStartNs_, pilink::VIO_ST_INIT);
}

void App::stopRun() {
  if (!running_) return;
  log("RUN: stop");
  if (runway_.running()) {
    int looks, sent, skipped, ms;
    runway_.counts(&looks, &sent, &skipped, &ms);
    log("runway: %d pictures compared, %d positions sent, %d newer pictures taken instead of older, %d ms at most", looks, sent, skipped, ms);
    runway_.stop();
  }
  vio_.stop();
  camera_.stop();
  serviceEncoder();
  enc_.close();  // buffers still with the encoder go back at the next camera start
  jenc_.close();
  if (live_.isOpen())
    log("live video: %u frames sent, %u dropped, %.1f MB", live_.stats().frames, live_.stats().dropped,
        live_.stats().bytes / 1e6);
  live_.close();
  rec_.stop();
  // The flight computer may cut the Pi's power after pi_off_s of ground
  // idle: get the recording onto the card now.
  sync();
  running_ = false;
  calib_ = false;
  status_ = pilink::VIO_ST_OFF;
  sendVioStatus(monotonicNs(), pilink::VIO_ST_OFF);
  if (cfg_.wifiOffInFlight) sys_.setWifi(true);
  sys_.setMaxFreqMhz(cfg_.standbyMaxMhz);
}

void App::restartVio(const char* why) {
  log("VIO restart: %s", why);
  sendVioStatus(monotonicNs(), pilink::VIO_ST_LOST);
  runway_.lost();
  ++seq_;  // new V frame
  haveResult_ = false;
  pathM_ = 0;
  lastFrameFedNs_ = lastResultNs_ = 0;
  blade_.reset();
  std::string err;
  if (!vio_.restart(effectiveQuality(), &err)) log("VIO: %s", err.c_str());
}

}  // namespace vio
