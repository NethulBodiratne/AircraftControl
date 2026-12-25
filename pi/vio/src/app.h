// app.h - The Pi program: link to the flight computer, camera, VIO,
// recorder and power control, run from one poll() loop.
//
// Power: everything heavy runs only while the flight computer asks for
// VIO_RUN (from arming to disarm). Before that the camera is off, the CPU
// is capped at standby_max_mhz and the loop wakes once a second to send
// HEALTH. See docs/vio.md for the measured and estimated power.
#pragma once
#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "blade_mask.h"
#include "camera.h"
#include "clock_sync.h"
#include "config.h"
#include "core/pilink.h"
#include "encoder.h"
#include "exposure.h"
#include "live.h"
#include "recorder.h"
#include "runway_task.h"
#include "session.h"
#include "system.h"
#include "uart.h"
#include "vio_backend.h"

namespace vio {

class App {
 public:
  explicit App(const Config& cfg);
  ~App();
  bool open(std::string* err);  // UART (required), camera (optional until RUN)
  void loop();                  // until stop()
  void stop() { quit_ = true; }

  // Exposed for tests.
  bool running() const { return running_; }
  const ClockSync& clock() const { return clock_; }
  uint8_t sessionSeq() const { return seq_; }
  // What the shutdown command would have run (poweroff_cmd), for the test.
  int imuId() const { return vio_.imuId(); }
  bool powerOffSent() const { return powerOff_; }
  // n even grey camera frames without a camera, fed by the loop (tests).
  void testFrames(int n) { testFeed_ += n; }
  void testTemperature(int c) { sys_.overrideTemperature(c); }

 private:
  void onUart(int64_t readNs, const uint8_t* data, long n);
  void onState(const pilink::State& s);
  void onImu(const pilink::ImuSample& s, int64_t arrivalNs, size_t frameBytes);
  bool onFrame(const CameraFrame& f);  // true = frame held by the encoder
  void serviceEncoder();
  void pollVio(int64_t now);
  void startRun();
  void stopRun();
  void restartVio(const char* why);
  void startRecording();
  std::string cameraSettings() const;  // what a calibration depends on
  bool ready() const;        // HEALTH_MODE_READY (pilink.h)
  bool fault() const;        // HEALTH_MODE_FAULT
  void powerOff();
  void sendVioStatus(int64_t now, uint8_t status);
  void sendHealth(int64_t now);
  void sendRunwayFix();
  void send(const uint8_t* buf, size_t n);
  void log(const char* fmt, ...);

  Config cfg_;
  Uart uart_;
  Camera camera_;
  bool cameraOk_ = false;
  bool encTried_ = false;
  int encFails_ = 0;
  int64_t cameraTriedNs_ = 0;
  H264Encoder enc_;
  H264Encoder jenc_;          // live MJPEG (hardware JPEG encoder)
  bool jencTried_ = false;
  LiveSender live_;
  int liveEvery_ = 1, liveCount_ = 0;
  bool liveH264() const { return cfg_.live && cfg_.liveCodec == "h264"; }
  bool liveJpeg() const { return cfg_.live && cfg_.liveCodec == "mjpeg"; }
  std::unique_ptr<VioBackend> backend_;
  VioSession vio_;            // starts it, also in the air
  int64_t beganNs_ = 0;
  Recorder rec_;
  System sys_;
  ClockSync clock_;
  RunwayTask runway_;
  BladeMask blade_;
  ExposureControl ae_;
  pilink::Parser parser_;
  std::vector<uint8_t> work_;

  bool quit_ = false;
  bool running_ = false;      // RUN: camera + VIO + recording
  bool haveState_ = false;
  pilink::State state_{};
  int64_t stateNs_ = 0;
  uint8_t fcResetSeq_ = 0;
  int quality_ = 0;           // what the flight computer asks for
  bool hot_ = false;          // thermal step-down: light, thermal_fps
  int effectiveQuality() const { return hot_ ? 0 : quality_; }
  void setHot(bool hot, int tempC);
  uint8_t seq_ = 0;           // our VIO session number (V frame), sent in Vio
  uint8_t status_ = pilink::VIO_ST_OFF;

  // Readiness for the take-off: frames fed to VIO since it started, and how
  // long the exposure has been steady.
  int framesFed_ = 0;
  int aeSteady_ = 0;
  bool readySent_ = false;
  bool recTried_ = false;
  bool aeSettled_ = false;
  std::atomic<int> testFeed_{0};
  bool testFrames_ = false;
  // Shutdown asked by the flight computer (two STATE messages in a row).
  int shutdownAsked_ = 0;
  bool powerOff_ = false;
  // Recording for the calibration (VIO_CALIB): pictures and both IMUs, no VIO.
  bool calib_ = false;

  // VIO bookkeeping
  int64_t runStartNs_ = 0;
  int64_t lastResultNs_ = 0;
  int64_t lastFrameFedNs_ = 0;
  int64_t lastStatusNs_ = 0;
  bool haveResult_ = false;
  double lastPos_[3] = {0, 0, 0};
  double pathM_ = 0;
  // Health counters (last second)
  int64_t healthNs_ = 0;
  int lagMaxMs_ = 0;
  int dropped_ = 0;
  float bladeMax_ = 0;
  int framesSec_ = 0;
};

}  // namespace vio
