// session.h - Starts the VIO estimator, and starts it again in the air.
//
// Basalt by itself always starts as if the plane stood still. After a fault
// in flight (main IMU lost, tracking lost, wrong estimate) that is a start at
// 0 m/s in a plane that does 12, and in straight flight a camera and an IMU
// cannot find the true speed: the scale would be wrong until the next turn or
// for good. So this class always knows how the plane moves and hands it over:
//
//   on the ground   at the first movement, from standing still: speed zero,
//                   tilt and gyro bias from the averaged IMU readings
//   in the air      the last VIO state from before the fault, carried on to
//                   now with the IMU; or, if there is none that agrees with
//                   the flight computer, the flight computer's own attitude,
//                   speed and gyro bias (STATE, pilink.h)
//
// It also notices what the VIO cannot: samples that suddenly come from the
// other IMU, and an estimate that leans away from the flight computer's.
//
// No Basalt and no Linux in here: tests/test_pi.cpp runs it on the PC.
#pragma once
#include <cstdint>
#include <deque>
#include <string>

#include "core/pilink.h"
#include "vio_backend.h"

namespace vio {

class VioSession {
 public:
  // camHeight: the camera above the ground with the plane standing, m.
  explicit VioSession(VioBackend* b, double camHeight = 0.25) : b_(b), camHeight_(camHeight) {}

  bool start(int quality, std::string* err);    // a new run (plane on the ground, normally)
  bool restart(int quality, std::string* err);  // the same run: keeps what is known
  void stop();

  void state(const pilink::State& s, int64_t tNs);
  // false: the sample came from the other IMU than the ones before. The
  // caller restarts (it has a new session number to give out).
  bool imu(int64_t tNs, int id, const float g[3], const float a[3]);
  void frame(int64_t tNs, const uint8_t* img, int w, int h, int stride);
  bool poll(VioResult* r);

  // The estimate leans away from the flight computer's attitude (or its speed
  // is far off) for a while: it is wrong, restart.
  bool wrong() const { return badFor_ >= 3; }
  int imuId() const { return id_; }
  const VioStart& lastStart() const { return start_; }
  const char* how() const { return how_; }  // where the last start came from

  // For the tests.
  bool known(int64_t* tNs, double vel[3], double R[9]) const;

 private:
  struct Sample { int64_t t; int id; float g[3], a[3]; };
  struct Good { VioResult r; int id; };
  struct Mot { int64_t t; double p[3], v[3], R[9]; };

  bool still(VioStart* s) const;
  bool fromState(VioStart* s) const;
  bool fromVio(VioStart* s) const;
  void carry(Mot* m, const double bg0[3], const double ba0[3], int id0, const double bg1[3], int64_t to) const;
  void begin();
  void giveHeight(int64_t tNs);

  VioBackend* b_;
  double camHeight_;
  std::deque<Sample> imu_;   // the last 2.5 s
  std::deque<Good> good_;    // the last 2 s of results
  pilink::State st_{};
  int64_t stT_ = 0;
  bool haveSt_ = false;
  int id_ = 0;
  int64_t startT_ = 0;       // first picture after start(): how long we wait for a start
  int badFor_ = 0;
  VioStart start_;
  std::deque<VioStart> rests_;  // standing still: ten a second, the last second or so
  int restN_ = 0;
  const char* how_ = "";
};

}  // namespace vio
