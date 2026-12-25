// sensor_manager.h - redundant sensors: pick the healthy one, cross-check,
// and hand the flight controller one clean set of readings.
//
//   IMU    main + optional backup. Hard faults (no data, NaN, stuck values,
//          impossible readings) switch to the other IMU at once. While both
//          work, the backup's offset from the main one is learned, so a
//          switch causes no jump. A disagreement without a hard fault cannot
//          say which one is wrong; it is reported, and the main IMU is kept.
//   Baro   static barometer + optional pitot barometer. With as_src = 1 the
//          airspeed comes from (pitot - static - as_zero_pa). If the static
//          barometer fails, the pitot barometer minus the last known dynamic
//          pressure stands in for it, so altitude survives (airspeed is lost).
//   Mag    boom magnetometer (main) + the backup IMU's magnetometer. Each is
//          corrected for hard iron, soft iron (per-axis scale) and battery
//          current, checked against the calibrated Earth field strength, and
//          the two headings are compared. The chosen one's tilt-compensated
//          heading is offered to the attitude estimator.
//
// Ground procedures: compass calibration (turn the plane through every
// orientation), compass motor test (learns the interference per ampere while
// the propeller spins up), airspeed zero for the two-barometer pitot.
#ifndef FC_SENSOR_MANAGER_H
#define FC_SENSOR_MANAGER_H

#include "fc_math.h"
#include "fc_types.h"
#include "params.h"

// The redundancy layer needs ~400 bytes of RAM: left out on the 2 KB Nano.
#ifndef FC_REDUNDANCY
#if defined(__AVR__)
#define FC_REDUNDANCY 0
#else
#define FC_REDUNDANCY 1
#endif
#endif

namespace fc {

struct RedundancyStatus {
  uint8_t imu_active;      // 0 none, 1 main, 2 backup
  uint8_t imu1_ok, imu2_ok, imu2_present;
  uint8_t imu_disagree;
  float gyro_diff_dps;     // filtered difference main vs backup
  uint8_t baro_src;        // 0 none, 1 static barometer, 2 pitot barometer (backup)
  uint8_t baro1_ok, baro2_ok, baro2_present;
  uint8_t mag_active;      // 0 none, 1 boom, 2 backup
  uint8_t mag1_ok, mag2_ok;
  float mag1_norm, mag2_norm;   // field strength / calibrated field (1 = ideal)
  float mag_hdg_deg;            // heading from the active magnetometer
  float mag_hdg_diff_deg;       // boom vs backup heading
  uint8_t mag_disagree;
  uint8_t magcal;          // 0 idle, 1 collecting, 2 done, 3 failed
  uint8_t magcal_pct;      // orientation coverage
  uint8_t magmot;          // 0 idle, 1 running, 2 done, 3 aborted
  uint8_t magmot_pct;
};

class SensorManager {
 public:
  SensorManager();
  void reset();

  // in: the raw frame; out: what the flight controller uses (in with the IMU,
  // static pressure and airspeed fields replaced). roll/pitch (rad) are for
  // the magnetometer's tilt compensation. Events go to *evt (bitmask of
  // pending notices, see takeEvents()).
  void process(const FcSensorFrame& in, FcSensorFrame& out, Params& p,
               uint32_t nowMs, float dt, bool airborne, float roll, float pitch);

  // Airspeed as well as it is known without a sensor for it, m/s: with the
  // static port lost, the pitot barometer's height hangs on it.
  void setAirspeedGuess(float v) { vGuess_ = v; }
  // The height from it is too high by e metres (the rangefinder sees the
  // ground): the guess reads fast by that much, and goes on doing so.
  void teachGuess(float e, float dt) {
    const float q = 0.6f * vGuess_ * vGuess_;
    if (st_.baro_src == 2 && q > 20.0f) qScale_ = clampf(qScale_ - clampf(dt, 0.0f, 0.05f) * 11.8f * e / q, 0.5f, 1.4f);
  }

  // Heading from the active magnetometer (rad, magnetic + declination).
  bool headingValid() const { return magActive_ != 0; }
  float heading() const { return magHdg_; }

  const RedundancyStatus& status() const { return st_; }
  // Gyro of the backup IMU minus the main one's, learned while both work; it
  // is taken off the backup's readings when they are used.
  float gyroOffset(int i) const { return gyroRel_[i]; }
  uint32_t faultBits() const;

  // Pending events, as EV_ codes; returns 0 when there are none.
  int takeEvent(float* value);

  // ---- ground procedures ----
  void startMagCal();
  // Finish: compute offsets/scales and the field strength into p. Returns
  // true on success.
  bool finishMagCal(Params& p);
  void cancelMagCal();
  bool magCalRunning() const { return st_.magcal == 1; }
  // Compass motor test: throttle profile is read with magmotThrottle().
  bool startMagMot(bool currentOk);
  void abortMagMot();
  bool magMotRunning() const { return st_.magmot == 1; }
  float magmotThrottle() const { return magmotThr_; }
  // Airspeed zero for the two-barometer pitot (averages for ms).
  // strict: keep the new zero only if the readings were steady (no gust on
  // the pitot) and within 15 Pa of the old one; else EV_ASZERO_SKIPPED.
  void startAirspeedZero(uint32_t nowMs, uint32_t ms, bool strict = false);

 private:
  struct ImuState {
    uint32_t lastMs;
    uint16_t stuck, bad;
    float last[3];
    bool ok, everSeen;
  };
  void updateImu(ImuState& s, const float* g, const float* a, bool okFlag,
                 bool isNew, uint32_t nowMs);
  void correctMag(const float* raw, int which, const Params& p, float amps,
                  float* out) const;
  float tiltHeading(const float* m, float roll, float pitch) const;
  void push(int ev, float v = 0.0f);
  void runMagCal(const FcSensorFrame& in);
  void runMagMot(const FcSensorFrame& in, Params& p, float dt);

  ImuState imu1_, imu2_;
  float gyroRel_[3], accRel_[3];   // backup minus main, learned
  float gyroDiffLp_, accDiffLp_;
  float disagreeS_, agreeS_;
  uint8_t active_;
  bool latchedBackup_;

  uint32_t baro1Ms_, baro2Ms_;
  bool baro1Ok_, baro2Ok_, baro2Ever_;
  float baro1Pa_, baro2Pa_, baro1T_;
  float qHold_;                  // dynamic pressure, Pa (filtered)
  bool qValid_;
  float qScale_ = 1.0f;
  float vGuess_ = -1.0f;         // m/s, below 0: none

  uint32_t mag1Ms_, mag2Ms_;
  uint32_t mag1BadUntil_, mag2BadUntil_;  // rejected: wait before trusting again
  bool mag1Ok_, mag2Ok_;
  float magHdg_;
  uint8_t magActive_;
  float magDisagreeS_;

  uint32_t zeroUntilMs_;
  double zeroSum_, zeroSum2_;
  bool zeroStrict_;
  uint32_t zeroN_;

  // compass calibration: axis-aligned ellipsoid fit by least squares,
  //   A x^2 + B y^2 + C z^2 + D x + E y + F z = 1
  double calM_[2][21];           // packed upper triangle of sum(phi phi^T)
  double calV_[2][6];            // sum(phi)
  float calMin_[2][3], calMax_[2][3];  // only for the coverage estimate
  uint8_t calBins_[2];           // bit per octant reached
  uint32_t calN_[2];
  // compass motor test
  float magmotT_, magmotThr_;
  float m0_[2][3];
  float i0_;
  uint32_t m0n_;
  double sIdm_[2][3], sI2_;

  RedundancyStatus st_;
  int evq_[8];
  float evv_[8];
  int evn_;
};

}  // namespace fc

#endif  // FC_SENSOR_MANAGER_H
