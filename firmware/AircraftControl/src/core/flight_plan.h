// A flight plan: points round the ground dongle, entered on the ground station
// before the flight (docs/flight-plan.md).
//
// A point is what a pilot reads off a VOR/DME: the straight-line (slant)
// distance to the dongle, the magnetic radial it lies on (0 = north of the
// dongle, 90 = east) and a height above the take-off ground. Where that is in
// the navigation's frame is only known once the plane has located the dongle.
//
// The plan lives in RAM: it is sent before each power-up's first flight, and
// checked as a whole (count and checksum) before it can be flown.
#ifndef FC_FLIGHT_PLAN_H
#define FC_FLIGHT_PLAN_H

#include <stdint.h>

namespace fc {

enum PlanState { PLAN_NONE = 0, PLAN_RECEIVING, PLAN_READY, PLAN_FLYING, PLAN_OVER };
// Why a plan ended (telemetry FPL.why; ground/web/static/planpanel.js).
enum PlanEnd { PLAN_END_NONE = 0, PLAN_END_DONE, PLAN_END_NO_DONGLE, PLAN_END_POSITION, PLAN_END_DONGLE_LOST,
               PLAN_END_TIME, PLAN_END_PILOT, PLAN_END_SAFETY };
enum PlanSpeed { PLAN_SLOW = 0, PLAN_NORMAL, PLAN_FAST };

struct PlanPoint {
  float dist;     // m, straight line to the dongle's antenna
  float radial;   // deg, magnetic, from the dongle
  float alt;      // m above the take-off ground
  float radius;   // m, 0 = fly past; else circle round it: + clockwise, - the other way
  float amount;   // turns, or seconds
  uint8_t speed;  // PlanSpeed, on the way to it
  bool seconds;   // amount is a time
};

const uint8_t kPlanMax = 24;
const float kPlanMaxNearM = 20.0f;
const float kPlanMinAltM = 3.0f, kPlanMinRadiusM = 30.0f, kPlanMaxRadiusM = 200.0f;

class FlightPlan {
 public:
  void clear() { n_ = laps_ = 0; near_ = 0.0f; got_ = 0; crc_ = 0; ready_ = false; }
  // near: m the plane may pass a point by where that makes the way shorter.
  bool begin(int n, int laps, float near = 0.0f);
  bool set(int i, const PlanPoint& p);       // i from 1
  bool set(int i, const char* text);         // "DIST/RADIAL/ALT/SPEED/RADIUS/AMOUNT(t|s)"
  // All points here, the ground station's checksum, every point flyable.
  // nullptr = ready, else why not.
  const char* commit(uint16_t crc, float maxAlt, float antennaUp);
  const char* problem(float maxAlt, float antennaUp) const;
  uint16_t checksum() const;
  uint8_t count() const { return n_; }
  uint8_t laps() const { return laps_; }
  float near() const { return near_; }
  uint16_t crc() const { return crc_; }
  bool ready() const { return ready_; }
  bool receiving() const { return n_ > 0 && !ready_; }
  const PlanPoint& at(uint8_t i) const { return p_[i]; }

 private:
  PlanPoint p_[kPlanMax];
  uint8_t n_ = 0, laps_ = 0;
  float near_ = 0.0f;
  uint32_t got_ = 0;
  uint16_t crc_ = 0;
  bool ready_ = false;
};

// Distance over the ground for a slant distance; < 0 = no such point (closer
// than the height difference).
float planGround(float slant, float alt, float antennaUp);

// Shared with the no-fly areas (no_fly.h): a plain decimal number, stopping at
// the first other character (nullptr = none); a number in tenths as sent; and
// CRC-16/CCITT over such numbers, high byte first, from 0xFFFF.
const char* planNumber(const char* s, float* v);
int32_t planTenths(float v);
uint16_t planCrc(uint16_t crc, int32_t v);

}  // namespace fc

#endif  // FC_FLIGHT_PLAN_H
