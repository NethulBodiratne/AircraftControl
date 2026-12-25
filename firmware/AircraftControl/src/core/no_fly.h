// No-fly areas: up to 12 places the plane keeps out of, drawn on the ground
// station's map before the flight (docs/no-fly.md).
//
// An area is a line with a distance round it: a tree is a point (both ends the
// same), a row of trees or a house a line. Its place is in metres north and east
// (magnetic) of the ground dongle, like a flight plan's points, so it is only
// known to the plane once it has located the dongle. An area with a height may
// be flown over.
//
// Like the plan they live in RAM and are checked as a whole when sent.
#ifndef FC_NO_FLY_H
#define FC_NO_FLY_H

#include <stdint.h>

namespace fc {

struct NoFlyArea {
  float n1, e1, n2, e2;  // m from the dongle, magnetic north
  float r;               // m round the line
  float top;             // m above the take-off ground; 0 = at any height
};

const uint8_t kNoFlyMax = 12;
const float kNoFlyOver = 4.0f;  // m above an area's top is clear of it

// What the autopilot is about to do: a heading, or a bank held.
struct NoFlyWish {
  bool heading;
  float value;  // rad
};
struct NoFlyState {  // m from the take-off point, rad, m/s
  float n, e, course, v, bank, alt;
};

class NoFly {
 public:
  void clear() { n_ = 0; two_ = false; got_ = 0; crc_ = 0; ready_ = false; }
  bool begin(int n);
  bool set(int i, const NoFlyArea& a);  // i from 1
  bool set(int i, const char* text);  // "N1/E1/N2/E2/R/TOP"
  const char* commit(uint16_t crc);   // nullptr = ready, else why not
  uint16_t checksum() const;
  uint8_t count() const { return n_; }
  uint16_t crc() const { return crc_; }
  bool ready() const { return ready_; }
  bool receiving() const { return n_ > 0 && !ready_; }
  const NoFlyArea& at(uint8_t i) const { return a_[i]; }

  // Where the dongle is (m from the take-off point) and the magnetic declination.
  void place(float dongleN, float dongleE, float declRad);
  // While it is not known which of two places the dongle is at: the areas count
  // for the second one as well. place() takes it back.
  void placeSecond(float dongleN, float dongleE, float declRad);
  // Where the ends of area i (from 0) are, and the distance round it. false: it
  // does not count at this height.
  bool ends(uint8_t i, float alt, float* n1, float* e1, float* n2, float* e2) const;
  // Distance to the nearest area's edge that counts at this height, m
  // (negative inside); which: its number from 1, 0 = none.
  float nearest(float n, float e, float alt, uint8_t* which) const;
  // Would the wish lead within margin of an area? Then the course to fly
  // instead (rad), as near to the wish as possible. side: which way round it
  // was last time (0 = free to choose); kept as long as it is turning away.
  bool steer(const NoFlyState& s, const NoFlyWish& w, float margin, float maxBank, float kp, int8_t* side, float* course) const;

 private:
  struct Placed { float n, e, dn, de, len2, r, top; };
  float flown(const NoFlyState& s, const NoFlyWish& w, float margin, float maxBank, float kp, float secs, const bool* use, float* endCourse) const;
  NoFlyArea a_[kNoFlyMax];
  void put(Placed* to, float dN, float dE, float decl);
  uint8_t placed() const { return static_cast<uint8_t>(two_ ? 2 * n_ : n_); }
  Placed p_[2 * kNoFlyMax];
  bool two_ = false;
  uint8_t n_ = 0;
  uint16_t got_ = 0, crc_ = 0;
  bool ready_ = false;
};

}  // namespace fc

#endif  // FC_NO_FLY_H
