#include "flight_plan.h"

#include <math.h>

#include "fc_math.h"

namespace fc {

const char* planNumber(const char* s, float* v) {
  bool neg = false, any = false;
  if (*s == '-') { neg = true; ++s; }
  float x = 0.0f, d = 0.1f;
  for (; *s >= '0' && *s <= '9'; ++s) { x = x * 10.0f + static_cast<float>(*s - '0'); any = true; }
  if (*s == '.')
    for (++s; *s >= '0' && *s <= '9'; ++s) { x += d * static_cast<float>(*s - '0'); d *= 0.1f; any = true; }
  *v = neg ? -x : x;
  return any ? s : nullptr;
}
int32_t planTenths(float v) { return static_cast<int32_t>(floorf(v * 10.0f + 0.5f)); }

uint16_t planCrc(uint16_t c, int32_t v) {
  for (int sh = 8; sh >= 0; sh -= 8) {
    c ^= static_cast<uint16_t>(((v >> sh) & 0xFF) << 8);
    for (int b = 0; b < 8; ++b) c = static_cast<uint16_t>(c & 0x8000 ? (c << 1) ^ 0x1021 : c << 1);
  }
  return c;
}

namespace {
bool inside(float v, float lo, float hi) { return v >= lo && v <= hi; }  // (false for NaN)
}  // namespace

float planGround(float slant, float alt, float antennaUp) {
  const float d = slant * slant - (alt - antennaUp) * (alt - antennaUp);
  return d < 0.0f ? -1.0f : sqrtf(d);
}

bool FlightPlan::begin(int n, int laps, float near) {
  if (n < 1 || n > kPlanMax || laps < 1 || laps > 20 || !inside(near, 0.0f, kPlanMaxNearM)) return false;
  clear();
  n_ = static_cast<uint8_t>(n);
  laps_ = static_cast<uint8_t>(laps);
  near_ = near;
  return true;
}

bool FlightPlan::set(int i, const PlanPoint& p) {
  if (i < 1 || i > n_ || ready_) return false;
  if (!inside(p.dist, 1.0f, 1000.0f) || !inside(p.radial, 0.0f, 360.0f) || !inside(p.alt, kPlanMinAltM, 120.0f) || p.speed > PLAN_FAST) return false;
  if (p.radius != 0.0f && (!inside(absf(p.radius), kPlanMinRadiusM, kPlanMaxRadiusM) ||
                           !inside(p.amount, p.seconds ? 1.0f : 0.2f, p.seconds ? 600.0f : 50.0f))) return false;
  p_[i - 1] = p;
  got_ |= 1ul << (i - 1);
  return true;
}

bool FlightPlan::set(int i, const char* s) {
  PlanPoint p;
  float v[6];
  for (int k = 0; k < 6; ++k) {
    if (!s) return false;
    s = planNumber(s, &v[k]);
    if (!s || (k < 5 && *s++ != '/')) return false;
  }
  if ((*s != 't' && *s != 's') || s[1] != '\0' || !inside(v[3], 0.0f, 2.0f)) return false;
  p.dist = v[0];
  p.radial = v[1];
  p.alt = v[2];
  p.speed = static_cast<uint8_t>(v[3]);
  p.radius = v[4];
  p.amount = v[5];
  p.seconds = *s == 's';
  return set(i, p);
}

// CRC-16/CCITT over the numbers as sent (tenths), high byte first.
uint16_t FlightPlan::checksum() const {
  uint16_t c = 0xFFFF;
  const auto add = [&c](int32_t v) { c = planCrc(c, v); };
  add(n_);
  add(laps_);
  if (near_ > 0.0f) add(planTenths(near_));
  for (uint8_t i = 0; i < n_; ++i) {
    const PlanPoint& p = p_[i];
    add(planTenths(p.dist));
    add(planTenths(p.radial));
    add(planTenths(p.alt));
    add(p.speed);
    add(planTenths(p.radius));
    add(planTenths(p.amount));
    add(p.seconds ? 1 : 0);
  }
  return c;
}

const char* FlightPlan::problem(float maxAlt, float antennaUp) const {
  for (uint8_t i = 0; i < n_; ++i) {
    if (p_[i].alt > maxAlt - 1.0f) return "a point is above max_alt_m";
    if (planGround(p_[i].dist, p_[i].alt, antennaUp) < 0.0f) return "a point is closer to the dongle than its height";
  }
  return nullptr;
}

const char* FlightPlan::commit(uint16_t crc, float maxAlt, float antennaUp) {
  if (!n_) return "no plan";
  if (got_ != (n_ >= 32 ? 0xFFFFFFFFul : (1ul << n_) - 1ul)) return "points missing";
  if (checksum() != crc) return "checksum";
  const char* bad = problem(maxAlt, antennaUp);
  if (bad) return bad;
  crc_ = crc;
  ready_ = true;
  return nullptr;
}

}  // namespace fc
