// range_power.h - When the downward VL53L1X is stopped to save power (it
// draws 15-20 mA while ranging). It reads about 1.3 m in sunlight and 4 m at
// best, so above kPauseAboveM it sees nothing. Pure logic, shared by the
// firmware and the simulator.
#ifndef FC_RANGE_POWER_H
#define FC_RANGE_POWER_H

#include "fc_types.h"

namespace fc {

const float kRangePauseAboveM = 6.0f;
const float kRangeResumeBelowM = 5.0f;

// Phases flown at height. Everything else (take-off, approach, flare, manual
// flying, upsets, emergencies) keeps the sensor on at any height.
inline bool rangePhaseHigh(uint8_t ph) {
  return ph == FC_PHASE_CLIMB || ph == FC_PHASE_CRUISE || ph == FC_PHASE_ORBIT || ph == FC_PHASE_TUNE ||
         ph == FC_PHASE_LINK_RECOVER || ph == FC_PHASE_SEARCH || ph == FC_PHASE_PLAN;
}

inline bool rangePauseWanted(bool paused, bool airborne, uint8_t phase, float altitudeM) {
  if (!airborne || !rangePhaseHigh(phase)) return false;
  return altitudeM > (paused ? kRangeResumeBelowM : kRangePauseAboveM);
}

}  // namespace fc

#endif  // FC_RANGE_POWER_H
