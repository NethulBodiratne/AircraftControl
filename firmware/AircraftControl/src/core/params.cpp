#include "params.h"

#include <stddef.h>
#include <string.h>

namespace fc {

void loadDefaultParams(Params& p) {
#define FC_X_DEFAULT(name, def, lo, hi, desc) p.name = def;
  FC_PARAM_LIST(FC_X_DEFAULT)
#undef FC_X_DEFAULT
}

int validateParams(const Params& p) {
  int code = 0;
#define FC_X_RANGE(name, def, lo, hi, desc) \
  ++code;                                   \
  if (!(p.name >= (lo) && p.name <= (hi))) return code;
  FC_PARAM_LIST(FC_X_RANGE)
#undef FC_X_RANGE
  // Relational checks (codes 1000+).
  if (!(p.batt_crit_v < p.batt_warn_v)) return 1001;
  if (!(p.esc_min_us < p.esc_max_us)) return 1002;
  if (!(p.pitch_min_deg < 0.0f && p.pitch_max_deg > 0.0f)) return 1003;
  if (!(p.roll_max_deg < p.upset_roll_deg)) return 1004;
  if (!(p.pitch_max_deg < p.upset_pitch_deg)) return 1005;
  if (!(p.orbit_bank_deg <= p.roll_max_deg)) return 1006;
  if (!(p.efail_bank_deg <= p.roll_max_deg)) return 1007;
  if (!(p.touchdown_agl_m < p.flare_agl_m)) return 1008;
  if (!(p.target_alt_m < p.max_alt_m)) return 1009;
  if (!(p.liftoff_agl_m < p.target_alt_m)) return 1010;
  return 0;
}

#if FC_PARAM_TABLE
namespace {
struct Entry {
  const char* name;
  const char* desc;
  size_t offset;
  float lo, hi;
};
const Entry kTable[] = {
#define FC_X_ENTRY(name, def, lo, hi, desc) \
  {#name, desc, offsetof(Params, name), lo, hi},
    FC_PARAM_LIST(FC_X_ENTRY)
#undef FC_X_ENTRY
};
const int kCount = sizeof(kTable) / sizeof(kTable[0]);

int find(const char* name) {
  for (int i = 0; i < kCount; ++i) {
    if (strcmp(kTable[i].name, name) == 0) return i;
  }
  return -1;
}
}  // namespace

int paramCount() { return kCount; }
const char* paramName(int i) {
  return (i >= 0 && i < kCount) ? kTable[i].name : 0;
}
const char* paramDescription(int i) {
  return (i >= 0 && i < kCount) ? kTable[i].desc : 0;
}

bool paramSet(Params& p, const char* name, float value) {
  const int i = find(name);
  if (i < 0) return false;
  if (!(value >= kTable[i].lo && value <= kTable[i].hi)) return false;
  *reinterpret_cast<float*>(reinterpret_cast<char*>(&p) + kTable[i].offset) =
      value;
  return true;
}

bool paramGet(const Params& p, const char* name, float* value) {
  const int i = find(name);
  if (i < 0 || !value) return false;
  *value = *reinterpret_cast<const float*>(
      reinterpret_cast<const char*>(&p) + kTable[i].offset);
  return true;
}
#endif

}  // namespace fc
