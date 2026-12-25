#include "events.h"

#include <string.h>

#include "fc_types.h"

#if defined(__AVR__)
#include <avr/pgmspace.h>
#define FC_FLASH PROGMEM
#else
#define FC_FLASH
#endif

namespace fc {

namespace {
#define FC_X_EVENT_STR(id, level, text) const char kStr_##id[] FC_FLASH = text;
FC_EVENT_LIST(FC_X_EVENT_STR)
#undef FC_X_EVENT_STR

const char* const kEventText[] FC_FLASH = {
#define FC_X_EVENT_PTR(id, level, text) kStr_##id,
    FC_EVENT_LIST(FC_X_EVENT_PTR)
#undef FC_X_EVENT_PTR
};

const uint8_t kEventLevel[] FC_FLASH = {
#define FC_X_EVENT_LVL(id, level, text) level,
    FC_EVENT_LIST(FC_X_EVENT_LVL)
#undef FC_X_EVENT_LVL
};

// Phase names are short; 4-6 chars each.
const char kPhaseNames[FC_PHASE_COUNT][8] FC_FLASH = {
    "BOOT", "CALIB", "DISARM", "ARMING", "TAXI", "TOROLL", "CLIMB",
    "CRUISE", "ORBIT", "APPRCH", "FLARE", "ROLLOUT", "RECOVER", "EMLAND",
    "GLIDEFS", "MANUAL", "LANDED", "TUNE", "LNKWAIT", "SEARCH", "WAITRDY", "PLAN"};
}  // namespace

uint8_t eventLevel(EventId id) {
  if (id >= EV_COUNT) return 2;
#if defined(__AVR__)
  return pgm_read_byte(&kEventLevel[id]);
#else
  return kEventLevel[id];
#endif
}

void eventText(EventId id, char* buf, uint8_t len) {
  if (!buf || len == 0) return;
  if (id >= EV_COUNT) {
    buf[0] = '\0';
    return;
  }
#if defined(__AVR__)
  const char* p = (const char*)pgm_read_ptr(&kEventText[id]);
  strncpy_P(buf, p, len - 1);
#else
  strncpy(buf, kEventText[id], len - 1);
#endif
  buf[len - 1] = '\0';
}

const char* phaseName(uint8_t phase) {
  static char buf[8];
  if (phase >= FC_PHASE_COUNT) return "?";
#if defined(__AVR__)
  strncpy_P(buf, kPhaseNames[phase], sizeof(buf) - 1);
#else
  strncpy(buf, kPhaseNames[phase], sizeof(buf) - 1);
#endif
  buf[sizeof(buf) - 1] = '\0';
  return buf;
}

}  // namespace fc
