// sil_api.cpp - C interface around the flight core for the PC simulator.
//
// The Python simulator (sim/sil.py) loads this as a shared library with
// ctypes. It is the SAME flight_controller.cpp that is compiled into the
// firmware - only the sensors and actuators are simulated.
#include <stdio.h>
#include <string.h>

#include "core/events.h"
#include "core/fc_types.h"
#include "core/flight_controller.h"
#include "core/params.h"

#if defined(_WIN32)
#define FC_EXPORT extern "C" __declspec(dllexport)
#else
#define FC_EXPORT extern "C" __attribute__((visibility("default")))
#endif

namespace {

const int kEventQueue = 256;

struct Sim {
  fc::FlightController fc;
  char events[kEventQueue][96];
  int head, tail;
};

void onEvent(void* ctx, uint32_t t, fc::EventId id, float value) {
  Sim* s = static_cast<Sim*>(ctx);
  char text[64];
  fc::eventText(id, text, sizeof(text));
  const int next = (s->head + 1) % kEventQueue;
  if (next == s->tail) s->tail = (s->tail + 1) % kEventQueue;  // drop oldest
  if (id == fc::EV_PHASE) {
    snprintf(s->events[s->head], sizeof(s->events[0]), "%8.3f|%u|%s %s",
             t / 1000.0, static_cast<unsigned>(fc::eventLevel(id)), text,
             fc::phaseName(static_cast<uint8_t>(value)));
  } else {
    snprintf(s->events[s->head], sizeof(s->events[0]), "%8.3f|%u|%s %.3g",
             t / 1000.0, static_cast<unsigned>(fc::eventLevel(id)), text,
             static_cast<double>(value));
  }
  s->head = next;
}

}  // namespace

FC_EXPORT void* fc_create() {
  Sim* s = new Sim();
  s->head = s->tail = 0;
  s->fc.setEventSink(onEvent, s);
  s->fc.begin();
  return s;
}

FC_EXPORT void fc_destroy(void* h) { delete static_cast<Sim*>(h); }

FC_EXPORT int fc_struct_sizes(int* sensor, int* outputs, int* status) {
  *sensor = static_cast<int>(sizeof(FcSensorFrame));
  *outputs = static_cast<int>(sizeof(FcOutputs));
  *status = static_cast<int>(sizeof(FcStatus));
  return 0;
}

FC_EXPORT int fc_set_param(void* h, const char* name, float value) {
  Sim* s = static_cast<Sim*>(h);
  if (!fc::paramSet(s->fc.params(), name, value)) return -1;
  return s->fc.applyParams() ? 0 : -2;
}

FC_EXPORT int fc_get_param(void* h, const char* name, float* value) {
  Sim* s = static_cast<Sim*>(h);
  return fc::paramGet(s->fc.params(), name, value) ? 0 : -1;
}

FC_EXPORT int fc_param_count() { return fc::paramCount(); }
FC_EXPORT const char* fc_param_name(int i) { return fc::paramName(i); }

FC_EXPORT void fc_step(void* h, const FcSensorFrame* in, uint32_t now_us,
                       FcOutputs* out, FcStatus* status) {
  Sim* s = static_cast<Sim*>(h);
  s->fc.update(*in, now_us, *out);
  *status = s->fc.status();
}

FC_EXPORT void fc_request_calibration(void* h) {
  static_cast<Sim*>(h)->fc.requestCalibration();
}

FC_EXPORT int fc_poll_event(void* h, char* buf, int len) {
  Sim* s = static_cast<Sim*>(h);
  if (s->tail == s->head || len <= 0) return 0;
  strncpy(buf, s->events[s->tail], static_cast<size_t>(len - 1));
  buf[len - 1] = '\0';
  s->tail = (s->tail + 1) % kEventQueue;
  return 1;
}

FC_EXPORT const char* fc_phase_name(int phase) {
  return fc::phaseName(static_cast<uint8_t>(phase));
}
