// sil_api.cpp - C interface around the flight core for the PC simulator.
//
// The Python simulator (sim/sil.py) loads this as a shared library with
// ctypes. It is the SAME flight_controller.cpp that is compiled into the
// firmware - only the sensors and actuators are simulated.
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "core/events.h"
#include "core/fc_types.h"
#include "core/flight_controller.h"
#include "core/params.h"
#include "core/range_power.h"
#include "link/radio_link.h"
#include "link/telemetry.h"
#include "../common/radio_sim.h"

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
  radiosim::RadioSim radio;
  tlm::ImuMean meanImu;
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
FC_EXPORT const char* fc_param_description(int i) { return fc::paramDescription(i); }

FC_EXPORT void fc_step(void* h, const FcSensorFrame* in, uint32_t now_us,
                       FcOutputs* out, FcStatus* status) {
  Sim* s = static_cast<Sim*>(h);
  s->fc.update(*in, now_us, *out);
  s->meanImu.add(*in);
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

// ---------------------------------------------------------------------------
// Ground-station link: the simulator streams the SAME frames as the firmware
// (link/telemetry.cpp) so the ground station cannot tell them apart.
// ---------------------------------------------------------------------------
FC_EXPORT int fc_tlm_frame(void* h, int msg, const FcSensorFrame* f,
                           const FcOutputs* o, int gcs_manual, char* buf,
                           int cap) {
  Sim* s = static_cast<Sim*>(h);
  const FcStatus& st = s->fc.status();
  const size_t c = static_cast<size_t>(cap);
  switch (msg) {
    case tlm::MSG_SYS: {
      tlm::LinkInfo li;
      li.batt_warn_v = s->fc.params().batt_warn_v;
      li.batt_crit_v = s->fc.params().batt_crit_v;
      li.gcs_manual = static_cast<uint8_t>(gcs_manual ? 1 : 0);
      li.cpu_pct = NAN;  // PC simulator: not meaningful
      li.power_save = s->fc.idle() ? 2 : (s->fc.params().power_save > 0.5f ? 1 : 0);
      return static_cast<int>(tlm::encodeSys(buf, c, st, *o, *f, li));
    }
    case tlm::MSG_ATT: return static_cast<int>(tlm::encodeAtt(buf, c, st, *f));
    case tlm::MSG_ALT: return static_cast<int>(tlm::encodeAlt(buf, c, st, *f));
    case tlm::MSG_OUT: return static_cast<int>(tlm::encodeOut(buf, c, st, *o));
    case tlm::MSG_IMU: { float vib; const FcSensorFrame m = s->meanImu.take(*f, &vib); return static_cast<int>(tlm::encodeImu(buf, c, st, m, vib)); }
    case tlm::MSG_RC: return static_cast<int>(tlm::encodeRc(buf, c, st, *f));
    case tlm::MSG_SEN: return static_cast<int>(tlm::encodeSen(buf, c, st, s->fc.usedFrame(*f)));
    case tlm::MSG_CAL:
      return static_cast<int>(tlm::encodeCal(buf, c, st, s->fc.calStatus()));
    case tlm::MSG_SPD:
      return static_cast<int>(tlm::encodeSpd(buf, c, st, s->fc.calStatus(),
                                             s->fc.params().cruise_obj,
                                             s->fc.params().cruise_speed_mps));
    case tlm::MSG_RED:
      return static_cast<int>(tlm::encodeRed(buf, c, st, s->fc.redundancy(),
                                             s->fc.params().as_src));
    case tlm::MSG_TKO:
      return static_cast<int>(tlm::encodeTko(buf, c, st, s->fc.takeoff(),
                                             s->fc.params().runway_length_m,
                                             s->fc.params().fbw_mode));
    case tlm::MSG_NAV: return static_cast<int>(tlm::encodeNav(buf, c, st, s->fc.nav()));
    case tlm::MSG_PI: {
      pilink::State ps;
      s->fc.piState(&ps);
      return static_cast<int>(tlm::encodePi(buf, c, st, s->fc.piHealth(), s->fc.piAlive(), ps.vio_req));
    }
    case tlm::MSG_LNK: {
      if (!s->radio.on) return 0;
      tlm::LnkInfo li;
      radiosim::lnkInfo(s->radio, s->fc, st.time_ms, li);
      return static_cast<int>(tlm::encodeLnk(buf, c, st, li));
    }
    case tlm::MSG_DLC: {
      if (!s->radio.on) return 0;
      tlm::DlcInfo d;
      radio::fillDlc(d, s->fc);
      return static_cast<int>(tlm::encodeDlc(buf, c, st, d));
    }
    case tlm::MSG_RNG: {
      if (!s->radio.on) return 0;
      tlm::RngInfo d;
      radio::fillRng(d, s->fc);
      return d.n ? static_cast<int>(tlm::encodeRng(buf, c, st, d)) : 0;
    }
    case tlm::MSG_DFT: {
      if (!s->radio.on) return 0;
      tlm::DftInfo d;
      radio::fillDft(d, s->fc);
      return (d.ok || d.locked) ? static_cast<int>(tlm::encodeDft(buf, c, st, d)) : 0;
    }
    case tlm::MSG_RDY: {
      const fc::ReadyStatus& r = s->fc.ready();
      const tlm::RdyInfo d = {r.stage, r.unmet, r.skipped, r.left_s, 3, 0};
      return static_cast<int>(tlm::encodeRdy(buf, c, st, d));
    }
    case tlm::MSG_FPL: {
      const fc::FlightController::PlanInfo p = s->fc.planInfo();
      return p.state ? static_cast<int>(tlm::encodeFpl(buf, c, st, p)) : 0;
    }
    case tlm::MSG_NFZ: {
      const fc::FlightController::NoFlyInfo z = s->fc.noFlyInfo();
      return z.state ? static_cast<int>(tlm::encodeNfz(buf, c, st, z)) : 0;
    }
    case tlm::MSG_RWY: return o->armed ? static_cast<int>(tlm::encodeRwy(buf, c, st, s->fc.runwayInfo())) : 0;
    case tlm::MSG_ECO: return s->fc.inFlight() ? static_cast<int>(tlm::encodeEco(buf, c, st, s->fc)) : 0;
    case tlm::MSG_GLD: return s->fc.inFlight() ? static_cast<int>(tlm::encodeGld(buf, c, st, s->fc)) : 0;
    case tlm::MSG_GLP: return s->fc.inFlight() ? static_cast<int>(tlm::encodeGlp(buf, c, st, s->fc)) : 0;
    default: return 0;
  }
}

// What the board tells the flight core to wait for (core/readiness.h).
FC_EXPORT void fc_set_ready_inputs(void* h, int pi, int range, int link, int log) {
  const fc::ReadyInputs in = {static_cast<uint8_t>(pi), static_cast<uint8_t>(range), static_cast<uint8_t>(link),
                              static_cast<uint8_t>(log)};
  static_cast<Sim*>(h)->fc.setReadyInputs(in);
}
// Whether the firmware has the VL53L1X stopped now (core/range_power.h).
FC_EXPORT int fc_range_paused(void* h, int paused) {
  const FcStatus& st = static_cast<Sim*>(h)->fc.status();
  return fc::rangePauseWanted(paused != 0, st.airborne != 0, st.phase, st.altitude_m) ? 1 : 0;
}
FC_EXPORT int fc_arm_override(void* h) { return static_cast<Sim*>(h)->fc.requestArmOverride() ? 1 : 0; }

FC_EXPORT int fc_tlm_event(uint32_t time_ms, int level, const char* text,
                           char* buf, int cap) {
  return static_cast<int>(tlm::encodeEvt(buf, static_cast<size_t>(cap), time_ms,
                                         static_cast<uint8_t>(level), text));
}

FC_EXPORT int fc_tlm_ack(const char* cmd, int ok, const char* text, char* buf,
                         int cap) {
  return static_cast<int>(
      tlm::encodeAck(buf, static_cast<size_t>(cap), cmd, ok != 0, text));
}

// Parses a ground-station frame. Returns the GcsKind (0 = invalid).
// MAN fills vals = {enable, roll, pitch, yaw, throttle} and rc[6];
// HB fills vals[0] = seq; CMD copies the command text.
FC_EXPORT int fc_gcs_parse(const char* line, float* vals, uint16_t* rc,
                           char* cmd, int cmd_cap) {
  tlm::GcsMessage m;
  if (!tlm::parseGcsLine(line, m)) return 0;
  if (m.kind == tlm::GCS_MANUAL) {
    vals[0] = m.manual_enable;
    vals[1] = m.roll;
    vals[2] = m.pitch;
    vals[3] = m.yaw;
    vals[4] = m.throttle;
    tlm::manualToRc(m, rc);
  } else if (m.kind == tlm::GCS_HEARTBEAT) {
    vals[0] = static_cast<float>(m.seq);
  } else if (m.kind == tlm::GCS_COMMAND && cmd_cap > 0) {
    strncpy(cmd, m.command, static_cast<size_t>(cmd_cap - 1));
    cmd[cmd_cap - 1] = '\0';
  }
  return static_cast<int>(m.kind);
}

FC_EXPORT int fc_request_avoid(void* h, int kind) {
  return static_cast<Sim*>(h)->fc.requestAvoid(kind) ? 1 : 0;
}

// "plan" command (core/plan_flight.cpp): nullptr = accepted, else why not.
FC_EXPORT const char* fc_plan(void* h, const char* a, const char* b, const char* c) {
  return static_cast<Sim*>(h)->fc.planCommand(a, b, c);
}

// "nofly" and "return" commands: nullptr = accepted, else why not.
FC_EXPORT const char* fc_nofly(void* h, const char* a, const char* b) {
  return static_cast<Sim*>(h)->fc.noFlyCommand(a, b);
}
FC_EXPORT const char* fc_return(void* h) { return static_cast<Sim*>(h)->fc.requestReturn(); }

// "runway" command: "here" or DN DE HDG(deg), ok
FC_EXPORT int fc_runway(void* h, const char* a, const char* b, const char* c, const char* d) {
  return tlm::runwayCommand(static_cast<Sim*>(h)->fc, a, b, c, d) ? 1 : 0;
}

FC_EXPORT int fc_request_glide(void* h) {
  return static_cast<Sim*>(h)->fc.requestGlide() ? 1 : 0;
}

FC_EXPORT int fc_request_magcal(void* h, int start) {
  return static_cast<Sim*>(h)->fc.requestMagCal(start != 0) ? 1 : 0;
}

FC_EXPORT int fc_request_magmot(void* h, int start) {
  return static_cast<Sim*>(h)->fc.requestMagMot(start != 0) ? 1 : 0;
}

FC_EXPORT void fc_request_disarm(void* h, int force) {
  static_cast<Sim*>(h)->fc.requestDisarm(force != 0);
}

// ---------------------------------------------------------------------------
// Simulated Pi Zero (sim/vio_sim.py): VIO results and health go in exactly as
// the firmware hands them over from the UART; the state the firmware would
// send to the Pi comes out.
// ---------------------------------------------------------------------------
FC_EXPORT void fc_push_vio(void* h, uint32_t t_us, const float* pos, const float* vel, float yaw,
                           float pos_sd, float vel_sd, int features, int status, int reset_seq) {
  pilink::Vio m;
  memset(&m, 0, sizeof(m));
  m.t_us = t_us;
  for (int i = 0; i < 3; ++i) { m.pos[i] = pos[i]; m.vel[i] = vel[i]; }
  m.yaw_rad = yaw;
  m.pos_sd = pos_sd;
  m.vel_sd = vel_sd;
  m.features = static_cast<uint16_t>(features);
  m.status = static_cast<uint8_t>(status);
  m.reset_seq = static_cast<uint8_t>(reset_seq);
  static_cast<Sim*>(h)->fc.pushVio(m);
}

FC_EXPORT void fc_push_fix(void* h, uint32_t t_us, const float* pos, float sd, float sd_y, int reset_seq) {
  pilink::Fix m;
  m.t_us = t_us;
  for (int i = 0; i < 3; ++i) m.pos[i] = pos[i];
  m.sd = sd;
  m.sd_y = sd_y;
  m.reset_seq = static_cast<uint8_t>(reset_seq);
  static_cast<Sim*>(h)->fc.pushFix(m);
}

FC_EXPORT void fc_push_runway(void* h, float axis, float centre, float width, float length) {
  const pilink::Runway r = {axis, centre, width, length};
  static_cast<Sim*>(h)->fc.pushRunway(r);
}

FC_EXPORT void fc_push_pi_health(void* h, int cpu, int temp, int freq, int lag, int mode) {
  pilink::Health m;
  memset(&m, 0, sizeof(m));
  m.cpu_pct = static_cast<uint8_t>(cpu);
  m.temp_c = static_cast<int8_t>(temp);
  m.freq_mhz = static_cast<uint16_t>(freq);
  m.lag_ms = static_cast<uint16_t>(lag);
  m.mode = static_cast<uint8_t>(mode);
  static_cast<Sim*>(h)->fc.pushPiHealth(m);
}

// vio_req, quality and reset_seq of the state the firmware sends the Pi.
FC_EXPORT int fc_pi_state(void* h, int* quality, int* reset_seq) {
  pilink::State st;
  static_cast<Sim*>(h)->fc.piState(&st);
  if (quality) *quality = st.quality;
  if (reset_seq) *reset_seq = st.reset_seq;
  return st.vio_req;
}

// Navigation output: mode, pN, pE, vN, vE, wN, wE, va, a, s, posSd, height,
// heightOk, features, vioStatus, rejects (16 floats).
FC_EXPORT void fc_nav(void* h, float* o) {
  const fc::NavOutput& n = static_cast<Sim*>(h)->fc.nav();
  const float v[16] = {static_cast<float>(n.mode), n.pN, n.pE, n.vN, n.vE, n.wN, n.wE, n.va, n.a, n.s,
                       n.posSd, n.height, n.heightOk ? 1.0f : 0.0f, static_cast<float>(n.features),
                       static_cast<float>(n.vioStatus), static_cast<float>(n.rejects)};
  for (int i = 0; i < 16; ++i) o[i] = v[i];
}

// The self-tuned speed (core/eco_speed.h).
FC_EXPORT void fc_eco(void* h, float* o) {
  const Sim* s = static_cast<Sim*>(h);
  const fc::EcoSpeed& e = s->fc.eco();
  const float v[14] = {s->fc.ecoFlying() ? 1.0f : 0.0f, e.ok() ? 1.0f : 0.0f, e.low() ? 1.0f : 0.0f, e.speed(),
                       e.speedSd(), e.liftSpeed(), e.target(), e.floorSpeed(), e.best(), e.learned().a0 * 57.29578f,
                       e.learned().slope, e.learned().p[0], e.learned().p[1], e.learned().p[2]};
  for (int i = 0; i < 14; ++i) o[i] = v[i];
}
FC_EXPORT void fc_eco_load(void* h, const float* v) {
  fc::EcoLearned l;
  l.a0 = v[0] / 57.29578f; l.slope = v[1];
  for (int i = 0; i < 3; ++i) l.p[i] = v[2 + i];
  l.aKnown = v[1] > 0.0f; l.pKnown = v[3] > 0.0f;
  static_cast<Sim*>(h)->fc.loadEco(l);
}

// ---------------------------------------------------------------------------
// Simulated radio link (sil.py --radio). Called every control step with the
// truth: slant range to the dongle, the mean signal strength there, the
// bank angle (antennas turn away) and whether a command waits for its ACK.
// Heartbeats arrive at 10 Hz when the packet survives; FTM sessions run as
// the controller chooses, their ranges go to the navigation; RSSI medians
// go every 0.5 s (used by the navigation only when FTM is quiet).
// Returns 1 while the ground station has been heard within the last 0.5 s
// (manual frames get through), and sets *lr to the long-range mode flag.
// ---------------------------------------------------------------------------
FC_EXPORT void fc_radio_enable(void* h, float ftm_max_range_m, int seed) {
  Sim* s = static_cast<Sim*>(h);
  s->radio.on = true;
  s->radio.ftmMaxRange = ftm_max_range_m;
  s->radio.seed = static_cast<uint32_t>(seed) * 2654435761u + 1u;
}

// Error model and channel-width options: ground-reflection amplitude (m),
// outlier sessions (%), FTM noise at 40 MHz relative to 20, the 40 MHz
// offset (m), and the dongle's width change blip (min, max ms).
FC_EXPORT void fc_radio_config(void* h, float mp_amp_m, float outlier_pct, float ftm40_gain, float bias40_m,
                               int sw_min_ms, int sw_max_ms) {
  radiosim::RadioSim& r = static_cast<Sim*>(h)->radio;
  r.mpAmp = mp_amp_m;
  r.outlierPct = outlier_pct;
  r.ftm40Gain = ftm40_gain;
  r.bias40 = bias40_m;
  r.swMinMs = static_cast<uint32_t>(sw_min_ms);
  r.swMaxMs = static_cast<uint32_t>(sw_max_ms > sw_min_ms ? sw_max_ms : sw_min_ms + 1);
}

// Baseline for comparisons only: the dongle given at (n, e) for this flight
// (call after arming), as the navigation assumed before it located it.
// FTM ring fit (ring_fit.h): ok, north, east, error ellipse semi-major (m),
// mirror chi-square, bias, path width, rings used, locked by the fit,
// re-check verdict, re-check re-opens (11 floats).
FC_EXPORT void fc_nav_fit(void* h, float* o) {
  const fc::NavOutput& n = static_cast<Sim*>(h)->fc.nav();
  const float v[11] = {static_cast<float>(n.fitOk), n.fitN, n.fitE, n.fitSd, n.fitMirror, n.fitBias, n.fitPathW,
                       static_cast<float>(n.fitUsed), static_cast<float>(n.fitLocked), static_cast<float>(n.fitCheck),
                       static_cast<float>(n.fitReopens)};
  for (int i = 0; i < 11; ++i) o[i] = v[i];
}

FC_EXPORT void fc_nav_dongle_known(void* h, float n, float e, float sd) {
  static_cast<Sim*>(h)->fc.navSetDongleForTest(n, e, sd);
}

FC_EXPORT int fc_radio_step(void* h, uint32_t now_ms, float slant_m, float rssi_mean_dbm, float roll_rad,
                            int cmd_pending, int* lr) {
  Sim* s = static_cast<Sim*>(h);
  return radiosim::step(s->radio, s->fc, now_ms, slant_m, rssi_mean_dbm, roll_rad, cmd_pending != 0, lr);
}

// Radio state for the simulator's log: tier, rssi median, loss, long range,
// FTM frames, period ms, reason, sessions, sessions ok, nav range, range
// source, range age ms, range rejects, learned drag coefficient, channel
// width (20/40), width reason, width switches, fall-backs, sessions thrown
// away (overlapped a change), dongle state, dongle N, E, sd, ring radius,
// candidates, clusters, leading weight, re-checks, FTM reach now, the range
// judged against it, reach state (31 floats).
FC_EXPORT void fc_radio_info(void* h, float* o) {
  Sim* s = static_cast<Sim*>(h);
  radiosim::RadioSim& r = s->radio;
  const uint32_t now = s->fc.status().time_ms;
  const fc::NavOutput& n = s->fc.nav();
  const float v[31] = {static_cast<float>(r.lq.tier()), static_cast<float>(r.lq.rssi(now)), r.lq.loss(),
                       r.lq.longRange() ? 1.0f : 0.0f, static_cast<float>(r.ch.frames),
                       static_cast<float>(r.ch.period100ms * 100), static_cast<float>(r.ch.reason),
                       static_cast<float>(r.sessions), static_cast<float>(r.sessionsOk), n.range,
                       static_cast<float>(n.rangeSrc), static_cast<float>(n.rangeAgeMs > 1e9 ? 1e9 : n.rangeAgeMs),
                       static_cast<float>(n.rangeRejects), n.cdAir,
                       r.bwc.bw() ? 40.0f : 20.0f, static_cast<float>(r.bwc.reason()),
                       static_cast<float>(r.bwc.switches()), static_cast<float>(r.bwc.fallbacks()),
                       static_cast<float>(r.sessionsTainted), static_cast<float>(n.dlState), n.dlN, n.dlE, n.dlSd,
                       n.dlR0, static_cast<float>(n.dlCands), static_cast<float>(n.dlClusters), n.dlLeadW,
                       static_cast<float>(n.dlRechecks), s->fc.reachInfo().reach, s->fc.reachInfo().range,
                       static_cast<float>(s->fc.reachInfo().state)};
  for (int i = 0; i < 31; ++i) o[i] = v[i];
}
