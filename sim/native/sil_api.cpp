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
#include "link/radio_link.h"
#include "link/telemetry.h"

#if defined(_WIN32)
#define FC_EXPORT extern "C" __declspec(dllexport)
#else
#define FC_EXPORT extern "C" __attribute__((visibility("default")))
#endif

namespace {

const int kEventQueue = 256;

// Simulated radio link to the ground dongle (docs/radio-link.md): the same
// LinkQuality and FtmController code as the firmware, with a path-loss and
// FTM error model in place of the radio.
struct RadioSim {
  bool on = false;
  radio::LinkQuality lq;
  radio::FtmController ftm;
  // FTM session in progress
  bool sess = false;
  uint32_t sessStart = 0, sessEnd = 0, sessMid = 0;
  float sessTruth = 0.0f;   // slant range at the middle of the session
  bool midTaken = false;
  radio::FtmChoice ch;
  // error model
  uint32_t seed = 4242;
  float bias = 0.0f;        // slowly wandering offset (reflections, calibration)
  uint32_t nextHbMs = 0, nextRssiMs = 0, hbSeq = 0, lastHeardMs = 0;
  bool heardEver = false;
  float ftmMaxRange = 150.0f;
  float lastValidPct = 0.0f, lastScatter = NAN;
  uint32_t sessions = 0, sessionsOk = 0;
  float gauss() {
    float a = 0.0f;
    for (int i = 0; i < 6; ++i) {
      seed = seed * 1664525u + 1013904223u;
      a += static_cast<float>(seed >> 8) / 16777216.0f;
    }
    return (a - 3.0f) * 1.414f;
  }
  float uni() {
    seed = seed * 1664525u + 1013904223u;
    return static_cast<float>(seed >> 8) / 16777216.0f;
  }
};

struct Sim {
  fc::FlightController fc;
  char events[kEventQueue][96];
  int head, tail;
  RadioSim radio;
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
    case tlm::MSG_IMU: return static_cast<int>(tlm::encodeImu(buf, c, st, *f));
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
      RadioSim& r = s->radio;
      const uint32_t now = st.time_ms;
      tlm::LnkInfo li;
      li.tier = r.lq.tier();
      li.rssi = static_cast<int16_t>(r.lq.rssi(now));
      li.lossPct = r.lq.loss() * 100.0f;
      li.longRange = r.lq.longRange() ? 1 : 0;
      li.ftmRun = r.sess ? 1 : 0;
      li.ftmFrames = r.ch.frames;
      li.ftmPeriodMs = static_cast<uint16_t>(r.ch.period100ms * 100);
      li.ftmReason = r.ch.reason;
      li.ftmValidPct = r.lastValidPct;
      li.ftmScatter = r.lastScatter;
      const fc::NavOutput& n = s->fc.nav();
      li.range = n.range;
      li.rangeSrc = n.rangeSrc;
      li.rangeAgeMs = n.rangeAgeMs;
      return static_cast<int>(tlm::encodeLnk(buf, c, st, li));
    }
    default: return 0;
  }
}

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

FC_EXPORT void fc_push_fix(void* h, uint32_t t_us, const float* pos, float sd, int reset_seq) {
  pilink::Fix m;
  m.t_us = t_us;
  for (int i = 0; i < 3; ++i) m.pos[i] = pos[i];
  m.sd = sd;
  m.reset_seq = static_cast<uint8_t>(reset_seq);
  static_cast<Sim*>(h)->fc.pushFix(m);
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

FC_EXPORT int fc_radio_step(void* h, uint32_t now_ms, float slant_m, float rssi_mean_dbm, float roll_rad,
                            int cmd_pending, int* lr) {
  Sim* s = static_cast<Sim*>(h);
  RadioSim& r = s->radio;
  if (!r.on) return 0;
  const bool lrOn = r.lq.longRange();
  // Signal of one packet: mean path loss, fading (+-4 dB), antennas turned
  // away in a bank (up to ~6 dB at 30 deg).
  const float bankLoss = 6.0f * fminf(fabsf(roll_rad) / 0.52f, 1.5f);
  if (now_ms >= r.nextHbMs) {
    r.nextHbMs = now_ms + 100;
    const float rssi = rssi_mean_dbm - bankLoss + 4.0f * r.gauss();
    // Packet survives: sure above -85 dBm, never below -95 (long-range mode
    // gains about 6 dB of sensitivity).
    const float margin = rssi + (lrOn ? 6.0f : 0.0f);
    // Half the packets arrive at the sensitivity, none 5 dB below it.
    const float p = fminf(fmaxf((margin - radio::kSensNormalDbm + 5.0f) / 10.0f, 0.0f), 1.0f);
    if (r.uni() < p) {
      r.lq.onRx(now_ms, static_cast<int8_t>(fmaxf(fminf(rssi, -1.0f), -127.0f)));
      r.lq.onHeartbeat(now_ms, r.hbSeq);
      r.lastHeardMs = now_ms;
      r.heardEver = true;
    }
    ++r.hbSeq;
  }
  r.lq.update(now_ms);
  if (lr) *lr = r.lq.longRange() ? 1 : 0;
  // RSSI medians to the navigation (it ignores them while FTM is fresh).
  if (now_ms >= r.nextRssiMs) {
    r.nextRssiMs = now_ms + 500;
    const int med = r.lq.rssi(now_ms);
    if (r.lq.tier() == radio::TIER_LOST && r.heardEver) {
      // Nothing heard: at least as far as the edge of the link.
      const fc::Params& pp = s->fc.params();
      fc::RangeMeas m;
      memset(&m, 0, sizeof(m));
      m.kind = 3;
      m.t_us = now_ms * 1000u;
      m.range = radio::lostLinkMinRange(pp.rssi_p0_dbm, pp.rssi_exp, r.lq.longRange());
      s->fc.pushRange(m);
    } else if (med != 127) {
      fc::RangeMeas m;
      memset(&m, 0, sizeof(m));
      m.kind = 2;
      m.t_us = (now_ms - radio::kRssiMedianLagMs) * 1000u;
      m.rssi = static_cast<float>(med) + bankLoss;
      m.edgeDbm = radio::rssiEdgeDbm(r.lq.longRange());  // the median includes the bank loss; nav adds its own sd
      s->fc.pushRange(m);
    }
  }
  // FTM sessions.
  r.bias += (0.0f - r.bias) * 0.002f + 0.03f * r.gauss();  // ~1 m, wandering over tens of seconds
  if (r.sess) {
    if (!r.midTaken && now_ms >= r.sessMid) {
      r.sessTruth = slant_m;
      r.midTaken = true;
    }
    if (now_ms >= r.sessEnd) {
      r.sess = false;
      ++r.sessions;
      const bool ok = r.heardEver && (now_ms - r.lastHeardMs) < 500 && r.sessTruth < r.ftmMaxRange && !r.lq.longRange();
      uint8_t valid = 0;
      float scatter = NAN;
      if (ok) {
        const float vf = fminf(fmaxf(0.84f + 0.08f * r.gauss(), 0.3f), 1.0f);
        valid = static_cast<uint8_t>(r.ch.frames * vf);
        scatter = 2.0f * (0.8f + 0.2f * r.uni());  // per-frame spread, m
        const radio::FtmRange fr = radio::ftmToRange(r.sessStart, now_ms,
                                                     (r.sessTruth + r.bias + scatter / sqrtf(fmaxf(valid, 1)) * r.gauss()) * 100.0f,
                                                     valid, scatter);
        fc::RangeMeas m;
        memset(&m, 0, sizeof(m));
        m.kind = 1;
        m.t_us = fr.tMidMs * 1000u;
        m.range = fr.range;
        m.sd = fr.sd;
        s->fc.pushRange(m);
        ++r.sessionsOk;
        r.lastValidPct = 100.0f * valid / r.ch.frames;
        r.lastScatter = scatter;
      }
      r.ftm.report(now_ms, ok, r.ch.frames, valid, now_ms - r.sessStart, scatter);
    }
  }
  if (!r.sess) {
    const fc::Params& p = s->fc.params();
    const fc::NavOutput& n = s->fc.nav();
    const FcStatus& st = s->fc.status();
    radio::FtmContext c;
    memset(&c, 0, sizeof(c));
    c.nowMs = now_ms;
    c.mode = static_cast<uint8_t>(p.ftm_mode + 0.5f);
    c.fixedFrames = static_cast<uint8_t>(p.ftm_frames);
    c.fixedPeriodMs = static_cast<uint16_t>(p.ftm_period_ms);
    c.airtimePct = p.ftm_airtime_pct;
    c.tier = r.lq.tier();
    c.longRange = r.lq.longRange();
    c.connected = r.heardEver && (now_ms - r.lastHeardMs) < 1000;
    c.cmdPending = cmd_pending != 0;
    c.powerSave = p.power_save > 0.5f;
    c.armed = st.phase >= FC_PHASE_ARMING && st.phase != FC_PHASE_LANDED;
    c.vioOk = n.mode == fc::NAV_VIO;
    c.posSd = n.posSd;
    c.horiz = sqrtf((n.pN - p.anchor_n_m) * (n.pN - p.anchor_n_m) + (n.pE - p.anchor_e_m) * (n.pE - p.anchor_e_m));
    c.height = st.altitude_m - p.anchor_up_m;
    r.ch = r.ftm.next(c);
    if (r.ch.run) {
      r.sess = true;
      r.midTaken = false;
      r.sessStart = now_ms;
      const uint32_t dur = (r.ch.frames <= 24 ? 4u : 8u) * r.ch.period100ms * 100u;
      r.sessEnd = now_ms + dur;
      r.sessMid = now_ms + dur / 2;
    }
  }
  return (r.heardEver && (now_ms - r.lastHeardMs) < 500) ? 1 : 0;
}

// Radio state for the simulator's log: tier, rssi median, loss, long range,
// FTM frames, period ms, reason, sessions, sessions ok, nav range, range
// source, range age ms, range rejects, learned drag coefficient (14 floats).
FC_EXPORT void fc_radio_info(void* h, float* o) {
  Sim* s = static_cast<Sim*>(h);
  RadioSim& r = s->radio;
  const uint32_t now = s->fc.status().time_ms;
  const fc::NavOutput& n = s->fc.nav();
  const float v[14] = {static_cast<float>(r.lq.tier()), static_cast<float>(r.lq.rssi(now)), r.lq.loss(),
                       r.lq.longRange() ? 1.0f : 0.0f, static_cast<float>(r.ch.frames),
                       static_cast<float>(r.ch.period100ms * 100), static_cast<float>(r.ch.reason),
                       static_cast<float>(r.sessions), static_cast<float>(r.sessionsOk), n.range,
                       static_cast<float>(n.rangeSrc), static_cast<float>(n.rangeAgeMs > 1e9 ? 1e9 : n.rangeAgeMs),
                       static_cast<float>(n.rangeRejects), n.cdAir};
  for (int i = 0; i < 14; ++i) o[i] = v[i];
}
