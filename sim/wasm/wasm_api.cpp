// wasm_api.cpp - The real flight core, compiled to WebAssembly for the
// browser simulator in the ground station (ground/web/static/sim/).
//
// It plays the part of app.cpp on the real board: the page hands it sensor
// samples, it runs fc::FlightController, and the page talks to it only
// through the telemetry protocol (the same frames a real aircraft sends and
// accepts). Build: sim/wasm/build.sh
#include "core/events.h"
#include "core/fc_types.h"
#include "core/flight_controller.h"
#include "core/params.h"
#include "link/telemetry.h"
#include "../common/radio_sim.h"

#define EXPORT extern "C" __attribute__((visibility("default")))

namespace {

fc::FlightController gFc;
FcSensorFrame gFrame;
tlm::ImuMean gMeanImu;
FcOutputs gOut;
tlm::GcsLink gLink;
bool gConsoleArm = false;
bool gWasArmed = false;
uint8_t gMission = FC_MISSION_CIRCUIT;
bool gGcsManual = false;
radiosim::RadioSim gRadio;  // simulated link to the ground dongle (fc_radio_*)

char gIo[256];  // shared buffer between JavaScript and the core

// Line queue for console replies and event frames.
const int kQ = 160;
char gQueue[kQ][120];
int gHead = 0, gTail = 0;

void push(const char* s) {
  const int next = (gHead + 1) % kQ;
  if (next == gTail) gTail = (gTail + 1) % kQ;  // drop the oldest
  int i = 0;
  for (; s[i] && i < 118; ++i) gQueue[gHead][i] = s[i];
  gQueue[gHead][i] = '\0';
  gHead = next;
}

// --- tiny formatting helpers (no printf in this build) ---------------------
struct Str {
  char b[120];
  int n;
  Str() : n(0) { b[0] = '\0'; }
  Str& s(const char* t) {
    while (*t && n < 118) b[n++] = *t++;
    b[n] = '\0';
    return *this;
  }
  Str& i(long v) {
    char t[12];
    int k = 0;
    bool neg = v < 0;
    unsigned long u = neg ? static_cast<unsigned long>(-v) : static_cast<unsigned long>(v);
    do { t[k++] = static_cast<char>('0' + u % 10); u /= 10; } while (u && k < 11);
    if (neg) s("-");
    while (k) { char c[2] = {t[--k], 0}; s(c); }
    return *this;
  }
  Str& f(float v, int dec) {
    if (!(v == v)) return s("nan");
    if (v < 0) { s("-"); v = -v; }
    long scale = 1;
    for (int k = 0; k < dec; ++k) scale *= 10;
    long sc = static_cast<long>(v * scale + 0.5f);
    i(sc / scale);
    if (dec) {
      s(".");
      long fr = sc % scale;
      for (long d = scale / 10; d; d /= 10) { char c[2] = {static_cast<char>('0' + (fr / d) % 10), 0}; s(c); }
    }
    return *this;
  }
};

bool eq(const char* a, const char* b) {
  while (*a && *a == *b) { ++a; ++b; }
  return *a == *b;
}

void onEvent(void*, uint32_t t, fc::EventId id, float value) {
  char text[64];
  fc::eventText(id, text, sizeof(text));
  Str m;
  m.s(text).s(" ");
  if (id == fc::EV_PHASE) m.s(fc::phaseName(static_cast<uint8_t>(value)));
  else m.f(value, 3);
  char frame[tlm::kMaxLine];
  if (tlm::encodeEvt(frame, sizeof(frame), t, fc::eventLevel(id), m.b)) push(frame);
}

void reply(const char* s) {
  Str m;
  m.s(s).s("\r\n");
  push(m.b);
}

// The subset of the board console (app.cpp handleCommand) that makes sense
// in the simulator.
void command(char* line) {
  char* argv[5] = {0, 0, 0, 0, 0};
  int argc = 0;
  for (char* p = line; *p && argc < 5;) {
    while (*p == ' ') *p++ = '\0';
    if (!*p) break;
    argv[argc++] = p;
    while (*p && *p != ' ') ++p;
  }
  if (!argc) return;
  const char* cmd = argv[0];
  const bool armed = gOut.armed != 0;
  if (eq(cmd, "help") || eq(cmd, "?")) {
    reply("commands (simulator):");
    reply("  status | calib | mission N | arm yes | disarm");
    reply("  params | get NAME | set NAME VALUE | save | defaults | aszero");
    reply("  avoid climb|left|right|off");
  reply("  glide                     motor off, circle down and land");
  reply("  magcal start|stop         compass calibration (turn the plane around)");
  reply("  gear up|down              retractable gear (manual flying)");
  reply("  gear cal                  calibrate the gear servo feedback (bench)");
  reply("  fbw stab|direct           manual flying: stabilized or direct");
  reply("  magmot start|stop         compass motor test (propeller spins)");
  reply("  powersave on|off          minimum sensor and telemetry rates");
  } else if (eq(cmd, "status")) {
    const FcStatus& s = gFc.status();
    Str m;
    m.s("board SIMULATOR (browser)  phase ").s(fc::phaseName(s.phase)).s("  armed ")
        .i(gOut.armed).s("  mission ").i(gMission).s("  calibrated ").i(s.calibrated);
    reply(m.b);
  } else if (eq(cmd, "calib")) {
    gFc.requestCalibration();
  } else if (eq(cmd, "mission") && argv[1]) {
    long m = 0;
    for (const char* c = argv[1]; *c >= '0' && *c <= '9'; ++c) m = m * 10 + (*c - '0');
    if (armed || m < 0 || m >= FC_MISSION_COUNT) {
      reply("refused");
    } else {
      gMission = static_cast<uint8_t>(m);
      Str r;
      r.s("mission ").i(m);
      reply(r.b);
    }
  } else if (eq(cmd, "arm")) {
    if (argv[1] && eq(argv[1], "yes")) {
      gConsoleArm = true;
      reply("arm requested - PROPELLER WILL SPIN after the countdown");
    } else if (argv[1] && eq(argv[1], "override")) {
      reply(gFc.requestArmOverride() ? "arm override: countdown starts" : "arm override refused: not waiting");
    } else {
      reply("type 'arm yes' to confirm");
    }
  } else if (eq(cmd, "prepare")) {
    reply("ok (no Pi in the browser simulator)");
  } else if (eq(cmd, "disarm")) {
    gConsoleArm = false;
    gFc.requestDisarm(false);
  } else if (eq(cmd, "params")) {
    for (int i = 0; i < fc::paramCount(); ++i) {
      float v = 0;
      fc::paramGet(gFc.params(), fc::paramName(i), &v);
      Str m;
      m.s(fc::paramName(i)).s(" = ").f(v, 4).s("   # ").s(fc::paramDescription(i));
      reply(m.b);
    }
  } else if (eq(cmd, "get") && argv[1]) {
    float v;
    if (fc::paramGet(gFc.params(), argv[1], &v)) {
      Str m;
      m.s(argv[1]).s(" = ").f(v, 4);
      reply(m.b);
    } else {
      reply("unknown parameter");
    }
  } else if (eq(cmd, "set") && argv[1] && argv[2]) {
    if (armed) {
      reply("refused while armed");
    } else {
      // tiny strtod
      const char* c = argv[2];
      float sign = 1, v = 0, frac = 0.1f;
      if (*c == '-') { sign = -1; ++c; }
      bool dot = false, any = false;
      for (; *c; ++c) {
        if (*c == '.') { dot = true; continue; }
        if (*c < '0' || *c > '9') { any = false; break; }
        any = true;
        if (!dot) v = v * 10 + (*c - '0');
        else { v += (*c - '0') * frac; frac *= 0.1f; }
      }
      fc::Params backup = gFc.params();
      if (!any || !fc::paramSet(gFc.params(), argv[1], sign * v)) {
        reply("unknown parameter or out of range");
      } else if (!gFc.applyParams()) {
        gFc.params() = backup;
        gFc.applyParams();
        reply("rejected: inconsistent with other parameters");
      } else {
        reply("ok (not saved - use 'save')");
      }
    }
  } else if (eq(cmd, "save")) {
    reply("saved (simulator: kept until the page is reloaded)");
  } else if (eq(cmd, "defaults")) {
    if (!armed) {
      fc::loadDefaultParams(gFc.params());
      gFc.applyParams();
      reply("defaults restored");
    }
  } else if (eq(cmd, "glide")) {
    reply(gFc.requestGlide() ? "gliding down" : "glide refused (not flying)");
  } else if (eq(cmd, "return")) {
    const char* bad = gFc.requestReturn();
    Str r;
    r.s(bad ? "return refused: " : "returning to land").s(bad ? bad : "");
    reply(r.b);
  } else if (eq(cmd, "nofly")) {
    const char* bad = gFc.noFlyCommand(argv[1], argv[2]);
    Str r;
    r.s(bad ? "nofly refused: " : "nofly ok").s(bad ? bad : "");
    reply(r.b);
  } else if (eq(cmd, "powersave") && argv[1]) {
    const bool on = eq(argv[1], "on") || eq(argv[1], "1");
    fc::paramSet(gFc.params(), "power_save", on ? 1.0f : 0.0f);
    reply(on ? "power saving on" : "power saving off");
  } else if (eq(cmd, "avoid") && argv[1]) {
    const int k = eq(argv[1], "climb") ? 1 : eq(argv[1], "left") ? 2 : eq(argv[1], "right") ? 3 : 0;
    reply(gFc.requestAvoid(k) ? "avoid ok" : "avoid refused");
  } else if (eq(cmd, "plan")) {
    const char* bad = gFc.planCommand(argv[1], argv[2], argv[3]);
    Str r;
    r.s(bad ? "plan refused: " : "plan ok").s(bad ? bad : "");
    reply(r.b);
  } else if (eq(cmd, "eco") && argv[1] && eq(argv[1], "reset")) {
    reply(gFc.forgetEco() ? "forgotten: the next flight learns it afresh" : "refused while armed");
  } else if (eq(cmd, "runway")) {
    reply(tlm::runwayCommand(gFc, argv[1], argv[2], argv[3], argv[4]) ? "runway ok" : "use: runway here | runway DN DE HDG [ok]");
  } else if (eq(cmd, "aszero")) {
    gFc.requestAirspeedZero();
    reply("zeroing airspeed for 3 s");
  } else if (eq(cmd, "gear") && argv[1] && eq(argv[1], "cal")) {
    reply(gFc.requestGearCal() ? "gear calibration: hold the plane off the ground - gear goes up, then down"
                               : "refused: needs retractable gear, disarmed, on the bench");
  } else if (eq(cmd, "gear") && argv[1]) {
    const bool down = eq(argv[1], "down");
    reply(gFc.requestGear(down) ? (down ? "gear going down" : "gear going up")
                                : "refused: fixed gear, or not flying manually");
  } else if (eq(cmd, "fbw") && argv[1]) {
    const bool stab = eq(argv[1], "stab") || eq(argv[1], "on") || eq(argv[1], "1");
    gFc.params().fbw_mode = stab ? 1.0f : 0.0f;
    reply(stab ? "manual flying: stabilized" : "manual flying: direct");
  } else if (eq(cmd, "magcal") && argv[1]) {
    const bool start = eq(argv[1], "start");
    const bool ok = gFc.requestMagCal(start);
    reply(start ? (ok ? "compass calibration: turn the plane through every orientation"
                      : "refused while armed")
                : (ok ? "compass calibrated" : "compass calibration failed"));
  } else if (eq(cmd, "magmot") && argv[1]) {
    const bool start = eq(argv[1], "start");
    const bool ok = gFc.requestMagMot(start);
    reply(start ? (ok ? "compass motor test: propeller spins up - hold the plane"
                      : "refused: armed, or no current sensor")
                : "compass motor test stopped");
  } else if (eq(cmd, "tlm") || eq(cmd, "wifi") || eq(cmd, "servotest") || eq(cmd, "sensors")) {
    reply("not needed in the simulator");
  } else {
    reply("unknown command - type help");
  }
}

}  // namespace

EXPORT char* fc_io() { return gIo; }

// Parameters by index, so the simulator can keep them across a restart.
EXPORT int fc_param_count() { return fc::paramCount(); }
EXPORT const char* fc_param_name_at(int i) { return fc::paramName(i); }
EXPORT float fc_param_get_at(int i) {
  float v = 0;
  fc::paramGet(gFc.params(), fc::paramName(i), &v);
  return v;
}
EXPORT int fc_param_set_at(int i, float v) {
  if (!fc::paramSet(gFc.params(), fc::paramName(i), v)) return 0;
  return gFc.applyParams() ? 1 : 0;
}

EXPORT void fc_init() {
  gFc.setEventSink(onEvent, nullptr);
  gFc.begin();
  for (int i = 0; i < FC_RC_CHANNELS; ++i) gFrame.rc_us[i] = 1500;
  gFrame.rc_us[2] = 1000;
  gFrame.rc_us[4] = 1000;
  gFrame.gear_fb = FC_GEAR_FB_NONE;
}

EXPORT void fc_set_imu(float gx, float gy, float gz, float ax, float ay, float az, int ok) {
  gFrame.gyro[0] = gx; gFrame.gyro[1] = gy; gFrame.gyro[2] = gz;
  gFrame.accel[0] = ax; gFrame.accel[1] = ay; gFrame.accel[2] = az;
  gFrame.imu_ok = ok ? 1 : 0;
  gFrame.imu_new = ok ? 1 : 0;
}
EXPORT void fc_set_baro(float pa, float tc, int ok, int isNew) {
  gFrame.baro_pressure_pa = pa; gFrame.baro_temp_c = tc;
  gFrame.baro_ok = ok ? 1 : 0; gFrame.baro_new = isNew ? 1 : 0;
}
EXPORT void fc_set_range(float m, int ok, int isNew, int inLimits) {
  gFrame.range_m = m; gFrame.range_ok = ok ? 1 : 0;
  gFrame.range_new = isNew ? 1 : 0; gFrame.range_in_limits = inLimits ? 1 : 0;
}
EXPORT void fc_set_airspeed(float dp, int ok, int isNew) {
  gFrame.diff_pressure_pa = dp; gFrame.airspeed_ok = ok ? 1 : 0;
  gFrame.airspeed_new = isNew ? 1 : 0;
}
EXPORT void fc_set_current(float a, int ok) {
  gFrame.battery_a = a;
  gFrame.current_ok = ok ? 1 : 0;
}
// Redundant sensors (sensor_manager.h).
EXPORT void fc_set_imu2(float gx, float gy, float gz, float ax, float ay, float az, int ok, int isNew) {
  gFrame.gyro2[0] = gx; gFrame.gyro2[1] = gy; gFrame.gyro2[2] = gz;
  gFrame.accel2[0] = ax; gFrame.accel2[1] = ay; gFrame.accel2[2] = az;
  gFrame.imu2_ok = ok ? 1 : 0;
  gFrame.imu2_new = isNew ? 1 : 0;
}
EXPORT void fc_set_mag(int which, float x, float y, float z, int ok, int isNew) {
  float* m = which == 2 ? gFrame.mag2 : gFrame.mag1;
  m[0] = x; m[1] = y; m[2] = z;
  if (which == 2) { gFrame.mag2_ok = ok ? 1 : 0; gFrame.mag2_new = isNew ? 1 : 0; }
  else { gFrame.mag1_ok = ok ? 1 : 0; gFrame.mag1_new = isNew ? 1 : 0; }
}
EXPORT void fc_set_gear_fb(int v) { gFrame.gear_fb = static_cast<uint16_t>(v); }

EXPORT void fc_set_baro2(float pa, int ok, int isNew) {
  gFrame.baro2_pa = pa;
  gFrame.baro2_ok = ok ? 1 : 0;
  gFrame.baro2_new = isNew ? 1 : 0;
}

EXPORT void fc_set_battery(float v, int ok) {
  gFrame.battery_v = v * gFc.params().batt_scale;
  gFrame.battery_ok = ok ? 1 : 0;
}
EXPORT float fc_param(const char* name) {
  float v = 0;
  fc::paramGet(gFc.params(), name, &v);
  return v;
}

// One control cycle. now_us: simulation time. Returns 1 while armed.
EXPORT int fc_step(uint32_t nowUs) {
  const uint32_t ms = nowUs / 1000u;
  gFrame.rc_ok = 0;  // no RC receiver in the simulator
  gGcsManual = gLink.applyToFrame(gFrame, ms);
  if (!gFrame.rc_ok) {
    for (int i = 0; i < FC_RC_CHANNELS; ++i) gFrame.rc_us[i] = 1500;
    gFrame.rc_us[2] = 1000;
    gFrame.rc_us[4] = 1000;
  }
  gFrame.mission_select = gMission;
  gFrame.arm_request = gConsoleArm ? 1 : 0;
  gFc.update(gFrame, nowUs, gOut);
  gMeanImu.add(gFrame);
  if ((gWasArmed && !gOut.armed) || gFc.armRequestSpent()) gConsoleArm = false;
  gWasArmed = gOut.armed != 0;
  return gOut.armed;
}

// Outputs: 0 aileron L, 1 aileron R, 2 elevator, 3 rudder (deg), 4 throttle.
EXPORT float fc_out(int i) {
  switch (i) {
    case 0: return gOut.aileron_left_deg;
    case 1: return gOut.aileron_right_deg;
    case 2: return gOut.elevator_deg;
    case 3: return gOut.rudder_deg;
    case 4: return gOut.throttle;
    case 5: return gOut.gear_down;
    case 6: return gFc.idle() ? 1.0f : 0.0f;
    case 7: return gFc.status().yaw_deg;   // the attitude estimate's heading (simulator checks)
    default: return 0.0f;
  }
}

// Encodes telemetry message `msg` (tlm::MsgId) into fc_io(); returns length.
EXPORT int fc_tlm(int msg, float cpuPct) {
  const FcStatus& st = gFc.status();
  const size_t c = sizeof(gIo);
  switch (msg) {
    case tlm::MSG_SYS: {
      tlm::LinkInfo li;
      li.batt_warn_v = gFc.params().batt_warn_v;
      li.batt_crit_v = gFc.params().batt_crit_v;
      li.gcs_manual = gGcsManual ? 1 : 0;
      li.cpu_pct = cpuPct;
      li.power_save = gFc.idle() ? 2 : (gFc.params().power_save > 0.5f ? 1 : 0);
      return static_cast<int>(tlm::encodeSys(gIo, c, st, gOut, gFrame, li));
    }
    case tlm::MSG_ATT: return static_cast<int>(tlm::encodeAtt(gIo, c, st, gFrame));
    case tlm::MSG_ALT: return static_cast<int>(tlm::encodeAlt(gIo, c, st, gFrame));
    case tlm::MSG_OUT: return static_cast<int>(tlm::encodeOut(gIo, c, st, gOut));
    case tlm::MSG_IMU: { float vib; const FcSensorFrame m = gMeanImu.take(gFrame, &vib); return static_cast<int>(tlm::encodeImu(gIo, c, st, m, vib)); }
    case tlm::MSG_RC: return static_cast<int>(tlm::encodeRc(gIo, c, st, gFrame));
    case tlm::MSG_SEN: return static_cast<int>(tlm::encodeSen(gIo, c, st, gFc.usedFrame(gFrame)));
    case tlm::MSG_CAL: return static_cast<int>(tlm::encodeCal(gIo, c, st, gFc.calStatus()));
    case tlm::MSG_SPD:
      return static_cast<int>(tlm::encodeSpd(gIo, c, st, gFc.calStatus(), gFc.params().cruise_obj,
                                             gFc.params().cruise_speed_mps));
    case tlm::MSG_RED:
      return static_cast<int>(tlm::encodeRed(gIo, c, st, gFc.redundancy(), gFc.params().as_src));
    case tlm::MSG_TKO:
      return static_cast<int>(tlm::encodeTko(gIo, c, st, gFc.takeoff(), gFc.params().runway_length_m,
                                             gFc.params().fbw_mode));
    case tlm::MSG_NAV: return static_cast<int>(tlm::encodeNav(gIo, c, st, gFc.nav()));
    case tlm::MSG_PI: {
      pilink::State ps;
      gFc.piState(&ps);
      return static_cast<int>(tlm::encodePi(gIo, c, st, gFc.piHealth(), gFc.piAlive(), ps.vio_req));
    }
    case tlm::MSG_LNK: {
      if (!gRadio.on) return 0;
      tlm::LnkInfo li;
      radiosim::lnkInfo(gRadio, gFc, st.time_ms, li);
      return static_cast<int>(tlm::encodeLnk(gIo, c, st, li));
    }
    case tlm::MSG_DLC: {
      if (!gRadio.on) return 0;
      tlm::DlcInfo d;
      radio::fillDlc(d, gFc);
      return static_cast<int>(tlm::encodeDlc(gIo, c, st, d));
    }
    case tlm::MSG_RNG: {
      if (!gRadio.on) return 0;
      tlm::RngInfo d;
      radio::fillRng(d, gFc);
      return d.n ? static_cast<int>(tlm::encodeRng(gIo, c, st, d)) : 0;
    }
    case tlm::MSG_DFT: {
      if (!gRadio.on) return 0;
      tlm::DftInfo d;
      radio::fillDft(d, gFc);
      return (d.ok || d.locked) ? static_cast<int>(tlm::encodeDft(gIo, c, st, d)) : 0;
    }
    case tlm::MSG_RDY: {
      const fc::ReadyStatus& r = gFc.ready();
      const tlm::RdyInfo d = {r.stage, r.unmet, r.skipped, r.left_s, 3, 0};
      return static_cast<int>(tlm::encodeRdy(gIo, c, st, d));
    }
    case tlm::MSG_FPL: {
      const fc::FlightController::PlanInfo p = gFc.planInfo();
      return p.state ? static_cast<int>(tlm::encodeFpl(gIo, c, st, p)) : 0;
    }
    case tlm::MSG_NFZ: {
      const fc::FlightController::NoFlyInfo z = gFc.noFlyInfo();
      return z.state ? static_cast<int>(tlm::encodeNfz(gIo, c, st, z)) : 0;
    }
    case tlm::MSG_RWY: return gOut.armed ? static_cast<int>(tlm::encodeRwy(gIo, c, st, gFc.runwayInfo())) : 0;
    case tlm::MSG_ECO: return gFc.inFlight() ? static_cast<int>(tlm::encodeEco(gIo, c, st, gFc)) : 0;
    case tlm::MSG_GLD: return gFc.inFlight() ? static_cast<int>(tlm::encodeGld(gIo, c, st, gFc)) : 0;
    case tlm::MSG_GLP: return gFc.inFlight() ? static_cast<int>(tlm::encodeGlp(gIo, c, st, gFc)) : 0;
    default: return 0;
  }
}

// ---------------------------------------------------------------------------
// Simulated Pi Zero (static/sim/browsersim.js SimPi): VIO results and health
// go in exactly as the firmware hands them over from the UART; the state the
// firmware would send to the Pi comes out. Same as sim/native/sil_api.cpp.
// ---------------------------------------------------------------------------
EXPORT void fc_push_vio(uint32_t t_us, float px, float py, float pz, float vx, float vy, float vz, float yaw,
                        float pos_sd, float vel_sd, int features, int status, int reset_seq) {
  pilink::Vio m;
  memset(&m, 0, sizeof(m));
  m.t_us = t_us;
  m.pos[0] = px; m.pos[1] = py; m.pos[2] = pz;
  m.vel[0] = vx; m.vel[1] = vy; m.vel[2] = vz;
  m.yaw_rad = yaw;
  m.pos_sd = pos_sd;
  m.vel_sd = vel_sd;
  m.features = static_cast<uint16_t>(features);
  m.status = static_cast<uint8_t>(status);
  m.reset_seq = static_cast<uint8_t>(reset_seq);
  gFc.pushVio(m);
}

EXPORT void fc_push_fix(uint32_t t_us, float x, float y, float sdx, float sdy, int seq) {
  pilink::Fix m;
  m.t_us = t_us;
  m.pos[0] = x;
  m.pos[1] = y;
  m.pos[2] = 0.0f;
  m.sd = sdx;
  m.sd_y = sdy;
  m.reset_seq = static_cast<uint8_t>(seq);
  gFc.pushFix(m);
}

EXPORT void fc_push_runway(float axis, float centre, float width, float length) {
  const pilink::Runway r = {axis, centre, width, length};
  gFc.pushRunway(r);
}

// The Pi's working times and missed pictures, sent with the next health message
pilink::Health gPiWork;
EXPORT void fc_pi_work(int dropped, int look, int lookDue, int video) {
  gPiWork.dropped = static_cast<uint16_t>(dropped);
  gPiWork.look_ms = static_cast<uint16_t>(look);
  gPiWork.look_due_ms = static_cast<uint16_t>(lookDue);
  gPiWork.video_ms = static_cast<uint16_t>(video);
}

EXPORT void fc_push_pi_health(int cpu, int temp, int freq, int lag, int mode) {
  pilink::Health m;
  memset(&m, 0, sizeof(m));
  m.cpu_pct = static_cast<uint8_t>(cpu);
  m.temp_c = static_cast<int8_t>(temp);
  m.freq_mhz = static_cast<uint16_t>(freq);
  m.lag_ms = static_cast<uint16_t>(lag);
  m.mode = static_cast<uint8_t>(mode);
  m.dropped = gPiWork.dropped;
  m.look_ms = gPiWork.look_ms;
  m.look_due_ms = gPiWork.look_due_ms;
  m.video_ms = gPiWork.video_ms;
  gFc.pushPiHealth(m);
}

// Its heading and the runway's, rad (what: 0, 1).
EXPORT float fc_pi_heading(int what) {
  pilink::State st;
  gFc.piState(&st);
  return what ? st.heading_ref_rad : st.yaw_rad;
}

// What the firmware asks of the Pi: 0 vio_req, 1 quality, 2 reset_seq.
EXPORT int fc_pi_state(int what) {
  pilink::State st;
  gFc.piState(&st);
  return what == 0 ? st.vio_req : what == 1 ? st.quality : st.reset_seq;
}

// Navigation output for the simulator's own checks: 0 mode, 1 pN, 2 pE,
// 3 posSd, 4 va, 5 wN, 6 wE, 7 range, 8 rangeSrc, 9 cdAir, 10 dongle state,
// 11 dongle N, 12 dongle E, 13 dongle sd, 14 ring r0, 15 candidates,
// 16 clusters, 17 leading weight, 18 re-checks, 33 lock being checked, 34 locks moved.
EXPORT float fc_nav_at(int i) {
  const fc::NavOutput& n = gFc.nav();
  switch (i) {
    case 0: return static_cast<float>(n.mode);
    case 1: return n.pN;
    case 2: return n.pE;
    case 3: return n.posSd;
    case 4: return n.va;
    case 5: return n.wN;
    case 6: return n.wE;
    case 7: return n.range;
    case 8: return static_cast<float>(n.rangeSrc);
    case 9: return n.cdAir;
    case 10: return static_cast<float>(n.dlState);
    case 11: return n.dlN;
    case 12: return n.dlE;
    case 13: return n.dlSd;
    case 14: return n.dlR0;
    case 15: return static_cast<float>(n.dlCands);
    case 16: return static_cast<float>(n.dlClusters);
    case 17: return n.dlLeadW;
    case 30: return n.dlAltW;
    case 31: return n.dlAltN;
    case 32: return n.dlAltE;
    case 18: return static_cast<float>(n.dlRechecks);
    case 33: return static_cast<float>(n.dlCheck);
    case 34: return static_cast<float>(n.dlMoves);
    default: return 0.0f;
  }
}

// ---------------------------------------------------------------------------
// The dead reckoning page: copies of the plane's own navigation filter that
// take the same measurements but have other sensors. 0 = no pitot, 1 = with a
// pitot, 2 = no pitot and no camera navigation from the start on. They start
// as a copy of the plane's filter at that moment and steer nothing.
// ---------------------------------------------------------------------------
namespace {
const int kShadows = 3;
fc::NavFilter gShadow[kShadows];
bool gShadowOn = false;
float gShadowPitot = -1.0f;
void shadowVio(const pilink::Vio& m) { gShadow[0].addVio(m); gShadow[1].addVio(m); }
void shadowRange(const fc::RangeMeas& m) { for (int i = 0; i < kShadows; ++i) gShadow[i].addRange(m); }
void shadowStep(const fc::NavInputs& in) {
  for (int i = 0; i < kShadows; ++i) {
    fc::NavInputs s = in;
    s.airspeedOk = i == 1 && gShadowPitot > 0.0f;
    s.airspeed = s.airspeedOk ? gShadowPitot : 0.0f;
    gShadow[i].step(s);
  }
}
}  // namespace
EXPORT void fc_shadow_start(int on) {
  gShadowOn = on != 0;
  for (int i = 0; i < kShadows; ++i) if (gShadowOn) gShadow[i] = gFc.navFilter();
  gFc.navTap.vio = gShadowOn ? shadowVio : nullptr;
  gFc.navTap.range = gShadowOn ? shadowRange : nullptr;
  gFc.navTap.step = gShadowOn ? shadowStep : nullptr;
}
EXPORT void fc_shadow_pitot(float mps) { gShadowPitot = mps; }
// 0 mode, 1 pN, 2 pE, 3 posSd, 4 dongle state, 5 va, 6 wN, 7 wE
EXPORT float fc_shadow_at(int k, int i) {
  if (!gShadowOn || k < 0 || k >= kShadows) return 0.0f;
  const fc::NavOutput& n = gShadow[k].out();
  const float v[8] = {static_cast<float>(n.mode), n.pN, n.pE, n.posSd, static_cast<float>(n.dlState), n.va, n.wN, n.wE};
  return i >= 0 && i < 8 ? v[i] : 0.0f;
}

// ---------------------------------------------------------------------------
// Simulated radio link to the ground dongle (sim/common/radio_sim.h).
// fc_radio_step returns bit 0 = the ground station heard in the last 0.5 s
// (its frames get through), bit 1 = long-range mode.
// ---------------------------------------------------------------------------
EXPORT void fc_radio_enable(int on, float ftm_max_range_m, int seed) {
  gRadio.on = on != 0;
  gRadio.ftmMaxRange = ftm_max_range_m;
  gRadio.seed = static_cast<uint32_t>(seed) * 2654435761u + 1u;
}

// Error model and channel width (radio_sim.h): ground reflections (m),
// outlier sessions (%), FTM noise at 40 MHz relative to 20, 40 MHz offset
// (m), the width change's link blip (ms).
EXPORT void fc_radio_config(float mp_amp_m, float outlier_pct, float ftm40_gain, float bias40_m, int sw_min_ms,
                            int sw_max_ms) {
  gRadio.mpAmp = mp_amp_m;
  gRadio.outlierPct = outlier_pct;
  gRadio.ftm40Gain = ftm40_gain;
  gRadio.bias40 = bias40_m;
  gRadio.swMinMs = static_cast<uint32_t>(sw_min_ms);
  gRadio.swMaxMs = static_cast<uint32_t>(sw_max_ms > sw_min_ms ? sw_max_ms : sw_min_ms + 1);
}

EXPORT int fc_radio_step(uint32_t now_ms, float slant_m, float rssi_mean_dbm, float roll_rad) {
  int lr = 0;
  const int heard = radiosim::step(gRadio, gFc, now_ms, slant_m, rssi_mean_dbm, roll_rad, false, &lr);
  return heard | (lr << 1);
}

// 0 sessions, 1 sessions ok, 2 session running, 3 session start ms,
// 4 session end ms (planned), 5 channel width (20/40), 6 width reason,
// 7 width switches, 8 fall-backs, 9 sessions thrown away, 10 the dongle's
// own width, 11 width changing, 12 session width.
// Telemetry airtime: the browser reports every line it sends; the NAV
// interval the link allows now (ms; usb = no radio limit).
EXPORT void fc_tlm_note(uint32_t nowMs, int bytes, int nav) {
  gRadio.air.onFrame(nowMs, static_cast<size_t>(bytes), nav != 0, gRadio.bwc.bw() == radio::BW_40);
}
EXPORT int fc_nav_interval_ms(uint32_t nowMs, int usb) {
  if (usb || !gRadio.on) return 100;
  const float ftm = gRadio.ch.run ? gRadio.ch.airtimePct : 0.0f;
  const radio::Tier t = gRadio.lq.tier();
  const tlm::Profile p = t >= radio::TIER_SLIM ? tlm::PROFILE_SLIM : tlm::PROFILE_RADIO;
  const uint16_t ms = radio::navIntervalMs(t, p, gRadio.air.pct(nowMs, true), ftm, gRadio.air.navFrameMs(), 20.0f);
  return ms ? ms : 2000;
}

EXPORT float fc_radio_at(int i) {
  switch (i) {
    case 0: return static_cast<float>(gRadio.sessions);
    case 1: return static_cast<float>(gRadio.sessionsOk);
    case 2: return gRadio.sess ? 1.0f : 0.0f;
    case 3: return static_cast<float>(gRadio.sessStart);
    case 4: return static_cast<float>(gRadio.sessEnd);
    case 5: return gRadio.bwc.bw() ? 40.0f : 20.0f;
    case 6: return static_cast<float>(gRadio.bwc.reason());
    case 7: return static_cast<float>(gRadio.bwc.switches());
    case 8: return static_cast<float>(gRadio.bwc.fallbacks());
    case 9: return static_cast<float>(gRadio.sessionsTainted);
    case 10: return gRadio.apBw ? 40.0f : 20.0f;
    case 11: return gRadio.bwc.switching() ? 1.0f : 0.0f;
    case 12: return gRadio.sessBw ? 40.0f : 20.0f;
    case 13: return gRadio.air.pct(gRadio.lastMs, false) + (gRadio.ch.run ? gRadio.ch.airtimePct : 0.0f);   // telemetry + FTM airtime, %
    default: return 0.0f;
  }
}

// A ground-station frame (or a typed console line) placed in fc_io().
EXPORT int fc_rx(uint32_t nowMs) {
  gIo[sizeof(gIo) - 1] = '\0';
  if (gIo[0] != '$') {
    command(gIo);
    return 0;
  }
  char cmd[64];
  const int kind = gLink.onLine(gIo, nowMs, cmd, sizeof(cmd));
  if (kind == tlm::GCS_COMMAND || kind == tlm::GCS_COMMAND_REPEAT) {
    if (kind == tlm::GCS_COMMAND) {
      char copy[64];
      for (int i = 0; i < 64; ++i) copy[i] = cmd[i];
      command(copy);
    }
    char ack[tlm::kMaxLine];
    if (tlm::encodeAck(ack, sizeof(ack), gLink.ackCmd(), true, kind == tlm::GCS_COMMAND ? "done" : "repeat")) push(ack);
  }
  return kind;
}

// Pops the next outgoing line (event frame, ACK or console text) into
// fc_io(); returns its length, 0 when empty.
EXPORT int fc_tx() {
  if (gTail == gHead) return 0;
  int n = 0;
  for (; gQueue[gTail][n]; ++n) gIo[n] = gQueue[gTail][n];
  gIo[n] = '\0';
  gTail = (gTail + 1) % kQ;
  return n;
}

// ---- The way a flight plan is flown, for the page's map (core/plan_path.h):
// the points and areas, then fc_way_run, then every leg in turn.
using fc::kNoFlyMax;
using fc::kPlanMax;
using fc::NoFly;
using fc::NoFlyArea;
using fc::PathLeg;
using fc::PathPoint;
using fc::PathPose;
using fc::PlanPath;
namespace {
PathPoint gWayP[kPlanMax];
PlanPath gWay;
NoFly gWayAreas;
NoFlyArea gWayA[kNoFlyMax];
PathPose gWayAt;
PathLeg gWayLeg;
int gWayN = 0;
float gWayMargin = 0.0f, gWayFence = 0.0f, gWayUp = 1.0f, gWayReach = 150.0f;
class WayGround final : public fc::PathGround {   // as FlightController::PlanGround, the dongle at 0, 0
 public:
  float room(float n, float e, float alt) const override {
    uint8_t which;
    const float d = sqrtf(n * n + e * e), far = (d - 0.8f * gWayReach) / (0.4f * gWayReach);
    float r = 9999.0f;
    if (gWayAreas.ready()) r = gWayAreas.nearest(n, e, alt, &which) - gWayMargin - 12.0f * (far < 0.0f ? 0.0f : far > 1.0f ? 1.0f : far) - 2.0f;
    if (gWayFence > 0.0f) r = fminf(r, gWayFence - 5.0f - sqrtf(d * d + (alt - gWayUp) * (alt - gWayUp)));
    return r;
  }
  uint8_t areas() const override { return gWayAreas.ready() ? gWayAreas.count() : 0; }
  bool area(uint8_t i, float alt, PathPose* a, PathPose* b) const override { return gWayAreas.ends(i, alt, &a->n, &a->e, &b->n, &b->e); }
};
WayGround gWayGround;
}  // namespace
EXPORT float fc_way_radius(float v, float wind, float bank) { return PlanPath::turnRadius(v, wind, bank); }
EXPORT void fc_way_point(int i, float n, float e, float alt, float circle, float R) {
  if (i < 0 || i >= kPlanMax) return;
  const PathPoint p = {n, e, alt, circle, R};
  gWayP[i] = p;
}
EXPORT void fc_way_area(int i, float n1, float e1, float n2, float e2, float r, float top) {
  if (i < 0 || i >= kNoFlyMax) return;
  const NoFlyArea a = {n1, e1, n2, e2, r, top};
  gWayA[i] = a;
}
EXPORT void fc_way_run(int n, int laps, float near, int areas, float margin, float fence, float up, float reach) {
  gWayReach = reach;
  gWayN = n;
  gWayMargin = margin;
  gWayFence = fence;
  gWayUp = up;
  gWayAreas.clear();
  if (areas > 0 && gWayAreas.begin(areas)) {
    for (int i = 0; i < areas; ++i) gWayAreas.set(i + 1, gWayA[i]);
    gWayAreas.commit(gWayAreas.checksum());
  }
  gWay.begin(gWayP, static_cast<uint8_t>(n), static_cast<uint8_t>(laps), near, &gWayGround);
  while (!gWay.step()) {}
  gWayAt = gWay.first();
}
// The leg to point i (from 0) in round lap, after the one before it: its length.
EXPORT float fc_way_leg(int lap, int i) {
  const int from = i ? i - 1 : gWayN - 1;
  if (gWayP[from].circle != 0.0f) gWayAt = gWay.leaving(static_cast<uint8_t>(from));
  if (!gWay.leg(gWayAt, static_cast<uint8_t>(lap), static_cast<uint8_t>(i), &gWayLeg)) return 0.0f;
  gWayAt = gWayLeg.at(gWayLeg.length(), nullptr);
  return gWayLeg.length();
}
EXPORT float fc_way_at(float s, int what) {
  const PathPose p = gWayLeg.at(s, nullptr);
  return what ? p.e : p.n;
}
EXPORT float fc_way_miss(int i) { return gWay.inside(static_cast<uint8_t>(i)) ? gWay.miss(1, static_cast<uint8_t>(i)) : 0.0f; }
EXPORT int fc_way_blocked() { return static_cast<int>(gWay.blockedLegs()); }
