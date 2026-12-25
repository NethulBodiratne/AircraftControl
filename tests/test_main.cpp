#include <stdlib.h>
#include <initializer_list>
// Unit tests for the flight core. Dependency-free: build with CMake and run
// `ctest` (or ./build/core_tests). Each CHECK prints the failing expression.
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "core/altitude_estimator.h"
#include "core/attitude_estimator.h"
#include "core/eco_speed.h"
#include "core/events.h"
#include "core/fc_math.h"
#include "core/inflight_cal.h"
#include "core/flight_controller.h"
#include "core/flight_plan.h"
#include "core/no_fly.h"
#include "core/mixer.h"
#include "core/nav_filter.h"
#include "core/cpu_governor.h"
#include "core/pi_power.h"
#include "core/range_power.h"
#include "core/pilink.h"
#include "core/range_geom.h"
#include "core/ring_fit.h"
#include "core/params.h"
#include "core/pid.h"
#include "link/radio_link.h"
#include "link/telemetry.h"

static int g_failures = 0;
static int g_checks = 0;
#define CHECK(cond)                                                   \
  do {                                                                \
    ++g_checks;                                                       \
    if (!(cond)) {                                                    \
      ++g_failures;                                                   \
      printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);        \
    }                                                                 \
  } while (0)
#define CHECK_NEAR(a, b, tol) CHECK(fabsf((a) - (b)) <= (tol))

using namespace fc;

// ---------------------------------------------------------------------------
static void testPidDampingSign() {
  printf("PID: damping opposes motion, integrator anti-windup\n");
  Pid pid;
  PidGains g = {1.0f, 0.0f, 0.5f, 1.0f, -10.0f, 10.0f};
  // Zero error, measurement moving upward -> output must be negative.
  CHECK(pid.update(g, 0.0f, +2.0f, 0.01f) < 0.0f);
  CHECK(pid.update(g, 0.0f, -2.0f, 0.01f) > 0.0f);
  // Integrator must not wind up while saturated.
  PidGains gi = {0.0f, 10.0f, 0.0f, 100.0f, -1.0f, 1.0f};
  Pid p2;
  for (int i = 0; i < 1000; ++i) p2.update(gi, 5.0f, 0.0f, 0.01f);
  CHECK(p2.integrator() <= 1.01f);
}

// ---------------------------------------------------------------------------
static void testMixerConventions() {
  printf("Mixer: standard deflection signs\n");
  Params p;
  loadDefaultParams(p);
  FcOutputs out;
  Efforts rollRight = {1.0f, 0.0f, 0.0f, 0.0f, 0.0f};
  mix(p, rollRight, true, out);
  CHECK(out.aileron_left_deg > 0.0f);   // left TE down
  CHECK(out.aileron_right_deg < 0.0f);  // right TE up
  // combined da = (right-left)/2 < 0 => roll right (standard convention)
  CHECK((out.aileron_right_deg - out.aileron_left_deg) * 0.5f < 0.0f);

  Efforts noseUp = {0.0f, 1.0f, 0.0f, 0.0f, 0.0f};
  mix(p, noseUp, true, out);
  CHECK(out.elevator_deg < 0.0f);  // TE up => nose up

  Efforts noseRight = {0.0f, 0.0f, 1.0f, 0.0f, 0.0f};
  mix(p, noseRight, true, out);
  CHECK(out.rudder_deg < 0.0f);  // TE right => nose right

  Efforts full = {0.0f, 0.0f, 0.0f, 1.0f, 0.0f};
  mix(p, full, false, out);
  CHECK(out.throttle == 0.0f);  // disarmed => no throttle
  CHECK(out.servo_us[SERVO_ESC] == 1000);
  mix(p, full, true, out);
  CHECK(out.servo_us[SERVO_ESC] == 2000);

  Efforts zero = {0, 0, 0, 0, 0.0f};
  mix(p, zero, true, out);
  CHECK(out.servo_us[SERVO_ELEV] == 1500);
}

// ---------------------------------------------------------------------------
static void staticAccel(float rollDeg, float pitchDeg, float a[3]) {
  const float r = rollDeg * kDegToRad, t = pitchDeg * kDegToRad;
  // down vector in body: (-sin t, sin r cos t, cos r cos t); f = -g * down
  a[0] = kGravity * sinf(t);
  a[1] = -kGravity * sinf(r) * cosf(t);
  a[2] = -kGravity * cosf(r) * cosf(t);
}

static void testAttitudeEstimator() {
  printf("Attitude: init + convergence, roll right / nose up positive\n");
  AttitudeEstimator est;
  float a[3];
  staticAccel(30.0f, 0.0f, a);
  est.initFromAccel(a);
  CHECK_NEAR(est.roll() * kRadToDeg, 30.0f, 0.5f);
  staticAccel(0.0f, 20.0f, a);
  est.initFromAccel(a);
  CHECK_NEAR(est.pitch() * kRadToDeg, 20.0f, 0.5f);

  // Start level, sensor actually rolled 25 deg right + pitched 10 up:
  // the filter must converge from the accelerometer alone.
  est.reset();
  est.setGains(2.0f, 0.0f);
  staticAccel(25.0f, 10.0f, a);
  const float g0[3] = {0, 0, 0};
  for (int i = 0; i < 2000; ++i) est.update(g0, a, -1.0f, 0.005f);
  CHECK_NEAR(est.roll() * kRadToDeg, 25.0f, 1.0f);
  CHECK_NEAR(est.pitch() * kRadToDeg, 10.0f, 1.0f);

  // Gyro integration: +p for 1 s at 0.5 rad/s => roll +28.6 deg.
  est.reset();
  est.setGains(0.0f, 0.0f);
  staticAccel(0, 0, a);
  const float gp[3] = {0.5f, 0, 0};
  for (int i = 0; i < 200; ++i) est.update(gp, a, -1.0f, 0.005f);
  CHECK_NEAR(est.roll() * kRadToDeg, 28.65f, 0.5f);
  // Positive r => yaw increases (nose right).
  est.reset();
  const float gr[3] = {0, 0, 0.5f};
  for (int i = 0; i < 200; ++i) est.update(gr, a, -1.0f, 0.005f);
  CHECK_NEAR(est.yaw() * kRadToDeg, 28.65f, 0.5f);

  // Rotation helper: body forward when pitched up 30 deg points "up" (NED -z)
  est.reset();
  staticAccel(0.0f, 30.0f, a);
  est.initFromAccel(a);
  Vec3 fwd = {1, 0, 0};
  Vec3 n = est.bodyToNed(fwd);
  CHECK(n.z < -0.45f);
}

// ---------------------------------------------------------------------------
static void testAltitudeEstimator() {
  printf("Altitude: follows baro, integrates acceleration\n");
  AltitudeEstimator alt;
  alt.setGroundReference(101325.0f);
  // Hold at +10 m by baro (pressure ~ 101205 Pa).
  const float p10 = 101325.0f * powf(1.0f - 10.0f / 44330.0f, 1.0f / 0.190295f);
  for (int i = 0; i < 12000; ++i) {
    alt.predict(0.0f, 0.005f);
    alt.correctBaro(p10);
  }
  CHECK_NEAR(alt.altitude(), 10.0f, 0.05f);
  CHECK_NEAR(alt.climbRate(), 0.0f, 0.05f);

  // A constant accelerometer bias must NOT become a permanent false climb
  // rate (bug found in simulation: aircraft never "landed").
  AltitudeEstimator b;
  b.setGroundReference(101325.0f);
  for (int i = 0; i < 24000; ++i) {
    b.predict(-0.2f, 0.005f);  // accel reads 0.2 m/s^2 low
    b.correctBaro(101325.0f);
  }
  CHECK_NEAR(b.climbRate(), 0.0f, 0.03f);
  CHECK_NEAR(b.accelBias(), -0.2f, 0.02f);
}

// ---------------------------------------------------------------------------
static void testParams() {
  printf("Params: defaults valid, ranges enforced, table works\n");
  Params p;
  loadDefaultParams(p);
  CHECK(validateParams(p) == 0);
  Params bad = p;
  bad.batt_crit_v = 11.0f;  // above warn
  CHECK(validateParams(bad) != 0);
#if FC_PARAM_TABLE
  CHECK(paramSet(p, "roll_kp", 2.0f));
  float v = 0;
  CHECK(paramGet(p, "roll_kp", &v) && v == 2.0f);
  CHECK(!paramSet(p, "roll_kp", 999.0f));   // out of range rejected
  CHECK(!paramSet(p, "no_such_param", 1.0f));
  CHECK(paramCount() > 50);
#endif
}

// ---------------------------------------------------------------------------
// State machine on the bench (no flight dynamics).
struct Bench {
  FlightController fc;
  FcSensorFrame s;
  FcOutputs out;
  uint32_t t;
  int events[EV_COUNT];
  Bench() : t(1000) {
    memset(&s, 0, sizeof(s));
    memset(events, 0, sizeof(events));
    fc.setEventSink(sink, this);
    fc.begin();
    fc.params().arm_countdown_s = 1.5f;  // just the ARMING warning; the wait has its own test
    staticAccel(0, 0, s.accel);
    s.imu_ok = s.imu_new = 1;
    s.baro_ok = s.baro_new = 1;
    s.baro_pressure_pa = 101325.0f;
    s.baro_temp_c = 20.0f;
    s.battery_ok = 1;
    s.battery_v = 12.4f;
    for (int i = 0; i < FC_RC_CHANNELS; ++i) s.rc_us[i] = 1500;
    s.rc_us[RC_THROTTLE] = 1000;
    s.rc_us[RC_MODE] = 1000;
  }
  static void sink(void* ctx, uint32_t, EventId id, float) {
    static_cast<Bench*>(ctx)->events[id]++;
  }
  void run(float seconds) {
    const int n = static_cast<int>(seconds * 200.0f);
    for (int i = 0; i < n; ++i) {
      t += 5000;
      fc.update(s, t, out);
    }
  }
};

// What the camera has learned of the runway: taken only while armed and only
// when it can be the runway the plane stands on.
static void testSeenRunway() {
  Bench b;
  b.run(3.0f);
  const pilink::Runway good = {0.02f, 0.3f, 3.0f, 20.0f}, askew = {0.6f, 0.0f, 3.0f, 20.0f}, aside = {0.0f, 9.0f, 3.0f, 20.0f}, none = {0, 0, 0, 0};
  b.fc.pushRunway(good);
  CHECK(b.fc.seenRunway().width_m == 0.0f);  // not armed
  b.s.mission_select = FC_MISSION_CIRCUIT;
  b.s.arm_request = 1;
  b.run(4.0f);
  CHECK(b.out.armed == 1);
  b.fc.pushRunway(askew);
  b.fc.pushRunway(aside);
  CHECK(b.fc.seenRunway().width_m == 0.0f && b.events[EV_RWY_SEEN] == 0);
  b.fc.pushRunway(none);
  b.fc.pushRunway(none);
  CHECK(b.events[EV_RWY_PLAIN] == 1);
  b.fc.pushRunway(good);
  b.fc.pushRunway(good);
  CHECK(b.fc.seenRunway().length_m == 20.0f && b.events[EV_RWY_SEEN] == 1);
}

// Safety behaviour added after the December 2026 design review.
static void testSafetyReview() {
  printf("Safety: air restart, battery sag, abort at any speed, range cross-check\n");

  // Restart in the air: armed and airborne at once, gliding, motor off.
  {
    Bench a;
    FlightController::AirState st;
    st.gyroBias[0] = st.gyroBias[1] = st.gyroBias[2] = 0.0f;
    st.groundPressurePa = 101325.0f + 60.0f;  // ground was ~5 m lower
    st.headingRef = 0.0f;
    a.fc.airRestart(st);
    bool motorEverOn = false;
    for (int i = 0; i < 200; ++i) {
      a.t += 5000;
      a.fc.update(a.s, a.t, a.out);
      if (a.out.throttle != 0.0f) motorEverOn = true;
    }
    CHECK(a.events[EV_AIR_RESTART] == 1);
    CHECK(a.out.armed == 1);
    CHECK(a.fc.status().airborne == 1);
    CHECK(a.fc.status().phase == FC_PHASE_EMERGENCY_LAND || a.fc.status().phase == FC_PHASE_FLARE);
    CHECK(!motorEverOn);
    CHECK(a.out.servo_us[SERVO_ESC] == 1000);
  }

  // Battery sag: 9.6 V at 14 A is a healthy pack under load (9.6 + 14 x
  // 0.05 = 10.3 V at rest), not a critical one - unless compensation is off.
  for (int comp = 1; comp >= 0; --comp) {
    Bench b;
    if (!comp) b.fc.params().batt_r_ohm = 0.0f;
    b.run(3.0f);
    b.s.current_ok = 1;
    b.s.battery_a = 14.0f;
    b.s.battery_v = 9.6f;
    b.run(10.0f);
    CHECK(b.events[EV_BATT_CRIT] == (comp ? 0 : 1));
  }

  // Take-off: the motor dies ABOVE V1 -> abort and brake anyway.
  {
    Bench c;
    c.run(3.0f);
    c.s.mission_select = FC_MISSION_CIRCUIT;
    c.s.current_ok = 1;
    c.s.battery_a = 10.0f;
    c.s.arm_request = 1;
    for (int i = 0; i < 800 && c.fc.status().phase != FC_PHASE_TAKEOFF_ROLL; ++i) c.run(0.005f);
    CHECK(c.fc.status().phase == FC_PHASE_TAKEOFF_ROLL);
    c.s.accel[0] = 6.0f;  // accelerating along the runway
    for (int i = 0; i < 800 && c.events[EV_V1] == 0; ++i) c.run(0.005f);
    CHECK(c.events[EV_V1] == 1);
    c.run(0.7f);          // full power reached, still pulling
    CHECK(c.fc.status().phase == FC_PHASE_TAKEOFF_ROLL);
    c.s.battery_a = 0.0f; // motor dead (the current reading is filtered)
    c.run(0.5f);
    CHECK(c.events[EV_TO_NO_CURRENT] == 1);
    CHECK(c.fc.status().phase == FC_PHASE_ROLLOUT);
    CHECK(c.out.throttle <= 0.0f);
  }

  // Rangefinder 5 m below the barometer (frozen / looking at a bush):
  // ignored, the flight core falls back on the barometer.
  {
    Bench d;
    d.run(3.0f);
    d.s.mission_select = FC_MISSION_CIRCUIT;
    d.s.arm_request = 1;
    for (int i = 0; i < 800 && d.fc.status().phase != FC_PHASE_TAKEOFF_ROLL; ++i) d.run(0.005f);
    d.s.range_ok = d.s.range_new = d.s.range_in_limits = 1;
    d.s.range_m = 0.10f;
    d.s.baro_pressure_pa = 101325.0f - 60.0f;  // ~5 m up
    d.run(0.4f);
    CHECK(d.events[EV_RANGE_DISAGREE] == 1);
  }
}

// Waiting until everything is ready, the countdown, and what calls it off.
static void testReadiness() {
  printf("Readiness: wait for the Pi, rangefinder, link; countdown; cancel; override\n");
  pilink::Health piOk;
  memset(&piOk, 0, sizeof(piOk));
  piOk.mode = pilink::HEALTH_MODE_READY;
  const ReadyInputs all = {1, 1, 3, 2};
  auto start = [](Bench& b, const ReadyInputs& in) {
    b.fc.params().arm_countdown_s = 5.0f;
    b.fc.params().vio_enable = 1.0f;
    b.s.mission_select = FC_MISSION_CIRCUIT;
    b.s.range_ok = b.s.range_new = b.s.range_in_limits = 1;
    b.s.range_m = b.fc.params().range_mount_m;
    b.fc.setReadyInputs(in);
    b.run(3.0f);
    b.s.arm_request = 1;
    b.run(1.2f);
  };
  auto runPi = [&](Bench& b, float sec) {  // HEALTH at 5 Hz
    for (float t = 0; t < sec; t += 0.2f) { b.fc.pushPiHealth(piOk); b.run(0.2f); }
  };
  {  // the Pi boots late: waits with the motor off, camera asked for, then 5 s
    Bench b;
    start(b, all);
    CHECK(b.fc.status().phase == FC_PHASE_WAIT_READY && b.out.armed == 0);
    CHECK(b.fc.ready().stage == READY_WAITING && b.fc.ready().unmet == READY_PI);
    pilink::State st;
    b.fc.piState(&st);
    CHECK(st.vio_req == pilink::VIO_RUN && st.armed == 0);
    b.run(20.0f);
    CHECK(b.fc.status().phase == FC_PHASE_WAIT_READY && b.out.servo_us[SERVO_ESC] == 1000);
    runPi(b, 3.0f);
    CHECK(b.fc.ready().stage == READY_COUNTDOWN && b.out.armed == 0);
    CHECK_NEAR(b.fc.ready().left_s, 2.0f, 0.25f);
    runPi(b, 1.0f);
    CHECK(b.fc.status().phase == FC_PHASE_ARMING && b.out.throttle == 0.0f);
    runPi(b, 1.4f);
    CHECK(b.fc.status().phase == FC_PHASE_TAKEOFF_ROLL);
    CHECK(b.events[EV_READY_COUNTDOWN] == 1);
  }
  {  // the Pi stops being ready in the countdown: back to waiting, full countdown again
    Bench b;
    start(b, all);
    runPi(b, 2.0f);
    piOk.mode = pilink::HEALTH_MODE_FAULT;
    runPi(b, 1.0f);
    CHECK(b.fc.ready().stage == READY_WAITING && b.out.armed == 0);
    piOk.mode = pilink::HEALTH_MODE_READY;
    runPi(b, 1.0f);
    CHECK(b.fc.ready().stage == READY_COUNTDOWN && b.fc.ready().left_s > 3.5f);
  }
  {  // never ready: gives up after ready_wait_s, names it, and a new request starts over
    Bench b;
    start(b, all);
    b.run(60.0f);
    CHECK(b.fc.status().phase == FC_PHASE_DISARMED && b.events[EV_READY_TIMEOUT] == 1);
    CHECK(b.events[EV_NR_PI] == 1 && b.events[EV_NR_RANGE] == 0 && b.events[EV_NR_LINK] == 0);
    CHECK(b.fc.armRequestSpent() && b.out.armed == 0);
    b.run(5.0f);
    CHECK(b.fc.status().phase == FC_PHASE_DISARMED);
    b.s.arm_request = 0; b.run(0.1f);
    b.s.arm_request = 1; b.run(1.2f);
    CHECK(b.fc.status().phase == FC_PHASE_WAIT_READY);
  }
  {  // each other item blocks; the flight log only warns
    Bench r;
    start(r, all);
    r.s.range_ok = 0;
    runPi(r, 3.0f);
    CHECK(r.fc.ready().unmet == READY_RANGE && r.fc.ready().stage == READY_WAITING);
    Bench l;
    start(l, ReadyInputs{1, 1, 2, 2});
    runPi(l, 3.0f);
    CHECK(l.fc.ready().unmet == READY_LINK && l.out.armed == 0);
    Bench g;
    g.fc.params().gear_type = 2.0f;
    start(g, all);
    runPi(g, 0.4f);
    CHECK(g.fc.ready().unmet == 0);  // down and locked (timed)
    Bench w;
    start(w, ReadyInputs{1, 1, 3, 1});
    runPi(w, 1.0f);
    CHECK(w.fc.ready().stage == READY_COUNTDOWN && w.events[EV_LOG_WARN] == 1);
  }
  {  // called off: released, link lost, plane moved - waiting, counting down and arming
    for (int stage = 0; stage < 3; ++stage)
      for (int why = 1; why <= 3; ++why) {
        Bench b;
        start(b, all);
        if (stage) runPi(b, stage == 1 ? 1.0f : 4.0f);
        CHECK(b.fc.status().phase == (stage == 2 ? FC_PHASE_ARMING : FC_PHASE_WAIT_READY));
        if (why == 1) b.s.arm_request = 0;
        if (why == 2) b.fc.setReadyInputs(ReadyInputs{1, 1, 1, 2});
        if (why == 3) b.s.gyro[0] = 0.6f;
        runPi(b, 0.4f);
        CHECK(b.fc.status().phase == FC_PHASE_DISARMED && b.out.armed == 0);
        CHECK(b.out.servo_us[SERVO_ESC] == 1000);
        b.s.gyro[0] = 0.0f;
        b.fc.setReadyInputs(all);
        runPi(b, 10.0f);  // and it does not start by itself afterwards
        CHECK(b.fc.status().phase == FC_PHASE_DISARMED);
      }
  }
  {  // override: skips the added items, still counts down, never the old checks
    Bench b;
    CHECK(!b.fc.requestArmOverride());  // only while waiting
    start(b, all);
    CHECK(b.fc.requestArmOverride());
    b.run(1.0f);
    CHECK(b.fc.ready().stage == READY_COUNTDOWN && b.out.armed == 0);
    b.run(4.2f);
    CHECK(b.fc.status().phase == FC_PHASE_TAKEOFF_ROLL);
    Bench v;  // battery goes flat while overridden: refused
    start(v, all);
    v.fc.requestArmOverride();
    v.s.battery_ok = 0;
    v.run(6.0f);
    CHECK(v.out.armed == 0 && v.events[EV_ARM_REFUSED] == 1);
    Bench q;  // vio_enable 2 is the owner's own rule: not skipped either
    q.fc.params().vio_enable = 2.0f;
    start(q, all);
    q.fc.params().vio_enable = 2.0f;
    q.fc.requestArmOverride();
    q.run(6.0f);
    CHECK(q.out.armed == 0 && q.events[EV_VIO_NOT_READY] == 1);
    Bench n;  // a link already lost when overriding does not cancel it
    start(n, ReadyInputs{1, 1, 1, 2});
    n.fc.requestArmOverride();
    n.run(5.2f);
    CHECK(n.fc.status().phase == FC_PHASE_TAKEOFF_ROLL);
  }
  {  // a failed baseline check refuses at once, no waiting
    Bench b;
    b.s.battery_v = 9.0f;
    start(b, all);
    CHECK(b.events[EV_ARM_REFUSED] == 1 && b.fc.status().phase == FC_PHASE_DISARMED);
  }
}

// When the Pi has power (pi_power.h).
static void testPiPower() {
  printf("Pi power: idle off with a clean shutdown, wake hold, restart\n");
  const uint32_t never = 0xFFFFFFFFu;
  PiPower p;
  uint32_t t = 1000;
  p.begin(t);
  auto run = [&](float s, bool active, bool armed, uint32_t age, bool ack) {
    for (int i = 0; i < static_cast<int>(s * 25.0f); ++i) { t += 40; p.update(t, active, armed, 120.0f, age, ack); }
  };
  run(119.0f, false, false, 500, false);
  CHECK(p.state() == PiPower::ON);
  run(3.0f, false, false, 500, false);
  CHECK(p.state() == PiPower::STOPPING && p.powered());  // asked first, still powered
  run(0.5f, false, false, 100, true);   // answers
  run(5.0f, false, false, 5000, true);  // silent, but not long enough to have halted
  CHECK(p.powered());
  run(0.1f, false, false, 8000, true);
  CHECK(p.state() == PiPower::OFF);
  run(300.0f, false, false, never, true);
  CHECK(p.state() == PiPower::OFF);
  // A mission is chosen: on at once, and held well past the 120 s.
  p.wake(t, 600.0f);
  run(0.1f, false, false, never, false);
  CHECK(p.state() == PiPower::ON);
  run(590.0f, false, false, 500, false);
  CHECK(p.state() == PiPower::ON && p.holdLeftS(t) < 12);
  run(12.0f, false, false, 500, false);
  CHECK(p.state() == PiPower::STOPPING);
  // Woken again during the shutdown: finishes it, then powers up.
  p.wake(t, 600.0f);
  run(7.0f, false, false, 500, false);
  CHECK(p.state() == PiPower::STOPPING);
  run(1.2f, false, false, 500, false);  // never answered: cut after 10 s
  CHECK(p.state() == PiPower::OFF);
  run(1.2f, false, false, never, false);
  CHECK(p.state() == PiPower::ON);
  // A flight ends the hold; the 120 s count from its end.
  run(200.0f, true, true, 500, false);
  CHECK(p.state() == PiPower::ON && p.holdLeftS(t) == 0);
  run(119.0f, false, false, 500, false);
  CHECK(p.state() == PiPower::ON);
  // "pi off": at once, but never while something runs.
  p.requestOff();
  run(0.1f, true, false, 500, false);
  CHECK(p.state() == PiPower::ON);
  p.requestOff();
  run(0.1f, false, false, 500, false);
  CHECK(p.state() == PiPower::STOPPING);
  // Answers but never stops talking: cut after 30 s at the latest.
  run(29.0f, false, false, 100, true);
  CHECK(p.powered());
  run(1.2f, false, false, 100, true);
  CHECK(!p.powered());
  // Arming with the Pi off powers it.
  run(2.0f, false, false, never, false);
  CHECK(!p.powered());
  run(0.1f, true, false, never, false);
  CHECK(p.powered());
}

static void testRangePower() {
  printf("Rangefinder power: off above 6 m in climb, cruise, search, orbit\n");
  for (int ph = 0; ph < FC_PHASE_COUNT; ++ph) {
    const bool high = ph == FC_PHASE_CLIMB || ph == FC_PHASE_CRUISE || ph == FC_PHASE_ORBIT || ph == FC_PHASE_TUNE ||
                      ph == FC_PHASE_LINK_RECOVER || ph == FC_PHASE_SEARCH || ph == FC_PHASE_PLAN;
    CHECK(rangePauseWanted(false, true, ph, 8.0f) == high);
    CHECK(rangePauseWanted(true, true, ph, 8.0f) == high);  // the approach wakes it at any height
    CHECK(!rangePauseWanted(false, false, ph, 8.0f));
  }
  CHECK(!rangePauseWanted(false, true, FC_PHASE_CRUISE, 5.5f) && rangePauseWanted(true, true, FC_PHASE_CRUISE, 5.5f));
  CHECK(!rangePauseWanted(true, true, FC_PHASE_CRUISE, 4.9f));
}

static void testCpuGovernor() {
  printf("CPU clock: 240 MHz only for real load, and back\n");
  CpuGovernor g;
  uint32_t t = 0;
  int changes = 0;
  auto run = [&](float s, uint32_t busy) { for (int i = 0; i < static_cast<int>(s * 200); ++i) { t += 5; changes += g.update(t, busy, 5000); } };
  run(5.0f, 600);
  run(0.005f, 9000);  // one or two late cycles: nothing
  run(0.005f, 9000);
  run(5.0f, 600);
  CHECK(!g.boost() && changes == 0);
  for (int i = 0; i < 5; ++i) { run(0.005f, 9000); run(1.2f, 600); }  // rare ones: nothing
  CHECK(!g.boost());
  for (int i = 0; i < 3; ++i) run(0.005f, 9000);  // three within a second: up
  CHECK(g.boost() && changes == 1);
  run(9.0f, 400);
  CHECK(g.boost());
  run(3.0f, 400);
  CHECK(!g.boost() && changes == 2);  // down once calm for 10 s
  run(6.0f, 3500);  // 70 % load: up, and it stays up (47 % at 240 is 70 % at 160)
  CHECK(g.boost());
  run(60.0f, 2333);
  CHECK(g.boost() && changes == 3);
}

static void testBenchStateMachine() {
  printf("State machine: calibration, arming rules, motor safety\n");
  Bench b;
  b.run(3.0f);
  CHECK(b.fc.status().calibrated == 1);
  CHECK(b.fc.status().phase == FC_PHASE_DISARMED);
  CHECK(b.out.servo_us[SERVO_ESC] == 1000);

  // Mission NONE must refuse to arm.
  b.s.mission_select = FC_MISSION_NONE;
  b.s.arm_request = 1;
  b.run(1.5f);
  CHECK(b.events[EV_ARM_REFUSED] == 1);
  CHECK(b.out.armed == 0);
  b.s.arm_request = 0;
  b.run(0.2f);

  // Flat battery must refuse to arm.
  b.s.mission_select = FC_MISSION_CIRCUIT;
  b.s.battery_v = 9.0f;
  b.run(5.0f);
  b.s.arm_request = 1;
  b.run(1.5f);
  CHECK(b.events[EV_ARM_REFUSED] == 2);
  b.s.arm_request = 0;
  b.s.battery_v = 12.4f;
  b.run(8.0f);  // let filtered voltage and fault recover? (latched warning)

  // A held arm switch after a refusal must be released first.
  Bench c;
  c.run(3.0f);
  c.s.mission_select = FC_MISSION_CIRCUIT;
  c.s.arm_request = 1;
  c.run(1.2f);
  CHECK(c.out.armed == 1);
  CHECK(c.fc.status().phase == FC_PHASE_ARMING);
  CHECK(c.out.throttle == 0.0f);  // motor idle during the warning period
  c.run(2.0f);
  CHECK(c.fc.status().phase == FC_PHASE_TAKEOFF_ROLL);
  CHECK(c.out.throttle > 0.0f);
  // Releasing the arm switch on the ground disarms immediately.
  c.s.arm_request = 0;
  c.run(0.02f);
  CHECK(c.out.armed == 0);
  CHECK(c.out.servo_us[SERVO_ESC] == 1000);

  // The take-off roll must abort if the aircraft never leaves the ground.
  Bench d;
  d.run(3.0f);
  d.s.mission_select = FC_MISSION_CIRCUIT;
  d.s.arm_request = 1;
  d.run(16.0f);
  // (a bench that does not accelerate fails the acceleration check first)
  CHECK(d.events[EV_TAKEOFF_ABORT] + d.events[EV_TO_WEAK_ACCEL] == 1);
  CHECK(d.out.throttle == 0.0f);

  // Moving during calibration restarts it.
  Bench e;
  e.s.gyro[0] = 0.5f;
  e.run(3.0f);
  CHECK(e.fc.status().calibrated == 0);
  e.s.gyro[0] = 0.0f;
  e.run(3.0f);
  CHECK(e.fc.status().calibrated == 1);

  // Lost IMU on the ground while armed => disarm.
  Bench f;
  f.run(3.0f);
  f.s.mission_select = FC_MISSION_TAXI;
  f.s.arm_request = 1;
  f.run(2.0f);
  CHECK(f.out.armed == 1);
  f.s.imu_new = 0;
  f.run(0.5f);
  CHECK(f.out.armed == 0);

  // Taxi mission ends disarmed after the taxi time.
  Bench g;
  g.run(3.0f);
  g.s.mission_select = FC_MISSION_TAXI;
  g.s.arm_request = 1;
  g.run(20.0f);
  CHECK(g.events[EV_MISSION_DONE] == 1);
  CHECK(g.out.armed == 0);
  // ...and does not re-arm while the switch is still on.
  g.run(3.0f);
  CHECK(g.out.armed == 0);

  // Phase events are reported once per change (no log flooding).
  CHECK(g.events[EV_PHASE] < 12);
}

// ---------------------------------------------------------------------------
static void testEventText() {
  printf("Events: text table\n");
  char buf[64];
  eventText(EV_ARMED, buf, sizeof(buf));
  CHECK(strncmp(buf, "ARMED", 5) == 0);
  CHECK(strcmp(phaseName(FC_PHASE_FLARE), "FLARE") == 0);
}

// ---------------------------------------------------------------------------
static void testTelemetryFrames() {
  printf("Telemetry: frame format, checksum, number formatting\n");
  char buf[tlm::kMaxLine];
  tlm::FrameWriter w(buf, sizeof(buf));
  w.begin("TST");
  w.addInt(-42);
  w.addFloat(-0.04f, 1);   // rounds to zero: no "-0.0"
  w.addFloat(3.14159f, 2);
  w.addFloat(-12.5f, 1);
  w.addFloat(NAN, 1);
  w.addHex(0x1A3);
  w.addStr("a,b*c");
  const size_t n = w.finish();
  CHECK(n > 0);
  CHECK(strncmp(buf, "$TST,-42,0.0,3.14,-12.5,nan,1A3,a;b;c*", 38) == 0);
  // Checksum covers everything between '$' and '*'.
  const char* star = strchr(buf, '*');
  CHECK(star != nullptr);
  char hex[3];
  snprintf(hex, sizeof(hex), "%02X", tlm::checksum(buf + 1, star - buf - 1));
  CHECK(star[1] == hex[0] && star[2] == hex[1]);
  CHECK(buf[n - 2] == '\r' && buf[n - 1] == '\n');

  // A frame that cannot fit is refused rather than truncated.
  char tiny[16];
  tlm::FrameWriter t(tiny, sizeof(tiny));
  t.begin("LONG");
  t.addStr("this text is far too long");
  CHECK(t.finish() == 0);
}

static void testTelemetryCommands() {
  printf("Telemetry: ground-station commands\n");
  tlm::GcsMessage m;
  // Build frames with the writer so the checksums are right.
  char buf[tlm::kMaxLine];
  tlm::FrameWriter w(buf, sizeof(buf));
  w.begin("HB"); w.addUInt(17); w.finish();
  CHECK(tlm::parseGcsLine(buf, m) && m.kind == tlm::GCS_HEARTBEAT && m.seq == 17);

  w.begin("MAN"); w.addUInt(1); w.addInt(500); w.addInt(-1000); w.addInt(0);
  w.addUInt(250); w.finish();
  CHECK(tlm::parseGcsLine(buf, m) && m.kind == tlm::GCS_MANUAL);
  CHECK(m.manual_enable == 1);
  CHECK_NEAR(m.roll, 0.5f, 1e-4f);
  CHECK_NEAR(m.pitch, -1.0f, 1e-4f);
  CHECK_NEAR(m.throttle, 0.25f, 1e-4f);
  uint16_t rc[FC_RC_CHANNELS];
  tlm::manualToRc(m, rc);
  CHECK(rc[RC_ROLL] == 1750 && rc[RC_PITCH] == 1000 && rc[RC_THROTTLE] == 1250);
  CHECK(rc[RC_YAW] == 1500 && rc[RC_MODE] == 2000);
  // Round trip through the flight core's own RC conversion.
  CHECK_NEAR(rcToEffort(rc[RC_ROLL]), 0.5f, 1e-3f);
  CHECK_NEAR(rcToThrottle(rc[RC_THROTTLE]), 0.25f, 1e-3f);

  w.begin("CMD"); w.addStr("mission 3"); w.finish();
  CHECK(tlm::parseGcsLine(buf, m) && m.kind == tlm::GCS_COMMAND);
  CHECK(strcmp(m.command, "mission 3") == 0);

  // Corrupted byte -> checksum mismatch -> rejected.
  w.begin("MAN"); w.addUInt(1); w.addInt(0); w.addInt(0); w.addInt(0);
  w.addUInt(900); w.finish();
  char bad[tlm::kMaxLine];
  strcpy(bad, buf);
  bad[12] = (bad[12] == '0') ? '1' : '0';
  CHECK(!tlm::parseGcsLine(bad, m));
  // Out-of-range throttle is rejected even with a valid checksum.
  w.begin("MAN"); w.addUInt(1); w.addInt(0); w.addInt(0); w.addInt(0);
  w.addUInt(1500); w.finish();
  CHECK(!tlm::parseGcsLine(buf, m));
  // Wrong field count.
  w.begin("MAN"); w.addUInt(1); w.addInt(0); w.finish();
  CHECK(!tlm::parseGcsLine(buf, m));

  // Line assembler: splits on newline, drops over-long lines.
  tlm::LineAssembler la;
  const char* stream = "hello\r\n$HB,1*";
  int lines = 0;
  for (const char* p = stream; *p; ++p) lines += la.feed(*p) ? 1 : 0;
  CHECK(lines == 1);
  for (int i = 0; i < 300; ++i) la.feed('x');
  CHECK(!la.feed('\n'));
  CHECK(la.feed('o') == false && la.feed('k') == false && la.feed('\n'));
  CHECK(strcmp(la.line(), "ok") == 0);
}

static void testTelemetryScheduler() {
  printf("Telemetry: scheduler keeps every message's rate\n");
  tlm::Scheduler s;
  s.setProfile(tlm::PROFILE_RADIO);
  int count[tlm::MSG_COUNT] = {0};
  // 10 s at 200 Hz, at most one frame per cycle.
  for (uint32_t ms = 0; ms < 10000; ms += 5) {
    const int id = s.due(ms);
    if (id >= 0) {
      ++count[id];
      s.sent(id, ms);
    }
  }
  for (int i = 0; i < tlm::MSG_COUNT; ++i) {
    const int expected = 10000 / s.intervalMs(i);
    CHECK(count[i] >= expected - 2 && count[i] <= expected + 2);
  }
}

static void testTelemetryEncoders() {
  printf("Telemetry: every encoder fits in one frame\n");
  FcStatus st;
  memset(&st, 0, sizeof(st));
  st.time_ms = 4294967295u;
  st.roll_deg = -179.9f; st.pitch_deg = 89.9f; st.yaw_deg = -359.9f;
  st.altitude_m = -1234.56f; st.airspeed_mps = -1.0f; st.battery_v = 12.6f;
  st.faults = 0xFFFFFFFFu; st.phase = FC_PHASE_EMERGENCY_LAND;
  FcSensorFrame f;
  memset(&f, 0, sizeof(f));
  for (int i = 0; i < 3; ++i) { f.gyro[i] = -34.9f; f.accel[i] = -156.9f; }
  f.baro_pressure_pa = 101325.0f; f.diff_pressure_pa = -9999.9f;
  for (int i = 0; i < FC_RC_CHANNELS; ++i) f.rc_us[i] = 2000;
  FcOutputs o;
  memset(&o, 0, sizeof(o));
  o.throttle = 1.0f; o.aileron_left_deg = -25.0f;
  for (int i = 0; i < 5; ++i) o.servo_us[i] = 2000;
  tlm::LinkInfo li = {10.5f, 9.9f, 1, 100.0f, 0};
  char buf[tlm::kMaxLine];
  CHECK(tlm::encodeAtt(buf, sizeof(buf), st, f) > 0);
  CHECK(tlm::encodeImu(buf, sizeof(buf), st, f) > 0);
  CHECK(tlm::encodeAlt(buf, sizeof(buf), st, f) > 0);
  CHECK(tlm::encodeSen(buf, sizeof(buf), st, f) > 0);
  CHECK(tlm::encodeOut(buf, sizeof(buf), st, o) > 0);
  CHECK(tlm::encodeSys(buf, sizeof(buf), st, o, f, li) > 0);
  CHECK(tlm::encodeRc(buf, sizeof(buf), st, f) > 0);
  CHECK(tlm::encodeEvt(buf, sizeof(buf), st.time_ms, 2,
                       "a reasonably long event text for testing") > 0);
  CHECK(tlm::encodeAck(buf, sizeof(buf), "set roll_kp 1.5", true, "ok") > 0);
}

// ---------------------------------------------------------------------------
static void testInflightCal() {
  printf("In-flight calibration: trims and effectiveness from a simple model\n");
  Params p;
  loadDefaultParams(p);
  InflightCal cal;
  cal.reset(CAL_TRIM | CAL_ROLL_GAIN, p);
  Pid rollPid, pitchPid;
  rollPid.setIntegrator(0.08f);
  // First-order roll-rate model: p' = (K * effort - p) / tau, with a built-in
  // rolling moment that needs 0.08 effort to cancel. K is twice the reference.
  const float K = 2.0f * p.ref_roll_eff, tau = 0.08f, dt = 0.005f;
  float rate = 0.0f, roll = 0.0f;
  for (int i = 0; i < 200 * 120 && !cal.allDone(); ++i) {
    Efforts e = {0.08f - 2.0f * roll - 0.2f * rate + p.trim_roll * 0.0f, 0.0f, 0.0f, 0.5f, 0.0f};
    CalInput in = {true, 20.0f, roll, 0.03f, rate, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, false, false, -1.0f, 0.0f, false, dt, false, false, 0.0f, 0.0f};
    cal.update(in, p, e, rollPid, pitchPid);
    rate += (K * (e.roll - 0.08f + p.trim_roll * 0.0f) - rate) / tau * dt;
    roll += rate * dt;
  }
  CHECK(cal.allDone());
  CHECK_NEAR(p.trim_roll, 0.08f, 0.02f);
  CHECK_NEAR(rollPid.integrator(), 0.0f, 0.02f);  // bumpless hand-over
  // Effectiveness measured within 25 % -> gains halved (ratio ~0.5).
  CHECK(cal.status().roll_eff > 0.75f * K && cal.status().roll_eff < 1.25f * K);
  CHECK(cal.status().roll_ratio > 0.4f && cal.status().roll_ratio < 0.65f);
  // Not straight -> nothing learned.
  InflightCal c2;
  Params p2;
  loadDefaultParams(p2);
  c2.reset(CAL_TRIM, p2);
  for (int i = 0; i < 4000; ++i) {
    Efforts e = {0.2f, 0.0f, 0.0f, 0.5f, 0.0f};
    CalInput in = {false, 20.0f, 0, 0, 0, 0, 0, 0, 0, 0, false, false, -1.0f, 0.0f, false, dt, false, false, 0.0f, 0.0f};
    c2.update(in, p2, e, rollPid, pitchPid);
  }
  CHECK(!c2.allDone() && p2.trim_roll == 0.0f);
}

// A plane in steady, level flight as the tuner sees it: the speed follows the
// throttle, the nose angle follows the lift, the power follows its own curve.
struct EcoPlane {
  float v = 14.0f, thr = 0.5f, roll = 0.0f;
  float a0 = -3.2f * 0.0174533f, slope = 0.21f;
  float navErr = 0.0f, angErr = 0.0f;
  bool vio = true, pitot = false;
  uint32_t ms = 1000;
  float power(float n) const { return 6.0f + 0.016f * v * v * v + 45.0f * n * n / v; }
};

static EcoInputs ecoStep(EcoSpeed& e, EcoPlane& p, bool active) {
  EcoInputs in;
  memset(&in, 0, sizeof(in));
  const float dt = 0.02f, n = 1.0f / cosf(p.roll);
  p.ms += 20;
  in.nowMs = p.ms;
  in.dt = dt;
  in.airborne = true;
  in.active = active;
  in.pitotOk = p.pitot;
  in.pitot = p.v;
  in.navOk = true;
  in.navVio = p.vio;
  in.navVa = p.v + p.navErr;
  in.navSd = 0.5f;
  in.mass = 1.1f; in.wingArea = 0.29f; in.wingSpan = 1.5f; in.rho = 1.225f;
  const float cl = 2.0f * in.mass * kGravity * n / (in.rho * in.wingArea * p.v * p.v);
  in.pitch = (p.a0 + p.slope * cl + p.angErr) * cosf(p.roll);
  in.roll = in.rollSp = p.roll;
  in.nz = n;
  in.power = p.power(n);
  in.thrust0 = 9.2f; in.propSpeed = 50.0f; in.thrRef = 0.85f; in.cd0 = 0.045f;
  in.vs = 7.45f; in.margin = 1.3f; in.thrMax = 0.85f;
  e.step(in);
  // Speed settles within a few seconds where the throttle holds it.
  if (active && e.ok()) p.thr += (e.throttle() - p.thr) * 0.05f;
  const float vEq = 4.0f + 20.0f * p.thr;
  p.v += (vEq - p.v) * dt / 3.0f;
  return in;
}

static void testEcoSpeed() {
  printf("Best range speed: learning, floor, bank, protection\n");
  // The extra throttle in a turn: none level, 0.05 at 30 deg, never less in a
  // steeper bank, never more than 0.08, the same left and right.
  CHECK_NEAR(EcoSpeed::bankThrottle(0.0f), 0.0f, 1e-6f);
  CHECK_NEAR(EcoSpeed::bankThrottle(30.0f * kDegToRad), 0.05f, 0.001f);
  CHECK_NEAR(EcoSpeed::bankThrottle(-30.0f * kDegToRad), 0.05f, 0.001f);
  float last = 0.0f;
  for (int d = 0; d <= 80; d += 5) {
    const float b = EcoSpeed::bankThrottle(d * kDegToRad);
    CHECK(b >= last && b <= 0.0801f);
    last = b;
  }

  // A first flight: not trusted at once, then flies its own speed; learns the
  // angle and the power curve; never aims below the floor.
  EcoSpeed e;
  EcoPlane p;
  int firstOk = -1;
  float least = 99.0f;
  bool below = false;
  for (int i = 0; i < 50 * 240; ++i) {
    p.roll = (i / 1500) % 2 ? 0.45f : 0.0f;
    ecoStep(e, p, true);
    if (e.ok() && firstOk < 0) firstOk = i;
    if (e.ok() && e.target() < e.floorSpeed() - 0.01f) below = true;
    if (i > 50 * 60) least = fminf(least, p.v / (7.45f / sqrtf(cosf(p.roll))));
  }
  printf("  trusted after %.0f s, speed %.1f (true %.1f), floor %.1f, best %.1f, a0 %.1f, least %.2f x stall\n",
         firstOk / 50.0, static_cast<double>(e.speed()), static_cast<double>(p.v), static_cast<double>(e.floorSpeed()),
         static_cast<double>(e.best()), static_cast<double>(e.learned().a0 * kRadToDeg), static_cast<double>(least));
  CHECK(firstOk > 50 * 8 && firstOk < 50 * 60);
  CHECK(fabsf(e.speed() - p.v) < 0.6f);
  CHECK(least > 1.22f && !below);
  CHECK(e.learned().aKnown && e.learned().pKnown && e.changed());
  CHECK(fabsf(e.learned().a0 - p.a0) < 1.0f * kDegToRad);
  for (float v = 9.5f; v < 13.0f; v += 0.5f) {   // the curve, where it flew
    EcoPlane q;
    q.v = v;
    CHECK(fabsf(e.powerAt(v, 1.0f) - q.power(1.0f)) < 0.12f * q.power(1.0f));
  }

  // A steeper bank raises the floor at once.
  p.roll = 0.0f;
  for (int i = 0; i < 1000; ++i) ecoStep(e, p, true);
  const float level = e.floorSpeed();
  p.roll = 0.7f;
  ecoStep(e, p, true);
  CHECK(e.floorSpeed() > level * 1.12f);
  p.roll = 0.0f;

  // Too slow (a gust from behind): climb power at once; over when fast again.
  for (int i = 0; i < 500; ++i) ecoStep(e, p, true);
  CHECK(!e.low());
  int lowAt = -1;
  for (int i = 0; i < 150; ++i) {
    p.v = 7.6f;
    ecoStep(e, p, true);
    if (e.low() && lowAt < 0) lowAt = i;
  }
  CHECK(lowAt >= 0 && lowAt < 125);
  CHECK_NEAR(e.throttle(), 0.85f, 0.001f);
  for (int i = 0; i < 300; ++i) { p.v = 13.0f; ecoStep(e, p, true); }
  CHECK(!e.low());

  // Camera gone and no pitot: not trusted after about 5 s; back with it.
  p.vio = false;
  for (int i = 0; i < 50 * 4; ++i) ecoStep(e, p, true);
  CHECK(e.ok());
  for (int i = 0; i < 50 * 6; ++i) ecoStep(e, p, true);
  CHECK(!e.ok());
  p.vio = true;
  for (int i = 0; i < 50 * 10; ++i) ecoStep(e, p, true);
  CHECK(e.ok());

  // The next flight starts from what this one learned; nonsense is not taken.
  EcoSpeed f;
  f.load(e.learned());
  EcoPlane p2;
  firstOk = -1;
  for (int i = 0; i < 50 * 30 && firstOk < 0; ++i) {
    ecoStep(f, p2, true);
    if (f.ok()) firstOk = i;
  }
  CHECK(firstOk >= 0 && firstOk < 50 * 14);
  EcoLearned bad = e.learned();
  bad.a0 = 1.0f;
  bad.p[1] = NAN;
  EcoSpeed g;
  g.load(bad);
  CHECK(!g.learned().aKnown && !g.learned().pKnown);
  f.forget();
  CHECK(!f.learned().aKnown && !f.learned().pKnown && !f.changed());
}

static void testSpeedSweepWithoutPitot() {
  printf("In-flight calibration: speed sweep on the estimated airspeed\n");
  Params p;
  loadDefaultParams(p);
  const float cruise = p.cruise_speed_mps;
  InflightCal cal;
  cal.reset(CAL_SPEED, p);
  Pid a, b;
  Efforts e = {0.0f, 0.0f, 0.0f, 0.5f, 0.0f};
  CalInput in;
  memset(&in, 0, sizeof(in));
  in.straight = in.sweepOk = in.speedEst = in.powerMeasured = true;
  in.agl = 20.0f;
  in.power = 30.0f;
  in.dt = 0.02f;
  in.airspeed = 13.0f;
  in.speedFloor = 9.8f;
  in.speedBest = 8.4f;
  for (int i = 0; i < 1000; ++i) cal.update(in, p, e, a, b);
  CHECK(cal.speedTarget() == 0.0f && !cal.allDone());   // waits until the speed is known
  in.speedEstOk = true;
  float lo = 99.0f;
  for (int i = 0; i < 5000 && !cal.allDone(); ++i) {
    if (cal.speedTarget() > 0.0f) {
      in.airspeed = cal.speedTarget();
      lo = fminf(lo, cal.speedTarget());
    }
    cal.update(in, p, e, a, b);
  }
  CHECK(cal.allDone() && cal.status().speed_n == 3);
  CHECK(lo >= 9.8f);
  CHECK_NEAR(cal.status().speed_best, 9.8f, 0.01f);     // the floor counts
  CHECK(p.cruise_speed_mps == cruise);                  // left alone without a pitot
  cal.reset(CAL_SPEED, p);
  CHECK(cal.dropSpeed() && !cal.dropSpeed());
  cal.reset(CAL_SPEED, p);
  in.speedEst = false;                                  // eco 0 and no pitot: skipped
  for (int i = 0; i < 100; ++i) cal.update(in, p, e, a, b);
  CHECK(cal.allDone() && cal.status().speed_best == 0.0f);
}

static void testAccelHint() {
  printf("Attitude: a gust in the estimated airspeed is not a pitch angle\n");
  float worst[2] = {0.0f, 0.0f};
  for (int k = 0; k < 2; ++k) {
    AttitudeEstimator est;
    float acc[3];
    staticAccel(0.0f, 0.0f, acc);
    est.initFromAccel(acc);
    const float g0[3] = {0, 0, 0};
    for (int i = 0; i < 200 * 8; ++i) {
      const float t = i * 0.005f;
      const float v = 12.0f + (t < 2.0f ? 0.0f : fminf((t - 2.0f) * 2.0f, 5.0f));  // estimate climbs 5 m/s
      est.setAccelHint(0.0f, k ? 0.8f : -1.0f);
      est.update(g0, acc, v, 0.005f);
      worst[k] = fmaxf(worst[k], fabsf(est.pitch()) * kRadToDeg);
    }
  }
  CHECK(worst[1] < 0.6f * worst[0]);
  CHECK(worst[1] < 5.0f);
}

static void testBestCruiseSpeed() {
  printf("In-flight calibration: best cruise speed from a power sweep\n");
  // power = 20 + 0.02 v^3 + 400 / v  (parasite + induced): minimum power
  // near 9.4 m/s, minimum power per distance near 12.4 m/s.
  float v[5], pw[5];
  for (int i = 0; i < 5; ++i) {
    v[i] = 8.0f + 1.5f * i;
    pw[i] = 20.0f + 0.02f * v[i] * v[i] * v[i] + 400.0f / v[i];
  }
  const float vEnd = InflightCal::bestSpeed(v, pw, 5, true);
  const float vRange = InflightCal::bestSpeed(v, pw, 5, false);
  CHECK(vEnd > 8.0f && vEnd < 11.0f);
  CHECK(vRange > vEnd + 1.0f && vRange <= 14.0f);
}

static void testGcsLinkRules() {
  printf("Ground-station link: manual-control priority and timeouts\n");
  char buf[tlm::kMaxLine], cmd[64];
  tlm::FrameWriter w(buf, sizeof(buf));
  tlm::GcsLink link;
  FcSensorFrame f;
  memset(&f, 0, sizeof(f));
  // Heartbeats alone never inject anything (autonomous flight unaffected).
  w.begin("HB"); w.addUInt(1); w.finish();
  CHECK(link.onLine(buf, 1000, cmd, sizeof(cmd)) == tlm::GCS_HEARTBEAT);
  CHECK(!link.applyToFrame(f, 1010) && f.rc_ok == 0);
  // Take control.
  w.begin("MAN"); w.addUInt(1); w.addInt(300); w.addInt(0); w.addInt(0); w.addUInt(600); w.finish();
  link.onLine(buf, 1100, cmd, sizeof(cmd));
  CHECK(link.applyToFrame(f, 1150) && f.rc_ok == 1 && f.rc_us[RC_MODE] == 2000);
  CHECK(f.rc_us[RC_ROLL] == 1650);
  // A real RC receiver with signal has priority.
  FcSensorFrame g;
  memset(&g, 0, sizeof(g));
  g.rc_ok = 1;
  g.rc_us[RC_MODE] = 1000;
  CHECK(!link.applyToFrame(g, 1150) && g.rc_us[RC_MODE] == 1000);
  // Sticks stale (> 0.5 s) but link alive -> AUTO, still "RC ok".
  w.begin("HB"); w.addUInt(2); w.finish();
  link.onLine(buf, 1700, cmd, sizeof(cmd));
  memset(&f, 0, sizeof(f));
  CHECK(!link.applyToFrame(f, 1700) && f.rc_ok == 1 && f.rc_us[RC_MODE] == 1000);
  // Nothing for > 1 s -> RC lost.
  memset(&f, 0, sizeof(f));
  CHECK(!link.applyToFrame(f, 2800) && f.rc_ok == 0);
  // Commands are passed through.
  w.begin("CMD"); w.addStr("status"); w.finish();
  CHECK(link.onLine(buf, 3000, cmd, sizeof(cmd)) == tlm::GCS_COMMAND && strcmp(cmd, "status") == 0);
  // command ids: executed once, a re-send (lost ACK) only re-acknowledged
  w.begin("CMD"); w.addStr("#42 arm yes"); w.finish();
  CHECK(link.onLine(buf, 3100, cmd, sizeof(cmd)) == tlm::GCS_COMMAND && strcmp(cmd, "arm yes") == 0 &&
        strcmp(link.ackCmd(), "#42 arm yes") == 0);
  CHECK(link.onLine(buf, 3200, cmd, sizeof(cmd)) == tlm::GCS_COMMAND_REPEAT);
  w.begin("CMD"); w.addStr("#43 disarm"); w.finish();
  CHECK(link.onLine(buf, 3300, cmd, sizeof(cmd)) == tlm::GCS_COMMAND && strcmp(cmd, "disarm") == 0);
}

// Redundancy layer: failover, frozen IMU, barometer backup, compass heading.
static void testSensorManager() {
  printf("Sensor manager: failover and compass heading\n");
  fc::Params p;
  fc::loadDefaultParams(p);
  fc::SensorManager sm;
  FcSensorFrame in, out;
  memset(&in, 0, sizeof(in));
  in.imu_ok = in.imu2_ok = 1;
  in.accel[2] = in.accel2[2] = -9.81f;
  in.baro_ok = in.baro2_ok = 1;
  in.baro_pressure_pa = 100000.0f;
  in.baro2_pa = 100080.0f;       // 80 Pa dynamic pressure
  uint32_t t = 1000;
  float v = 0.0f;
  for (int i = 0; i < 4000; ++i, t += 5) {  // both IMUs alive, 20 s (noise differs)
    in.gyro[0] = 0.001f * (i % 7);
    in.gyro2[0] = 0.01f + 0.001f * (i % 5);   // backup has a 0.01 rad/s offset
    in.imu_new = in.imu2_new = 1;
    in.baro_new = in.baro2_new = (i % 4) == 0;
    p.as_src = 1.0f;
    sm.process(in, out, p, t, 0.005f, true, 0.0f, 0.0f);
  }
  CHECK(sm.status().imu_active == 1 && !sm.status().imu_disagree);
  CHECK_NEAR(out.diff_pressure_pa, 80.0f, 0.5f);
  CHECK(out.airspeed_ok == 1);
  // Main IMU freezes: same numbers every sample, while the backup is alive.
  const float frozen = in.gyro[0];
  for (int i = 0; i < 60; ++i, t += 5) {
    in.gyro[0] = frozen;
    in.gyro2[0] = 0.01f + 0.001f * (i % 5);
    sm.process(in, out, p, t, 0.005f, true, 0.0f, 0.0f);
  }
  CHECK(sm.status().imu_active == 2);
  CHECK((sm.faultBits() & FC_FAULT_IMU_BACKUP) != 0);
  CHECK_NEAR(out.gyro[0], in.gyro2[0] - 0.01f, 0.004f);  // offset removed: no jump
  int ev = 0, sawBackup = 0;
  while ((ev = sm.takeEvent(&v)) != 0) if (ev == fc::EV_IMU_BACKUP) sawBackup = 1;
  CHECK(sawBackup);
  // Latched in flight: the main IMU coming back does not flip it back.
  for (int i = 0; i < 20; ++i, t += 5) {
    in.gyro[0] = 0.001f * (i % 7);
    sm.process(in, out, p, t, 0.005f, true, 0.0f, 0.0f);
  }
  CHECK(sm.status().imu_active == 2);
  // Static barometer lost: pitot barometer minus the held dynamic pressure.
  in.baro_ok = 0;
  for (int i = 0; i < 10; ++i, t += 5) sm.process(in, out, p, t, 0.005f, true, 0.0f, 0.0f);
  CHECK(sm.status().baro_src == 2 && out.baro_ok == 1 && out.airspeed_ok == 0);
  CHECK_NEAR(out.baro_pressure_pa, 100000.0f, 3.0f);
  // Compass: calibrated field, heading 90 deg (nose east): body field is
  // (0, -Bn, Bd); the backup compass sees the same.
  fc::SensorManager sm2;
  p.mag_field = 0.5f;
  memset(&in, 0, sizeof(in));
  in.imu_ok = 1; in.accel[2] = -9.81f; in.baro_ok = 1; in.baro_pressure_pa = 100000.0f;
  in.mag1_ok = in.mag2_ok = 1;
  const float bn = 0.2f, bd = sqrtf(0.25f - 0.04f);
  in.mag1[0] = 0.0f; in.mag1[1] = -bn; in.mag1[2] = bd;
  memcpy(in.mag2, in.mag1, sizeof(in.mag1));
  for (int i = 0; i < 20; ++i, t += 20) {
    in.imu_new = in.mag1_new = in.mag2_new = 1;
    sm2.process(in, out, p, t, 0.02f, false, 0.0f, 0.0f);
  }
  CHECK(sm2.headingValid());
  CHECK_NEAR(sm2.heading(), 1.5708f, 0.01f);
  // Same heading with the plane pitched 20 deg nose up (tilt compensation).
  const float th = 0.349f;
  // NED field (0, Bn, Bd) for yaw 90; body = Ry(th)^T * Rz(90)^T * ned
  const float m0 = 0.0f, m1 = -bn, m2 = bd;            // after yaw
  in.mag1[0] = cosf(th) * m0 - sinf(th) * m2;
  in.mag1[1] = m1;
  in.mag1[2] = sinf(th) * m0 + cosf(th) * m2;
  memcpy(in.mag2, in.mag1, sizeof(in.mag1));
  for (int i = 0; i < 5; ++i, t += 20) sm2.process(in, out, p, t, 0.02f, false, 0.0f, th);
  CHECK_NEAR(sm2.heading(), 1.5708f, 0.01f);
  // A magnet near the boom compass: field strength wrong -> backup used.
  in.mag1[2] += 0.3f;
  for (int i = 0; i < 5; ++i, t += 20) sm2.process(in, out, p, t, 0.02f, false, 0.0f, th);
  CHECK(sm2.status().mag_active == 2);
}

// Take-off speeds and the fly-by-wire stick shaping.
static void testTakeoffAndFbw() {
  printf("Take-off speeds (V1/VR/V2) and fly-by-wire shaping\n");
  fc::Params p;
  fc::loadDefaultParams(p);
  fc::TakeoffSpeeds t = fc::computeTakeoffSpeeds(p, 1.225f);
  // VS = sqrt(2 m g / (rho S CLmax)) for the defaults
  CHECK_NEAR(t.vs, sqrtf(2.0f * p.mass_kg * 9.80665f / (1.225f * p.wing_area_m2 * p.cl_max)), 0.01f);
  CHECK_NEAR(t.vr, 1.15f * t.vs, 0.01f);
  CHECK_NEAR(t.v2, 1.2f * t.vs, 0.01f);
  CHECK(t.v1 > 0.0f && t.v1 <= t.vr);
  CHECK(t.runwayOk && t.runwayMin > t.distRequired * 1.2f && t.runwayLen >= t.runwayMin * 0.999f);
  // A shorter runway lowers V1; too short refuses.
  p.runway_length_m = 7.0f;
  fc::TakeoffSpeeds t2 = fc::computeTakeoffSpeeds(p, 1.225f);
  CHECK(t2.v1 < t.v1);
  p.runway_length_m = 3.0f;
  CHECK(!fc::computeTakeoffSpeeds(p, 1.225f).runwayOk);
  p.runway_length_m = 10.0f;
  // Grass needs more runway than asphalt.
  p.runway_mu = 0.12f;
  CHECK(fc::computeTakeoffSpeeds(p, 1.225f).distRequired > t.distRequired);
  p.runway_mu = 0.05f;
  // Braking: spoilers alone help a little, reverse thrust a lot.
  p.brake_spoiler_deg = 0.0f;
  const float v1Coast = fc::computeTakeoffSpeeds(p, 1.225f).v1;
  CHECK_NEAR(v1Coast, fc::computeTakeoffSpeeds(p, 1.225f).v1Coast, 1e-4f);
  p.brake_spoiler_deg = 15.0f;
  const float v1Spoil = fc::computeTakeoffSpeeds(p, 1.225f).v1;
  CHECK(v1Spoil >= v1Coast);
  p.esc_3d = 1.0f;
  fc::TakeoffSpeeds tr = fc::computeTakeoffSpeeds(p, 1.225f);
  CHECK(tr.v1 > v1Spoil + 1.0f);
  CHECK(tr.v1 <= tr.vr);
  printf("  V1 coast %.2f, spoilers %.2f, reverse+spoilers %.2f m/s (VR %.2f)\n",
         static_cast<double>(v1Coast), static_cast<double>(v1Spoil),
         static_cast<double>(tr.v1), static_cast<double>(tr.vr));
  // A 3D ESC: stop at the centre pulse, reverse below it, also disarmed.
  {
    FcOutputs o;
    fc::Efforts rev = {0.0f, 0.0f, 0.0f, -1.0f, 1.0f};
    fc::mix(p, rev, false, o);
    CHECK(o.servo_us[fc::SERVO_ESC] == 1500);
    fc::mix(p, rev, true, o);
    CHECK(o.servo_us[fc::SERVO_ESC] == 1000);
    CHECK(o.aileron_left_deg < -10.0f && o.aileron_right_deg < -10.0f);  // spoilers
    fc::Efforts fwd = {0.0f, 0.0f, 0.0f, 1.0f, 0.0f};
    fc::mix(p, fwd, true, o);
    CHECK(o.servo_us[fc::SERVO_ESC] == 2000);
  }
  p.esc_3d = 0.0f;
  {  // a normal ESC never reverses
    FcOutputs o;
    fc::Efforts rev = {0.0f, 0.0f, 0.0f, -1.0f, 0.0f};
    fc::mix(p, rev, true, o);
    CHECK(o.servo_us[fc::SERVO_ESC] == 1000);
  }
  // Stick shaping: deadband, expo, full deflection stays full.
  CHECK(fc::FlyByWire::shape(0.02f, 0.3f) == 0.0f);
  CHECK_NEAR(fc::FlyByWire::shape(1.0f, 0.3f), 1.0f, 1e-5f);
  CHECK_NEAR(fc::FlyByWire::shape(-1.0f, 0.3f), -1.0f, 1e-5f);
  CHECK(fc::FlyByWire::shape(0.5f, 0.3f) < 0.5f);
  // Stabilized law: centred sticks hold the altitude after 0.3 s.
  fc::FlyByWire f;
  fc::PilotInput in = {0, 0, 0, 0.4f};
  fc::FbwCommand c = f.update(in, p, true, 20.0f, 0.0f, 0.02f);
  CHECK(c.stabilized && !c.holdAlt);
  for (int i = 0; i < 20; ++i) c = f.update(in, p, true, 20.0f, 0.0f, 0.02f);
  CHECK(c.holdAlt && fabsf(c.altSp - 20.0f) < 0.01f);
  in.roll = 1.0f; in.pitch = 1.0f;
  c = f.update(in, p, true, 20.0f, 0.0f, 0.02f);
  CHECK_NEAR(c.bankSp, p.fbw_bank_max_deg * 0.01745329f, 1e-4f);
  CHECK(!c.holdAlt && fabsf(c.vzSp - p.climb_max_mps) < 1e-4f);
  // On the ground: direct.
  c = f.update(in, p, false, 0.0f, 0.0f, 0.02f);
  CHECK(!c.stabilized && c.roll == 1.0f);
}

static void testRangeGeometry() {
  // Down vector in body axes for roll phi, pitch theta (yaw does not matter).
  auto down = [](float phiDeg, float thDeg) {
    const float ph = phiDeg * 0.0174533f, th = thDeg * 0.0174533f;
    Vec3 d = {-sinf(th), sinf(ph) * cosf(th), cosf(ph) * cosf(th)};
    return d;
  };
  const float dx = 0.14f, ht = 0.095f, mount = 0.10f;
  // Level: the wheels are `mount` below the sensor.
  CHECK(fabsf(rangeToWheelHeight(1.10f, down(0, 0), dx, ht, mount) - 1.00f) < 1e-4f);
  // Build a true pose, compute what the sensor would read, invert it.
  const float cases[][3] = {{0, 8, 0.5f}, {10, 0, 0.3f}, {-15, 5, 0.8f}, {20, 12, 0.05f}, {0, -6, 1.0f}};
  for (const auto& c : cases) {
    const Vec3 d = down(c[0], c[1]);
    const float sensorH = c[2] + rangeWheelDrop(d, dx, ht, mount);  // sensor above flat ground
    const float slant = sensorH / d.z;                              // beam along body down
    CHECK(fabsf(rangeToWheelHeight(slant, d, dx, ht, mount) - c[2]) < 1e-4f);
  }
  // Nose up 8 deg: the sensor ahead of the wheels rises about dx*sin(8 deg).
  const float drop8 = rangeWheelDrop(down(0, 8), dx, ht, mount);
  CHECK(fabsf(drop8 - (dx * sinf(8 * 0.0174533f) + mount * cosf(8 * 0.0174533f))) < 1e-5f);
  printf("Range geometry: slant, pitch and roll lever arms compensated\n");
}

// ---------------------------------------------------------------------------
static void testPiLink() {
  printf("Pi link: frames round-trip, parser resyncs and rejects corruption\n");
  using namespace pilink;
  uint8_t buf[kMaxFrame];
  ImuSample im = {123456789u, {0.1f, -2.5f, 9.0f}, {1.0f, -9.81f, 70.0f}, 0, 0};
  size_t n = encodeImu(im, buf, sizeof(buf));
  CHECK(n == 4 + 17 + 2);
  Parser ps;
  bool got = false;
  // Leading garbage, including a lone sync byte.
  const uint8_t junk[] = {0x00, 0xA5, 0x11, 0x5A, 0xA5};
  for (size_t i = 0; i < sizeof(junk); ++i) CHECK(!ps.feed(junk[i]));
  for (size_t i = 0; i < n; ++i) got = ps.feed(buf[i]);
  CHECK(got && ps.type() == MSG_IMU);
  ImuSample d;
  CHECK(decodeImu(ps.payload(), ps.length(), &d));
  CHECK(d.t_us == im.t_us);
  CHECK_NEAR(d.gyro[0], 0.1f, 0.0003f);
  CHECK_NEAR(d.gyro[1], -2.5f, 0.0003f);
  CHECK_NEAR(d.gyro[2], 8.19f, 0.01f);        // saturated
  CHECK_NEAR(d.accel[1], -9.81f, 0.002f);
  CHECK_NEAR(d.accel[2], 65.53f, 0.01f);       // saturated
  CHECK(d.flags == 3);

  Vio v;
  memset(&v, 0, sizeof(v));
  v.t_us = 42; v.pos[0] = 1.5f; v.pos[2] = -8.0f; v.vel[1] = 12.25f; v.yaw_rad = -1.0f;
  v.pos_sd = 2.0f; v.vel_sd = 0.3f; v.features = 77; v.status = VIO_ST_OK; v.reset_seq = 3;
  n = encodeVio(v, buf, sizeof(buf));
  got = false;
  for (size_t i = 0; i < n; ++i) got = ps.feed(buf[i]);
  Vio vd;
  CHECK(got && ps.type() == MSG_VIO && decodeVio(ps.payload(), ps.length(), &vd));
  CHECK(vd.features == 77 && vd.reset_seq == 3 && vd.status == VIO_ST_OK);
  CHECK(vd.vel[1] == 12.25f && vd.pos[2] == -8.0f && vd.yaw_rad == -1.0f);

  State st;
  memset(&st, 0, sizeof(st));
  st.roll_rad = -0.5f; st.pitch_rad = 0.2f; st.vel[0] = 12.34f; st.vel[1] = -7.5f; st.vel[2] = 0.31f; st.vel_sd = 1.5f;
  st.gyro_bias[0] = 0.0123f; st.gyro_bias[2] = -0.031f; st.moving = 1; st.imu = 1;
  st.t_us = 7; st.phase = 5; st.vio_req = VIO_RUN; st.armed = 1; st.agl_m = -1.0f; st.heading_ref_rad = 0.5f; st.yaw_rad = 0.6f;
  n = encodeState(st, buf, sizeof(buf));
  got = false;
  for (size_t i = 0; i < n; ++i) got = ps.feed(buf[i]);
  State sd;
  CHECK(got && decodeState(ps.payload(), ps.length(), &sd));
  CHECK(n == 6u + 4 + 6 + 20 + 18 + 2);
  CHECK(sd.vio_req == VIO_RUN && sd.phase == 5 && sd.agl_m == -1.0f && sd.heading_ref_rad == 0.5f && sd.yaw_rad == 0.6f);

  CHECK_NEAR(sd.roll_rad, -0.5f, 1e-4f);
  CHECK_NEAR(sd.pitch_rad, 0.2f, 1e-4f);
  CHECK_NEAR(sd.vel[0], 12.34f, 0.006f);
  CHECK_NEAR(sd.vel[1], -7.5f, 0.006f);
  CHECK_NEAR(sd.vel_sd, 1.5f, 0.006f);
  CHECK_NEAR(sd.gyro_bias[0], 0.0123f, 1e-5f);
  CHECK_NEAR(sd.gyro_bias[2], -0.031f, 1e-5f);
  CHECK(sd.moving == 1 && sd.imu == 1);

  Health h = {55, -3, 600, 48, 2, 12, 1, 0, 1, 90, 125, 41};
  n = encodeHealth(h, buf, sizeof(buf));
  got = false;
  for (size_t i = 0; i < n; ++i) got = ps.feed(buf[i]);
  Health hd;
  CHECK(got && decodeHealth(ps.payload(), ps.length(), &hd));
  CHECK(hd.cpu_pct == 55 && hd.temp_c == -3 && hd.freq_mhz == 600 && hd.blade_pct == 12 && hd.mode == 1 && hd.look_ms == 90 && hd.look_due_ms == 125 && hd.video_ms == 41);

  Fix f = {9, {1.0f, 2.0f, 3.0f}, 1.5f, 0.7f, 4};
  n = encodeFix(f, buf, sizeof(buf));
  got = false;
  for (size_t i = 0; i < n; ++i) got = ps.feed(buf[i]);
  Fix fd;
  CHECK(got && decodeFix(ps.payload(), ps.length(), &fd) && fd.pos[1] == 2.0f && fd.sd_y == 0.7f && fd.reset_seq == 4);

  const Runway rw = {-0.03f, 0.4f, 3.2f, 19.5f};
  n = encodeRunway(rw, buf, sizeof(buf));
  got = false;
  for (size_t i = 0; i < n; ++i) got = ps.feed(buf[i]);
  Runway rd;
  CHECK(got && ps.type() == MSG_RUNWAY && decodeRunway(ps.payload(), ps.length(), &rd));
  CHECK(rd.axis_rad == -0.03f && rd.centre_m == 0.4f && rd.width_m == 3.2f && rd.length_m == 19.5f);

  // One flipped bit: no frame, and the next good frame still decodes.
  n = encodeImu(im, buf, sizeof(buf));
  buf[8] ^= 0x04;
  const uint32_t errs = ps.crcErrors();
  got = false;
  for (size_t i = 0; i < n; ++i) got = got || ps.feed(buf[i]);
  CHECK(!got && ps.crcErrors() == errs + 1);
  buf[8] ^= 0x04;
  got = false;
  for (size_t i = 0; i < n; ++i) got = ps.feed(buf[i]);
  CHECK(got);
  // Too small a buffer: nothing written.
  CHECK(encodeVio(v, buf, 20) == 0);
}

// A plane flying a circuit in wind, seen by a simulated VIO with its own
// heading offset, scale and noise, delivered 60 ms late.
namespace {
struct NavSim {
  float t = 0, pN = 0, pE = 0, hdg = 0.3f;
  float va = 12.0f, wN = 3.0f, wE = -2.0f;
  float a0 = 0.7f, scale = 1.0f;
  uint32_t seed = 12345;
  float noise() {  // about N(0,1)
    float acc = 0;
    for (int i = 0; i < 6; ++i) {
      seed = seed * 1664525u + 1013904223u;
      acc += static_cast<float>(seed >> 8) / 16777216.0f;
    }
    return (acc - 3.0f) * 1.414f;
  }
  struct Past { float t, vN, vE, hdg, h; } past[64];
  int pi = 0;
  float h = 8.0f;
};
}  // namespace

static float runCircuit(NavSim& sim, NavFilter& nf, float seconds, bool vioOn, bool pitot, bool baro,
                        float headingErrDeg, int* lastMode) {
  NavInputs in;
  memset(&in, 0, sizeof(in));
  in.armed = true;
  in.airborne = true;
  in.rollSpeed = 10.0f;
  in.magBlendTauS = 120.0f;
  in.timeoutMs = 500.0f;
  in.minFeatures = 15.0f;
  in.maxPosSd = 30.0f;
  in.magOk = true;
  const float dt = 0.02f;
  int k = 0;
  float maxErr = 0.0f;
  while (sim.t < seconds) {
    // Turn 180 deg every 20 s of straight flight (circuit legs).
    const float phase = fmodf(sim.t, 32.0f);
    const float rate = (phase > 20.0f) ? (3.14159265f / 12.0f) : 0.0f;
    sim.hdg = wrapPi(sim.hdg + rate * dt);
    const float vN = sim.va * cosf(sim.hdg) + sim.wN, vE = sim.va * sinf(sim.hdg) + sim.wE;
    sim.pN += vN * dt;
    sim.pE += vE * dt;
    const float climb = (phase < 5.0f) ? 1.0f : 0.0f;
    sim.h += climb * dt;
    sim.t += dt;
    NavSim::Past& p = sim.past[sim.pi % 64];
    p.t = sim.t; p.vN = vN; p.vE = vE; p.hdg = sim.hdg; p.h = sim.h;
    ++sim.pi;
    in.nowUs = static_cast<uint32_t>(sim.t * 1e6f);
    in.heading = wrapPi(sim.hdg + headingErrDeg * 0.0174533f);
    in.airspeedOk = pitot;
    in.airspeed = sim.va + 0.3f * sim.noise();
    in.baroOk = baro;
    in.climbRate = climb;
    // VIO at 20 Hz, 3 frames (60 ms) late.
    if (vioOn && (k % 2) == 0 && sim.pi > 4) {
      const NavSim::Past& q = sim.past[(sim.pi - 4) % 64];
      pilink::Vio v;
      memset(&v, 0, sizeof(v));
      v.t_us = static_cast<uint32_t>(q.t * 1e6f);
      const float c = cosf(sim.a0), s = sinf(sim.a0);
      v.vel[0] = sim.scale * (c * q.vN + s * q.vE) + 0.1f * sim.noise();
      v.vel[1] = sim.scale * (-s * q.vN + c * q.vE) + 0.1f * sim.noise();
      v.vel[2] = -sim.scale * ((fmodf(q.t, 32.0f) < 5.0f) ? 1.0f : 0.0f);
      v.pos[2] = -sim.scale * q.h;
      v.yaw_rad = wrapPi(q.hdg - sim.a0);
      v.vel_sd = 0.15f;
      v.features = 60;
      v.status = pilink::VIO_ST_OK;
      v.reset_seq = 1;
      nf.addVio(v);
    }
    nf.step(in);
    ++k;
    if (sim.t > 5.0f) {
      const float e = sqrtf(sqf(nf.out().pN - sim.pN) + sqf(nf.out().pE - sim.pE));
      if (e > maxErr) maxErr = e;
    }
  }
  if (lastMode) *lastMode = nf.out().mode;
  return maxErr;
}

static void testNavFilter() {
  {
    printf("Navigation filter: lift-off keeps the speed of the take-off roll\n");
    NavFilter nf;
    NavInputs in;
    memset(&in, 0, sizeof(in));
    in.armed = true;
    in.timeoutMs = 500.0f;
    in.minFeatures = 15.0f;
    in.maxPosSd = 30.0f;
    in.magBlendTauS = 120.0f;
    for (int i = 1; i <= 150; ++i) {
      in.nowUs = static_cast<uint32_t>(i) * 20000u;
      in.rollSpeed = 12.5f * static_cast<float>(i) / 150.0f;
      nf.step(in);
    }
    in.airborne = true;   // the flight controller zeroes rollSpeed here
    in.rollSpeed = 0.0f;
    in.nowUs += 20000u;
    nf.step(in);
    CHECK_NEAR(nf.out().va, 12.5f, 0.3f);
  }
  printf("Navigation filter: VIO in wind, no pitot, no barometer, delayed frames\n");
  {
    NavSim sim;
    NavFilter nf;
    int mode = -1;
    const float maxErr = runCircuit(sim, nf, 128.0f, true, false, false, 0.0f, &mode);
    const NavOutput& o = nf.out();
    printf("  4 circuits: max error %.2f m, wind %.2f %.2f, Va %.2f, angle %.1f deg, sd %.2f\n",
           static_cast<double>(maxErr), static_cast<double>(o.wN), static_cast<double>(o.wE),
           static_cast<double>(o.va), static_cast<double>(o.a * 57.3f), static_cast<double>(o.posSd));
    CHECK(mode == NAV_VIO);
    CHECK(maxErr < 3.0f);
    CHECK_NEAR(o.wN, 3.0f, 0.6f);
    CHECK_NEAR(o.wE, -2.0f, 0.6f);
    CHECK_NEAR(o.va, 12.0f, 0.6f);
    CHECK_NEAR(wrapPi(o.a - 0.7f), 0.0f, 0.05f);
    CHECK(o.posSd < 15.0f);
    CHECK(o.heightOk);
    CHECK_NEAR(o.height, sim.h, 0.3f);
  }
  {
    printf("  VIO lost for 20 s: dead reckoning on heading, airspeed and wind\n");
    NavSim sim;
    NavFilter nf;
    int mode = -1;
    runCircuit(sim, nf, 64.0f, true, false, false, 0.0f, &mode);
    const float maxErr = runCircuit(sim, nf, 84.0f, false, false, false, 0.0f, &mode);
    printf("  after 20 s without VIO: error %.2f m, sd %.2f m\n", static_cast<double>(maxErr),
           static_cast<double>(nf.out().posSd));
    CHECK(mode == NAV_DEADRECKON);
    CHECK(!nf.out().heightOk);
    CHECK(maxErr < 15.0f);
    CHECK(nf.out().posSd > 3.0f);
    runCircuit(sim, nf, 96.0f, true, false, false, 0.0f, &mode);
    CHECK(mode == NAV_VIO);
  }
  {
    printf("  pitot and barometer present: VIO scale error learned\n");
    NavSim sim;
    sim.scale = 1.08f;
    NavFilter nf;
    runCircuit(sim, nf, 128.0f, true, true, true, 0.0f, 0);
    printf("  scale %.3f (true 1.08)\n", static_cast<double>(nf.out().s));
    CHECK_NEAR(nf.out().s, 1.08f, 0.03f);
    CHECK_NEAR(nf.out().wN, 3.0f, 0.6f);
  }
  {
    printf("  a position fix (take-off area recognised) pulls the estimate back\n");
    NavSim sim;
    NavFilter nf;
    int mode = -1;
    runCircuit(sim, nf, 64.0f, false, true, false, 0.0f, &mode);  // no VIO at all: wind unknown, drifts
    const float before = sqrtf(sqf(nf.out().pN - sim.pN) + sqf(nf.out().pE - sim.pE));
    CHECK(mode == NAV_LOST);
    pilink::Fix f;
    f.t_us = static_cast<uint32_t>(sim.t * 1e6f);
    f.pos[0] = sim.pN;  // runway heading 0: T frame = NED
    f.pos[1] = sim.pE;
    f.pos[2] = 0.0f;
    f.sd = f.sd_y = 1.5f;
    f.reset_seq = 1;
    nf.addFix(f);
    runCircuit(sim, nf, 64.1f, true, true, false, 0.0f, &mode);
    const float after = sqrtf(sqf(nf.out().pN - sim.pN) + sqf(nf.out().pE - sim.pE));
    printf("  error before %.1f m, after %.1f m, sd %.1f m\n", static_cast<double>(before),
           static_cast<double>(after), static_cast<double>(nf.out().posSd));
    CHECK(before > 20.0f);
    CHECK(after < 10.0f);
    CHECK(nf.out().posSd < 3.0f);
    runCircuit(sim, nf, 80.0f, true, true, false, 0.0f, &mode);
    const float later = sqrtf(sqf(nf.out().pN - sim.pN) + sqf(nf.out().pE - sim.pE));
    printf("  16 s later with VIO: error %.1f m\n", static_cast<double>(later));
    CHECK(later < 10.0f);
    CHECK(mode == NAV_VIO);
    // Many fixes that are all off the same way, then a few good ones: the
    // last ones count, however sure the many have made it.
    for (int i = 0; i < 40; ++i) {
      f.t_us = static_cast<uint32_t>(sim.t * 1e6f);
      f.pos[0] = nf.out().s * sim.pN + (i < 30 ? 6.0f : 0.0f);
      f.pos[1] = nf.out().s * sim.pE - (i < 30 ? 4.0f : 0.0f);
      f.sd = f.sd_y = i < 30 ? 3.0f : 0.5f;
      nf.addFix(f);
      runCircuit(sim, nf, sim.t + 0.25f, true, true, false, 0.0f, &mode);
    }
    const float last = sqrtf(sqf(nf.out().pN - sim.pN) + sqf(nf.out().pE - sim.pE));
    printf("  30 fixes 7 m off, then 10 good ones: error %.1f m\n", static_cast<double>(last));
    CHECK(last < 0.8f);
  }
  {
    printf("  disarmed: filter off, last VIO frame kept for display\n");
    NavFilter nf;
    NavInputs in;
    memset(&in, 0, sizeof(in));
    in.nowUs = 1000;
    in.timeoutMs = 500.0f;
    pilink::Vio v;
    memset(&v, 0, sizeof(v));
    v.features = 33;
    v.status = pilink::VIO_ST_INIT;
    nf.addVio(v);
    nf.step(in);
    CHECK(nf.out().mode == NAV_OFF);
    CHECK(nf.out().features == 33);
  }
}

// ---- Airspeed model and radio ranges (no pitot) ----------------------------
// A plane whose airspeed really follows thrust - drag - gravity (true drag
// coefficient 0.045; the filter starts from 0.035 and learns it while VIO
// is on). Circuit legs with a climb and a dive on every leg and throttle
// changes; wind 3 m/s.
namespace {
struct AirSim {
  float t = 0, pN = 0, pE = 0, hdg = 0.3f, h = 10.0f, va = 12.0f;
  float wN = 3.0f, wE = -2.0f, roll = 0.0f, thr = 0.5f, climb = 0.0f;
  float cdTrue = 0.045f;
  float slipAt = 1e9f, slipN = 0.0f, slipE = 0.0f;  // the plane's estimate falls behind by this much at once
  uint32_t seed = 777;
  float noise() {
    float acc = 0;
    for (int i = 0; i < 6; ++i) {
      seed = seed * 1664525u + 1013904223u;
      acc += static_cast<float>(seed >> 8) / 16777216.0f;
    }
    return (acc - 3.0f) * 1.414f;
  }
};
void fillModel(NavInputs& in) {
  in.massKg = 1.1f;
  in.wingArea = 0.29f;
  in.wingSpan = 2.0f;
  in.staticThrust = 7.5f;
  in.propSpeed = 25.0f;
  in.thrRef = 0.85f;
  in.cd0Air = 0.035f;
  in.rho = 1.225f;
  in.rssiP0 = -40.0f;
  in.rssiExp = 2.2f;
  in.anchorUp = 1.0f;
}
// True along-path acceleration (same physics as the filter's model).
float trueAccel(const AirSim& s) {
  const float r = s.thr / 0.85f, vp = 25.0f * r;
  const float thrust = 7.5f * r * r * fmaxf(0.0f, 1.0f - s.va / vp);
  const float qS = 0.5f * 1.225f * s.va * s.va * 0.29f;
  const float k = 1.0f / (3.14159265f * 0.8f * (4.0f / 0.29f));
  const float L = 1.1f * 9.80665f / cosf(s.roll);
  return (thrust - qS * s.cdTrue - k * L * L / qS) / 1.1f - 9.80665f * s.climb / s.va;
}
// opts: 1 = VIO for the first vioUntil s, 2 = airspeed model on,
// 4 = FTM ranges, 8 = RSSI, 16 = FTM bias +1 m, 32 = the dongle's position
// given (otherwise it is found from the ranges, as on every real flight)
struct AirRun { float maxErr, finalErr, maxVaErr, errAt[6]; };
// Where the dongle really is (runAir), and extra options:
// 64 = no turns (one long straight leg), 128 = 10 % of FTM sessions 10 m
// too long (a reflection taken for the direct path).
float gDlN = 0.0f, gDlE = 0.0f;
AirRun runAir(AirSim& sim, NavFilter& nf, float seconds, int opts, float vioUntil) {
  AirRun res;
  memset(&res, 0, sizeof(res));
  NavInputs in;
  memset(&in, 0, sizeof(in));
  in.armed = true;
  in.airborne = true;
  in.rollSpeed = 10.0f;
  in.magBlendTauS = 120.0f;
  in.timeoutMs = 500.0f;
  in.minFeatures = 15.0f;
  in.maxPosSd = 1000.0f;
  in.magOk = true;
  in.baroOk = true;
  in.heightOk = true;
  if (opts & 2) fillModel(in);
  else { in.rssiP0 = -40.0f; in.rssiExp = 2.2f; in.anchorUp = 1.0f; }
  if (opts & 32) nf.setDongleForTest(0.0f, 0.0f, 0.5f);
  const float dt = 0.02f;
  int k = 0;
  float maxErr = 0.0f;
  struct P { float t, vN, vE, hdg, h, pN, pE; } past[512];
  float nextFtm = 2.0f, nextRssi = 1.0f;
  while (sim.t < seconds) {
    // 40 s cycle: 25 s leg (climb 2 m/s for 5 s, dive 2 m/s for 5 s,
    // throttle 0.7 climbing, 0.3 diving, 0.5 level), then a 180 deg turn.
    const float ph = fmodf(sim.t, 40.0f);
    const bool turning = ph > 25.0f && ph < 37.0f && !(opts & 64);
    sim.roll = turning ? 0.36f : 0.0f;
    const float rate = turning ? 9.80665f * tanf(sim.roll) / sim.va : 0.0f;
    if (ph > 5.0f && ph < 10.0f) { sim.climb = 2.0f; sim.thr = 0.75f; }
    else if (ph > 14.0f && ph < 19.0f) { sim.climb = -2.0f; sim.thr = 0.25f; }
    else { sim.climb = 0.0f; sim.thr = 0.5f; }
    sim.va = fmaxf(5.0f, sim.va + trueAccel(sim) * dt);
    sim.hdg = wrapPi(sim.hdg + rate * dt);
    const float hv = sim.va * cosf(asinf(fminf(fmaxf(sim.climb / sim.va, -0.5f), 0.5f)));
    const float vN = hv * cosf(sim.hdg) + sim.wN, vE = hv * sinf(sim.hdg) + sim.wE;
    sim.pN += vN * dt;
    sim.pE += vE * dt;
    if (sim.t >= sim.slipAt) { sim.pN += sim.slipN; sim.pE += sim.slipE; sim.slipAt = 1e9f; }
    sim.h += sim.climb * dt;
    sim.t += dt;
    P& p = past[k % 512];
    p = {sim.t, vN, vE, sim.hdg, sim.h, sim.pN, sim.pE};
    in.nowUs = static_cast<uint32_t>(sim.t * 1e6f);
    in.heading = sim.hdg;
    in.pitch = asinf(fminf(fmaxf(sim.climb / sim.va, -0.5f), 0.5f));
    in.roll = sim.roll;
    in.throttle = sim.thr;
    in.climbRate = sim.climb;
    in.height = sim.h + 0.3f * sim.noise();
    if ((opts & 1) && sim.t < vioUntil && (k % 2) == 0 && k > 4) {
      const P& q = past[(k - 3) % 512];
      pilink::Vio v;
      memset(&v, 0, sizeof(v));
      v.t_us = static_cast<uint32_t>(q.t * 1e6f);
      v.vel[0] = q.vN + 0.1f * sim.noise();
      v.vel[1] = q.vE + 0.1f * sim.noise();
      v.vel[2] = -sim.climb;
      v.pos[2] = -q.h;
      v.yaw_rad = q.hdg;
      v.vel_sd = 0.15f;
      v.features = 60;
      v.status = pilink::VIO_ST_OK;
      v.reset_seq = 1;
      nf.addVio(v);
    }
    // FTM: one session report per second, measured 0.8 s earlier on average.
    if ((opts & 4) && sim.t >= nextFtm && k > 60) {
      nextFtm += 1.0f;
      const P& q = past[(k - 40) % 512];
      const float dz = q.h - 1.0f;
      RangeMeas m;
      memset(&m, 0, sizeof(m));
      m.kind = 1;
      m.t_us = static_cast<uint32_t>(q.t * 1e6f);
      m.range = sqrtf(sqf(q.pN - gDlN) + sqf(q.pE - gDlE) + dz * dz) + 0.5f * sim.noise() + ((opts & 16) ? 1.0f : 0.0f);
      if ((opts & 128) && (k / 50) % 10 == 3) m.range += 10.0f;
      m.sd = 0.5f;
      nf.addRange(m);
    }
    if ((opts & 8) && sim.t >= nextRssi) {
      nextRssi += 0.5f;
      const float dz = sim.h - 1.0f;
      const float r = sqrtf(sqf(sim.pN - gDlN) + sqf(sim.pE - gDlE) + dz * dz);
      RangeMeas m;
      memset(&m, 0, sizeof(m));
      m.kind = 2;
      m.t_us = in.nowUs;
      m.rssi = -40.0f - 22.0f * log10f(r) + 3.0f * sim.noise();  // median of a window: ~3 dB left
      nf.addRange(m);
    }
    nf.step(in);
    ++k;
    if (getenv("NAVDBG") && (opts & 4) && k % 500 == 0) {
      const NavOutput& o = nf.out();
      const DongleLocator::Summary sm = nf.locator().summary();
      printf("DBG t=%.0f st=%d cands=%d cl=%d lead=%.2f sd=%.1f m=(%.0f,%.0f) span=%.0f nis=%.1f ftm=%d psd=%.0f w=(%.1f,%.1f)\n",
             static_cast<double>(sim.t), o.dlState, sm.count, sm.clusters, static_cast<double>(sm.leadW),
             static_cast<double>(sm.sd), static_cast<double>(sm.mN), static_cast<double>(sm.mE),
             static_cast<double>(sm.spanDeg), static_cast<double>(sm.nis), sm.ftm, static_cast<double>(o.posSd),
             static_cast<double>(sim.wN), static_cast<double>(sim.wE));
      if (k % 5000 == 0)
        for (int i = 0; i < nf.locator().count(); ++i) {
          const DongleLocator::Cand& c = nf.locator().cand(i);
          printf("   c%d a=(%.1f,%.1f) w=(%.2f,%.2f) sdA=%.1f sdW=%.2f lw=%.1f n=%d nis=%.2f\n", i, static_cast<double>(c.aN),
                 static_cast<double>(c.aE), static_cast<double>(c.wN), static_cast<double>(c.wE),
                 static_cast<double>(sqrtf(c.P[0][0] + c.P[1][1])), static_cast<double>(sqrtf(c.P[2][2] + c.P[3][3])),
                 static_cast<double>(c.logw), c.n, static_cast<double>(c.nis));
        }
    }
    const float e = sqrtf(sqf(nf.out().pN - sim.pN) + sqf(nf.out().pE - sim.pE));
    if (sim.t > vioUntil && e > maxErr) maxErr = e;
    if (sim.t > vioUntil) res.maxVaErr = fmaxf(res.maxVaErr, fabsf(nf.out().va - sim.va));
    res.finalErr = e;
    const int slot = static_cast<int>(sim.t / 60.0f);
    if (slot < 6) res.errAt[slot] = fmaxf(res.errAt[slot], e);
  }
  res.maxErr = maxErr;
  return res;
}
}  // namespace

static void testNavAirModelAndRanges() {
  printf("Navigation filter: airspeed model (no pitot) and radio ranges to the ground dongle\n");
  {
    // VIO for 160 s (drag learned), then 40 s without: climbs, dives and
    // throttle changes. Model on vs the old "hold the last airspeed".
    float errOn = 0, errOff = 0, vaErrOn = 0, vaErrOff = 0;
    for (int m = 0; m < 2; ++m) {
      AirSim sim;
      NavFilter nf;
      const AirRun r = runAir(sim, nf, 200.0f, 1 | (m == 0 ? 2 : 0), 160.0f);
      if (m == 0) { errOn = r.finalErr; vaErrOn = r.maxVaErr; } else { errOff = r.finalErr; vaErrOff = r.maxVaErr; }
      if (m == 0) {
        printf("  learned drag coefficient %.3f (true 0.045, start 0.035)\n", static_cast<double>(nf.out().cdAir));
        CHECK_NEAR(nf.out().cdAir, 0.045f, 0.008f);
      }
    }
    printf("  40 s without VIO (after 160 s with): airspeed error up to %.2f m/s with the model, %.2f without; "
           "position error %.1f m vs %.1f m\n", static_cast<double>(vaErrOn), static_cast<double>(vaErrOff),
           static_cast<double>(errOn), static_cast<double>(errOff));
    CHECK(vaErrOn < 1.0f);
    CHECK(vaErrOn < 0.6f * vaErrOff);
    CHECK(errOn < errOff);
  }
  {
    // No VIO at all, 5 minutes: dead reckoning only, then with FTM ranges
    // (1 Hz, 0.8 s late, +1 m bias) finding the dongle from scratch, then
    // with RSSI only (dongle given: RSSI alone cannot find it), then FTM
    // with the dongle given.
    float res[4];
    const int opts[4] = {2, 2 | 4 | 16, 2 | 8 | 32, 2 | 4 | 16 | 32};
    for (int c = 0; c < 4; ++c) {
      AirSim sim;
      NavFilter nf;
      const AirRun r = runAir(sim, nf, 300.0f, opts[c], 0.0f);
      res[c] = fmaxf(fmaxf(r.errAt[1], r.errAt[2]), fmaxf(r.errAt[3], r.errAt[4]));
      printf("    case %d: worst error per minute %.0f %.0f %.0f %.0f %.0f m, wind %.1f %.1f\n", c,
             static_cast<double>(r.errAt[0]), static_cast<double>(r.errAt[1]), static_cast<double>(r.errAt[2]),
             static_cast<double>(r.errAt[3]), static_cast<double>(r.errAt[4]), static_cast<double>(nf.out().wN),
             static_cast<double>(nf.out().wE));
      if (c == 1 || c == 3) CHECK(nf.out().rangeSrc == 1 && nf.out().rangeAgeMs < 2000u);
      if (c == 1) CHECK(nf.out().dlState == DL_LOCKED);
      if (c == 2) CHECK(nf.out().rangeSrc == 2);
    }
    printf("  5 min without VIO, worst position error after the first minute (wind learned): dead reckoning %.0f m, "
           "FTM finding the dongle %.1f m, FTM dongle given %.1f m, RSSI (dongle given) %.0f m\n",
           static_cast<double>(res[0]), static_cast<double>(res[1]), static_cast<double>(res[3]),
           static_cast<double>(res[2]));
    CHECK(res[1] < 40.0f);
    CHECK(res[1] < 0.05f * res[0]);
    CHECK(res[3] < 30.0f);
    CHECK(res[2] < 0.15f * res[0]);
  }
  {
    // A range far from the estimate (dead reckoning gone wrong) is not
    // rejected for ever: the position follows it.
    AirSim sim;
    NavFilter nf;
    runAir(sim, nf, 20.0f, 2 | 32, 0.0f);
    NavInputs in;
    memset(&in, 0, sizeof(in));
    in.armed = in.airborne = true;
    in.heightOk = true;
    in.height = sim.h;
    in.anchorUp = 1.0f;
    in.maxPosSd = 1000.0f;
    in.timeoutMs = 500.0f;
    const float truth = sqrtf(sim.pN * sim.pN + sim.pE * sim.pE);
    for (int i = 0; i < 6; ++i) {
      in.nowUs = static_cast<uint32_t>((sim.t + 0.02f * (i + 1)) * 1e6f);
      in.heading = sim.hdg;
      RangeMeas m;
      memset(&m, 0, sizeof(m));
      m.kind = 1;
      m.t_us = in.nowUs;
      m.range = truth + 120.0f;  // 120 m further out than the filter thinks
      m.sd = 1.0f;
      nf.addRange(m);
      nf.step(in);
    }
    const float r = sqrtf(sqf(nf.out().pN) + sqf(nf.out().pE));
    printf("  ranges 120 m further out than the estimate: %u rejected, estimate now %.0f m out (range said %.0f)\n",
           static_cast<unsigned>(nf.out().rangeRejects), static_cast<double>(r), static_cast<double>(truth + 120.0f));
    CHECK(fabsf(r - (truth + 120.0f)) < 40.0f);
  }
}

// The dongle is found from scratch on every flight (no saved position).
static void testDongleColdStart() {
  printf("Ground dongle found from scratch: ring, candidates, mirror image, link-loss bounds, re-check\n");
  // Ground ring, then flights with VIO: the dongle 100 m from the take-off
  // point in four directions.
  for (int d = 0; d < 4; ++d) {
    const float th = 0.6f + 1.5708f * d;
    gDlN = 100.0f * cosf(th);
    gDlE = 100.0f * sinf(th);
    NavFilter nf;
    NavInputs in;
    memset(&in, 0, sizeof(in));
    in.anchorUp = 1.0f;
    in.heightOk = true;
    in.still = true;
    in.maxPosSd = 1000.0f;
    in.timeoutMs = 500.0f;
    // 20 s disarmed and still: ground FTM every 4 s, ground reflections
    // making it +1.5 m long.
    for (int i = 0; i < 1000; ++i) {
      in.nowUs = static_cast<uint32_t>(i * 20000u);
      if (i % 200 == 100) {
        RangeMeas m;
        memset(&m, 0, sizeof(m));
        m.kind = 1;
        m.t_us = in.nowUs - 2000000u;
        m.range = sqrtf(100.0f * 100.0f + 1.0f) + 1.5f;
        m.sd = 0.4f;
        nf.addRange(m);
      }
      nf.step(in);
    }
    CHECK(nf.out().dlState == DL_GROUND && fabsf(nf.out().dlR0 - 101.5f) < 0.5f);
    AirSim sim;
    sim.t = 20.0f;
    // Armed: runAir starts in the air; the ring seeds at the first step.
    const AirRun r = runAir(sim, nf, 140.0f, 1 | 2 | 4, 1e9f);
    const NavOutput& o = nf.out();
    const float aErr = sqrtf(sqf(o.dlN - gDlN) + sqf(o.dlE - gDlE));
    printf("  dongle at %3.0f deg, 100 m: %s, dongle error %.1f m, ring %.1f m, position error at the end %.1f m\n",
           static_cast<double>(th * 57.3f), o.dlState == DL_LOCKED ? "located" : "NOT located",
           static_cast<double>(aErr), static_cast<double>(o.dlR0), static_cast<double>(r.finalErr));
    CHECK(o.dlState == DL_LOCKED);
    // (Under 3 m before Dec 25: the camera's speeds now count for less, which
    // flights in gusts need and this calm model does not.)
    CHECK(aErr < 8.0f);
    CHECK(r.finalErr < 8.0f);
  }
  {
    // One long straight leg: the same ranges fit a dongle on either side,
    // so it must not lock; then the racetrack (turns) resolves it.
    gDlN = 60.0f;
    gDlE = 80.0f;
    AirSim sim;
    NavFilter nf;
    runAir(sim, nf, 40.0f, 1 | 2 | 4 | 64, 1e9f);
    const NavOutput& o = nf.out();
    printf("  straight leg, 40 s: state %d, %d clusters, leading %.0f %%\n", o.dlState, o.dlClusters,
           static_cast<double>(o.dlLeadW * 100.0f));
    CHECK(o.dlState == DL_ACQUIRE);
    CHECK(o.dlClusters >= 2 || o.dlLeadW < 0.97f);
    AirSim sim2;
    NavFilter nf2;
    runAir(sim2, nf2, 90.0f, 1 | 2 | 4, 1e9f);
    const float aErr = sqrtf(sqf(nf2.out().dlN - gDlN) + sqf(nf2.out().dlE - gDlE));
    printf("  with turns, 90 s: %s, dongle error %.1f m\n", nf2.out().dlState == DL_LOCKED ? "located" : "NOT located",
           static_cast<double>(aErr));
    CHECK(nf2.out().dlState == DL_LOCKED && aErr < 6.0f);
  }
  {
    // Link-loss lower bounds and weak RSSI before the lock: weights only,
    // capped; they never lock and never leave a single wrong candidate.
    gDlN = -50.0f;
    gDlE = 30.0f;
    AirSim sim;
    NavFilter nf;
    runAir(sim, nf, 10.0f, 1 | 2 | 4 | 64, 1e9f);
    const int before = nf.out().dlCands;
    NavInputs in;
    memset(&in, 0, sizeof(in));
    in.armed = in.airborne = true;
    in.heightOk = true;
    in.height = sim.h;
    in.anchorUp = 1.0f;
    in.maxPosSd = 1000.0f;
    in.timeoutMs = 500.0f;
    in.heading = sim.hdg;
    in.rssiP0 = -40.0f;
    in.rssiExp = 2.2f;
    for (int i = 0; i < 300; ++i) {
      in.nowUs = static_cast<uint32_t>((sim.t + 0.02f * (i + 1)) * 1e6f);
      if (i % 25 == 0) {
        RangeMeas m;
        memset(&m, 0, sizeof(m));
        m.kind = 3;  // link lost: "at least 400 m" (wrong: it is much closer)
        m.t_us = in.nowUs;
        m.range = 400.0f;
        nf.addRange(m);
      }
      nf.step(in);
    }
    printf("  12 link-loss bounds before the lock: %d candidates before, %d after, state %d\n", before,
           nf.out().dlCands, nf.out().dlState);
    CHECK(nf.out().dlState == DL_ACQUIRE);
    CHECK(nf.out().dlCands >= 2);
  }
  {
    // Reflections: 10 % of sessions 10 m too long. Still found.
    gDlN = 70.0f;
    gDlE = -70.0f;
    AirSim sim;
    NavFilter nf;
    runAir(sim, nf, 120.0f, 1 | 2 | 4 | 128, 1e9f);
    const float aErr = sqrtf(sqf(nf.out().dlN - gDlN) + sqf(nf.out().dlE - gDlE));
    printf("  10 %% of sessions 10 m long: %s, dongle error %.1f m\n",
           nf.out().dlState == DL_LOCKED ? "located" : "NOT located", static_cast<double>(aErr));
    CHECK(nf.out().dlState == DL_LOCKED && aErr < 8.0f);
  }
  {
    // A wrong lock (the mirror image of the truth): the ranges keep
    // disagreeing, the lock is re-opened and the dongle found again.
    gDlN = 80.0f;
    gDlE = 40.0f;
    AirSim sim;
    NavFilter nf;
    nf.setDongleForTest(-40.0f, 60.0f, 3.0f);  // wrong place, sure of it
    runAir(sim, nf, 200.0f, 1 | 2 | 4, 1e9f);
    const float aErr = sqrtf(sqf(nf.out().dlN - gDlN) + sqf(nf.out().dlE - gDlE));
    printf("  started with a wrong lock 100 m off: %d re-check(s), now %s, dongle error %.1f m\n",
           nf.out().dlRechecks, nf.out().dlState == DL_LOCKED ? "located" : "acquiring", static_cast<double>(aErr));
    CHECK(nf.out().dlRechecks >= 1);
    CHECK(nf.out().dlMoves >= 1);
    CHECK(nf.out().dlState == DL_LOCKED && aErr < 8.0f);
  }
  {
    // The lock is right and the plane's own path slips by 20 m (VIO does not
    // see it): the lock is checked, kept, and the plane is corrected.
    gDlN = 80.0f;
    gDlE = 40.0f;
    int checks = 0;
    for (int c = 0; c < 4; ++c) {
      AirSim sim;
      sim.seed = 777 + 31 * c;
      sim.slipAt = 100.0f + 7.0f * c;
      sim.slipN = (c & 1) ? 14.0f : -14.0f;
      sim.slipE = (c & 2) ? 14.0f : -14.0f;
      NavFilter nf;
      const AirRun res = runAir(sim, nf, 220.0f, 1 | 2 | 4, 1e9f);
      (void)res;
      const NavOutput& o = nf.out();
      const float rel = sqrtf(sqf((o.pN - o.dlN) - (sim.pN - gDlN)) + sqf((o.pE - o.dlE) - (sim.pE - gDlE)));
      printf("  plane's path slipped 20 m: %d check(s), %d move(s), %s, %.1f m off as seen from the dongle\n", o.dlRechecks,
             o.dlMoves, o.dlCheck ? "still checking" : "done", static_cast<double>(rel));
      checks += o.dlRechecks;
      CHECK(o.dlState == DL_LOCKED && o.dlMoves == 0 && !o.dlCheck);
      CHECK(rel < 10.0f);
    }
    CHECK(checks >= 1);  // (a slip along the line to the dongle is taken up by the ranges alone)
  }
  {
    // Ground ring: ranges taken while the plane is carried are dropped, and
    // carrying it clears the ring.
    NavFilter nf;
    NavInputs in;
    memset(&in, 0, sizeof(in));
    in.anchorUp = 1.0f;
    in.maxPosSd = 1000.0f;
    in.timeoutMs = 500.0f;
    in.still = true;
    for (int i = 0; i < 600; ++i) {
      in.nowUs = static_cast<uint32_t>(i * 20000u);
      in.still = !(i >= 200 && i < 300);  // carried from 4 to 6 s
      if (i % 50 == 25) {
        RangeMeas m;
        memset(&m, 0, sizeof(m));
        m.kind = 1;
        m.t_us = in.nowUs - 1000000u;
        m.range = (i < 300) ? 40.0f : 25.0f;  // 40 m where it sat, 25 m where it was put down
        m.sd = 0.4f;
        nf.addRange(m);
      }
      nf.step(in);
    }
    printf("  carried 15 m: ring %.1f m (25 m where it now sits)\n", static_cast<double>(nf.out().dlR0));
    CHECK(fabsf(nf.out().dlR0 - sqrtf(25.0f * 25.0f - 1.0f)) < 0.5f);
  }
  gDlN = gDlE = 0.0f;
}

// Covariance stays a valid covariance over a long flight in float.
static bool choleskyOk(const NavFilter& nf) {
  const int N = NavFilter::N;
  double L[N][N] = {{0}};
  for (int i = 0; i < N; ++i)
    for (int j = 0; j <= i; ++j) {
      double acc = nf.cov(i, j);
      for (int k = 0; k < j; ++k) acc -= L[i][k] * L[j][k];
      if (i == j) {
        if (!(acc > 0.0)) return false;
        L[i][i] = sqrt(acc);
      } else {
        L[i][j] = acc / L[j][j];
      }
    }
  return true;
}

static void testNavCovarianceLongFlight() {
  printf("Navigation filter: covariance over a one-hour flight\n");
  for (int cfg = 0; cfg < 2; ++cfg) {
    NavFilter nf;
    nf.reset();
    NavSim sim;
    int mode = 0;
    // cfg 0: VIO + pitot + barometer; cfg 1: VIO only (scale frozen).
    const float maxErr = runCircuit(sim, nf, 3600.0f, true, cfg == 0, cfg == 0, 0.0f, &mode);
    bool sym = true, finite = true;
    for (int i = 0; i < NavFilter::N; ++i)
      for (int j = 0; j < NavFilter::N; ++j) {
        if (nf.cov(i, j) != nf.cov(j, i)) sym = false;
        if (!isfinite(nf.cov(i, j))) finite = false;
      }
    CHECK(sym);
    CHECK(finite);
    CHECK(choleskyOk(nf));
    CHECK(mode == NAV_VIO || mode == NAV_LOST);  // sd passes 30 m after ~40 min: by design
    CHECK(maxErr < 40.0f);
    printf("  %s: max position error %.1f m over 1 h, sd %.1f m\n", cfg ? "VIO only" : "VIO + pitot + baro",
           static_cast<double>(maxErr), static_cast<double>(nf.out().posSd));
  }
}

// The rangefinder paused on purpose (high in cruise) is not a failure; a
// rangefinder that does not come back after the pause is.
// Telemetry airtime and the adaptive NAV rate.
static void testNavRate() {
  printf("Adaptive NAV rate (airtime budget)\n");
  using radio::AirtimeMeter;
  CHECK_NEAR(radio::frameAirtimeMs(110, false), 0.2f + 880.0f / 6500.0f, 1e-4f);
  CHECK(radio::frameAirtimeMs(110, true) < radio::frameAirtimeMs(110, false));
  AirtimeMeter m;
  for (int i = 0; i < 10; ++i) m.onFrame(1000u + i * 100u, 100, i % 2 == 0, false);
  const float one = radio::frameAirtimeMs(100, false);
  CHECK_NEAR(m.pct(1950u, false), 10.0f * one / 10.0f, 0.01f);   // ms per s -> %
  CHECK_NEAR(m.pct(1950u, true), 5.0f * one / 10.0f, 0.01f);
  CHECK(m.pct(4000u, false) == 0.0f);                              // a second later: gone
  const float nav = m.navFrameMs();
  CHECK(radio::navIntervalMs(radio::TIER_GOOD, tlm::PROFILE_USB, 50.0f, 50.0f, nav, 20.0f) == 100);
  CHECK(radio::navIntervalMs(radio::TIER_GOOD, tlm::PROFILE_RADIO, 3.0f, 5.0f, nav, 20.0f) == 100);   // room: 10 Hz
  CHECK(radio::navIntervalMs(radio::TIER_GOOD, tlm::PROFILE_RADIO, 12.0f, 8.0f, nav, 20.0f) == 500);  // budget full: 2 Hz
  const uint16_t mid = radio::navIntervalMs(radio::TIER_GOOD, tlm::PROFILE_RADIO, 12.0f, 7.9f, nav, 20.0f);
  CHECK(mid > 100 && mid < 500);                                    // 0.1 % spare: in between
  CHECK(radio::navIntervalMs(radio::TIER_WEAK, tlm::PROFILE_RADIO, 1.0f, 1.0f, nav, 20.0f) == 500);
  CHECK(radio::navIntervalMs(radio::TIER_SLIM, tlm::PROFILE_SLIM, 1.0f, 1.0f, nav, 20.0f) == 0);
  CHECK(radio::navIntervalMs(radio::TIER_GOOD, tlm::PROFILE_SAVE, 1.0f, 1.0f, nav, 20.0f) == 0);
  tlm::Scheduler sch;
  sch.setProfile(tlm::PROFILE_RADIO);
  sch.setInterval(tlm::MSG_NAV, 100);
  CHECK(sch.intervalMs(tlm::MSG_NAV) == 100);
  sch.setInterval(tlm::MSG_NAV, 0);
  CHECK(sch.intervalMs(tlm::MSG_NAV) == 100);
  sch.setProfile(tlm::PROFILE_USB);
  CHECK(sch.intervalMs(tlm::MSG_NAV) == 100);
}

// The range log behind the rings on the map: every range is logged with
// where the plane thought it was, and whether the navigation used it.
static void testRangeLog() {
  printf("Range log (rings on the map)\n");
  {
    // On the ground, disarmed and still: FTM goes into the ground ring and
    // is logged as used, centred on the take-off point.
    NavFilter nf;
    NavInputs in;
    memset(&in, 0, sizeof(in));
    in.anchorUp = 1.0f;
    in.maxPosSd = 1000.0f;
    in.timeoutMs = 500.0f;
    in.still = true;
    in.rssiP0 = -40.0f;
    in.rssiExp = 2.2f;
    for (int i = 0; i < 200; ++i) {
      in.nowUs = static_cast<uint32_t>(i * 20000u);
      if (i % 50 == 25) {
        RangeMeas m;
        memset(&m, 0, sizeof(m));
        m.kind = 1;
        m.t_us = in.nowUs;
        m.range = 40.0f;
        m.sd = 0.4f;
        nf.addRange(m);
      }
      nf.step(in);
    }
    RangeRec rec[16];
    const int n = nf.rangeLog(rec, 16);
    CHECK(n == 4);
    CHECK(rec[0].kind == 1 && rec[0].status == REC_USED && rec[0].cN == 0.0f && rec[0].cE == 0.0f);
    CHECK_NEAR(rec[0].r, sqrtf(40.0f * 40.0f - 1.0f), 0.05f);
    CHECK(rec[0].lo < rec[0].r && rec[0].hi > rec[0].r);
    CHECK(static_cast<uint16_t>(rec[0].seq - rec[1].seq) == 1);
  }
  {
    // In the air, finding the dongle: FTM and signal-strength ranges both go
    // to the candidate bank (signal strength only nudges the weights) and are
    // drawn round the plane's estimate. Each FTM ring passes near the true
    // dongle; each signal-strength band holds its range.
    gDlN = -35.0f;
    gDlE = 30.0f;
    AirSim sim;
    NavFilter nf;
    runAir(sim, nf, 45.0f, 1 | 4 | 8, 1e9f);
    RangeRec rec[16];
    const int n = nf.rangeLog(rec, 16);
    int ftm = 0, rssi = 0, bandOk = 0;
    float worst = 0.0f;
    for (int i = 0; i < n; ++i) {
      if (rec[i].kind == 1) {
        ++ftm;
        CHECK(rec[i].status == REC_USED);
        worst = fmaxf(worst, fabsf(sqrtf(sqf(rec[i].cN - gDlN) + sqf(rec[i].cE - gDlE)) - rec[i].r));
      } else if (rec[i].kind == 2) {
        ++rssi;
        CHECK(rec[i].status == REC_USED);
        if (rec[i].lo < rec[i].r && rec[i].r < rec[i].hi) ++bandOk;
      }
    }
    printf("  in the air: %d logged, %d FTM (worst ring %.1f m off the true dongle), %d signal strength\n", n, ftm,
           static_cast<double>(worst), rssi);
    CHECK(ftm >= 3 && worst < 6.0f);
    CHECK(rssi >= 3 && bandOk == rssi);
  }
  {
    // Locked in the wrong place: the ranges that disagree are logged as
    // rejected (shown only with "show rejected ranges").
    gDlN = 80.0f;
    gDlE = 40.0f;
    AirSim sim;
    NavFilter nf;
    nf.setDongleForTest(-40.0f, 60.0f, 3.0f);
    runAir(sim, nf, 12.0f, 1 | 2 | 4, 1e9f);
    RangeRec rec[16];
    const int n = nf.rangeLog(rec, 16);
    int rejected = 0;
    for (int i = 0; i < n; ++i) rejected += rec[i].kind == 1 && rec[i].status == REC_REJECTED;
    printf("  wrong lock: rejected ranges logged: %s\n", rejected ? "yes" : "NO");
    CHECK(rejected > 0);
  }
  gDlN = gDlE = 0.0f;
}

static void testRangePause() {
  printf("Rangefinder pause: no fault while paused, fault if it does not restart\n");
  FlightController fc;
  fc.begin();
  FcSensorFrame f;
  memset(&f, 0, sizeof(f));
  f.imu_ok = f.imu_new = 1;
  f.accel[2] = -9.81f;
  f.baro_ok = 1;
  f.baro_pressure_pa = 101325.0f;
  f.range_ok = 1;
  f.range_in_limits = 1;
  f.range_m = 0.2f;
  f.battery_ok = 1;
  f.battery_v = 12.0f;
  for (int i = 0; i < FC_RC_CHANNELS; ++i) f.rc_us[i] = 1500;
  FcOutputs out;
  uint32_t t = 0;
  auto run = [&](int ms, bool paused, bool samples) {
    for (int k = 0; k < ms / 5; ++k) {
      t += 5000;
      f.baro_new = 1;
      f.range_paused = paused ? 1 : 0;
      f.range_new = samples && (k % 8 == 0) ? 1 : 0;
      fc.update(f, t, out);
    }
  };
  run(2000, false, true);
  CHECK(!(fc.status().faults & FC_FAULT_RANGE));
  run(3000, true, false);  // paused 3 s: no samples, no fault
  CHECK(!(fc.status().faults & FC_FAULT_RANGE));
  run(2000, false, true);  // back, samples flow: still fine
  CHECK(!(fc.status().faults & FC_FAULT_RANGE));
  run(1000, true, false);
  run(1500, false, false); // restarted but silent: failed
  CHECK(fc.status().faults & FC_FAULT_RANGE);
}

static void testLogLine() {
  printf("Flight log line: integer formatting matches printf\n");
  FcStatus s;
  memset(&s, 0, sizeof(s));
  FcOutputs o;
  memset(&o, 0, sizeof(o));
  s.time_ms = 123456;
  s.phase = FC_PHASE_CRUISE;
  o.armed = 1;
  s.roll_deg = -12.34f;
  s.pitch_deg = 3.07f;
  s.yaw_deg = 271.96f;
  s.roll_sp_deg = -15.0f;
  s.pitch_sp_deg = 0.04f;
  s.altitude_m = 25.678f;
  s.altitude_sp_m = 30.0f;
  s.agl_m = -0.004f;
  s.climb_rate_mps = -1.236f;
  s.airspeed_mps = 13.47f;
  s.battery_v = 11.104f;
  s.throttle = 0.555f;
  for (int i = 0; i < 5; ++i) o.servo_us[i] = static_cast<uint16_t>(1000 + 111 * i);
  s.faults = 0x1A2Bu;
  s.loop_dt_ms = 5.004f;
  char a[220], b[220];
  CHECK(tlm::encodeLogLine(a, sizeof(a), s, o) > 0);
  snprintf(b, sizeof(b),
           "%lu,%s,%u,%.1f,%.1f,%.1f,%.1f,%.1f,%.2f,%.1f,%.2f,%.2f,%.1f,%.2f,%.2f,%u,%u,%u,%u,%u,%lX,%.2f",
           static_cast<unsigned long>(s.time_ms), fc::phaseName(s.phase), o.armed, (double)s.roll_deg,
           (double)s.pitch_deg, (double)s.yaw_deg, (double)s.roll_sp_deg, (double)s.pitch_sp_deg,
           (double)s.altitude_m, (double)s.altitude_sp_m, (double)s.agl_m, (double)s.climb_rate_mps,
           (double)s.airspeed_mps, (double)s.battery_v, (double)s.throttle, o.servo_us[0], o.servo_us[1],
           o.servo_us[2], o.servo_us[3], o.servo_us[4], static_cast<unsigned long>(s.faults),
           (double)s.loop_dt_ms);
  // printf prints -0.00 for -0.004; the frame writer prints 0.00 (same value).
  char* neg0 = strstr(b, ",-0.00,");
  if (neg0) memmove(neg0 + 1, neg0 + 2, strlen(neg0 + 2) + 1);
  CHECK(strcmp(a, b) == 0);
  if (strcmp(a, b) != 0) printf("  got  %s\n  want %s\n", a, b);
  CHECK(tlm::encodeLogEvent(a, sizeof(a), 5000, "BATTERY LOW", nullptr, 10.5f) > 0);
  CHECK(strcmp(a, "#EVENT,5000,BATTERY LOW 10.500") == 0);
  CHECK(tlm::encodeLogEvent(a, sizeof(a), 7, "PHASE", "CRUISE", 0.0f) > 0);
  CHECK(strcmp(a, "#EVENT,7,PHASE CRUISE") == 0);
  // Header and line have the same number of columns.
  int cols = 1, colsH = 1;
  tlm::encodeLogLine(a, sizeof(a), s, o);
  for (const char* p = a; *p; ++p) cols += *p == ',';
  for (const char* p = tlm::kLogHeader; *p; ++p) colsH += *p == ',';
  CHECK(cols == colsH);
}

static void testPiState() {
  printf("Pi state: camera on only from arming to disarm; NAV/PI frames fit\n");
  {
    FcStatus st;
    memset(&st, 0, sizeof(st));
    st.time_ms = 4000000000u;
    NavOutput nv;
    memset(&nv, 0, sizeof(nv));
    nv.mode = 3; nv.pN = -99999.9f; nv.pE = -99999.9f; nv.vN = -99.9f; nv.vE = -99.9f;
    nv.wN = -99.9f; nv.wE = -99.9f; nv.va = -99.9f; nv.a = -3.14f; nv.s = -9.999f; nv.posSd = 99999.0f;
    nv.height = -9999.9f; nv.heightOk = true; nv.features = 65535; nv.vioStatus = 4; nv.vioAgeMs = 0xFFFFFFFFu;
    nv.rejects = 65535;
    char buf[tlm::kMaxLine];
    CHECK(tlm::encodeNav(buf, sizeof(buf), st, nv) > 0);
    pilink::Health h = {100, -128, 65535, 65535, 65535, 255, 255, 255, 255, 65535, 65535, 65535};
    CHECK(tlm::encodePi(buf, sizeof(buf), st, h, true, 2) > 0);
  }
  FlightController fc;
  fc.begin();
  pilink::State st;
  fc.piState(&st);
  CHECK(st.vio_req == pilink::VIO_STANDBY);
  CHECK(!fc.piAlive());
  fc.params().vio_enable = 0.0f;
  fc.piState(&st);
  CHECK(st.vio_req == pilink::VIO_OFF);
  fc.params().vio_enable = 1.0f;
  fc.params().vio_quality = 1.0f;
  fc.piState(&st);
  CHECK(st.quality == 1);
  fc.params().vio_quality = 0.0f;
  fc.piState(&st);
  CHECK(st.quality == 0);
}

// ---- Radio link: quality tiers, slim telemetry, FTM decisions ---------------
static void testRadioLink() {
  printf("Radio link: signal median, quality tiers, slim telemetry, FTM settings\n");
  using namespace radio;
  {
    RssiMedian m;
    CHECK(m.median(0) == 127);
    const int8_t v[] = {-60, -61, -95, -59, -62};  // one bad packet
    for (int i = 0; i < 5; ++i) m.add(v[i], 100u * i);
    CHECK(m.median(500) == -61);
    CHECK(m.median(5000, 3000) == 127);  // all older than the window
  }
  {
    LinkQuality q;
    CHECK(q.update(0) == TIER_LOST);
    uint32_t t = 0, seq = 0;
    // Strong signal, every heartbeat: GOOD after the 3 s hold.
    for (; t < 4000; t += 100) { q.onRx(t, -55); q.onHeartbeat(t, seq++); q.update(t); }
    CHECK(q.tier() == TIER_GOOD && !q.longRange());
    // Signal falls to -80: WEAK at once.
    for (int i = 0; i < 15; ++i, t += 100) { q.onRx(t, -80); q.onHeartbeat(t, seq++); q.update(t); }
    CHECK(q.tier() == TIER_WEAK);
    // Half the heartbeats lost at -88: SLIM, then long-range mode after 2 s.
    for (int i = 0; i < 40; ++i, t += 100) {
      seq += 2;
      if (i % 2 == 0) { q.onRx(t, -88); q.onHeartbeat(t, seq); }
      q.update(t);
    }
    CHECK(q.tier() == TIER_SLIM && q.loss() > 0.35f && q.longRange());
    // Nothing for 1 s: LOST.
    t += 1100;
    CHECK(q.update(t) == TIER_LOST);
    // Back strong: not GOOD before 3 s, long range off after 5 s.
    for (int i = 0; i < 25; ++i, t += 100) { q.onRx(t, -55); q.onHeartbeat(t, seq++); q.update(t); }
    CHECK(q.tier() != TIER_GOOD);
    for (int i = 0; i < 60; ++i, t += 100) { q.onRx(t, -55); q.onHeartbeat(t, seq++); q.update(t); }
    CHECK(q.tier() == TIER_GOOD && !q.longRange());
    CHECK(profileFor(TIER_GOOD, tlm::PROFILE_USB, false) == tlm::PROFILE_USB);
    CHECK(profileFor(TIER_WEAK, tlm::PROFILE_USB, false) == tlm::PROFILE_RADIO);
    CHECK(profileFor(TIER_SLIM, tlm::PROFILE_USB, false) == tlm::PROFILE_SLIM);
    CHECK(profileFor(TIER_LOST, tlm::PROFILE_RADIO, true) == tlm::PROFILE_SLIM);
  }
  {
    // Slim profile: only SYS, ATT, ALT, NAV and LNK are ever due.
    tlm::Scheduler sch;
    sch.setProfile(tlm::PROFILE_SLIM);
    int seen[tlm::MSG_COUNT] = {0};
    for (uint32_t ms = 0; ms < 10000; ms += 10) {
      const int id = sch.due(ms);
      if (id >= 0) { ++seen[id]; sch.sent(id, ms); }
    }
    CHECK(seen[tlm::MSG_ATT] >= 35 && seen[tlm::MSG_SYS] >= 9 && seen[tlm::MSG_LNK] >= 9);
    CHECK(seen[tlm::MSG_IMU] == 0 && seen[tlm::MSG_OUT] == 0 && seen[tlm::MSG_SEN] == 0);
    char buf[tlm::kMaxLine];
    FcStatus st;
    memset(&st, 0, sizeof(st));
    tlm::LnkInfo li;
    memset(&li, 0, sizeof(li));
    li.tier = 1; li.rssi = -78; li.ftmRun = 1; li.ftmFrames = 32; li.ftmPeriodMs = 200; li.range = 84.5f;
    li.ftmScatter = NAN;
    const size_t n = tlm::encodeLnk(buf, sizeof(buf), st, li);
    CHECK(n > 0 && strncmp(buf, "$LNK,0,1,-78,", 13) == 0);
    // Every field at its widest still fits one line.
    st.time_ms = 4000000000u;
    li.tier = 3; li.rssi = -100; li.lossPct = 100.0f; li.longRange = 1; li.ftmFrames = 64; li.ftmPeriodMs = 2000;
    li.ftmReason = 15; li.ftmValidPct = 100.0f; li.ftmScatter = 12.75f; li.range = 1234.5f; li.rangeSrc = 3;
    li.rangeAgeMs = 99999; li.bw = 40; li.bwReason = 12; li.bwSwitching = 1; li.dlState = 3; li.dlN = -1234.5f;
    li.dlE = -1234.5f; li.dlSd = 123.4f; li.dlR0 = 150.5f; li.dlCands = 24; li.dlClusters = 12; li.dlLeadPct = 100.0f;
    li.dlRechecks = 12; li.reach = 1000.0f; li.reachRange = 1234.0f; li.reachState = 3;
    li.dlCheck = 1;
    CHECK(tlm::encodeLnk(buf, sizeof(buf), st, li) > 0);
  }
  {
    FtmController f;
    FtmContext c;
    memset(&c, 0, sizeof(c));
    c.mode = 1;
    c.airtimePct = 3.0f;
    c.connected = true;
    c.armed = true;
    c.tier = TIER_GOOD;
    c.posSd = 20.0f;
    c.horiz = 80.0f;
    c.height = 10.0f;
    // Dead reckoning: freshest data, most frames inside the 3 % budget.
    FtmChoice a = f.next(c);
    CHECK(a.run && a.period100ms == 2 && a.frames == 32 && a.airtimePct <= 3.0f);
    CHECK(a.reason == FTM_R_NEED_HIGH);
    // VIO tracking well: the change needs two decisions in a row, then
    // slower and fewer frames.
    c.vioOk = true;
    c.posSd = 2.0f;
    FtmChoice b = f.next(c);
    CHECK(b.frames == 32 && b.period100ms == 2);
    b = f.next(c);
    CHECK(b.frames == 16 && b.period100ms == 5 && b.reason == FTM_R_NEED_LOW);
    // Weak link: 1 % at once.
    c.vioOk = false;
    c.posSd = 20.0f;
    c.tier = TIER_WEAK;
    b = f.next(c);
    CHECK(b.run && b.airtimePct <= 1.0f && b.reason == FTM_R_WEAK);
    // Slim link, long range or a command waiting: no FTM.
    c.tier = TIER_SLIM;
    CHECK(!f.next(c).run);
    c.tier = TIER_GOOD;
    c.cmdPending = true;
    CHECK(f.next(c).reason == FTM_R_COMMAND && !f.last().run);
    c.cmdPending = false;
    // Overhead: slowest.
    c.horiz = 4.0f;
    f.next(c);
    b = f.next(c);
    CHECK(b.period100ms == 10 && b.reason == FTM_R_OVERHEAD);
    c.horiz = 80.0f;
    // Many invalid frames: 64 frames when the budget allows it.
    c.airtimePct = 8.0f;
    for (int i = 0; i < 6; ++i) f.report(1000, true, 32, 12, 1600, 2.0f, 0);
    f.next(c);
    b = f.next(c);
    CHECK(b.frames == 64 && b.reason == FTM_R_QUALITY);
    // Three failures in a row: back off 5 s.
    f.report(2000, false, 64, 0, 0, NAN, 0);
    f.report(2100, false, 64, 0, 0, NAN, 0);
    f.report(2200, false, 64, 0, 0, NAN, 0);
    c.nowMs = 3000;
    CHECK(f.next(c).reason == FTM_R_BACKOFF);
    c.nowMs = 7300;
    CHECK(f.next(c).run);
    // Fixed settings are taken as given.
    c.mode = 2;
    c.fixedFrames = 24;
    c.fixedPeriodMs = 300;
    b = f.next(c);
    CHECK(b.frames == 24 && b.period100ms == 3 && b.reason == FTM_R_FIXED);
    // The session length is learned from the reports: 32 frames at 200 ms
    // modelled 1.6 s; sessions taking 0.8 s halve the estimate.
    FtmController g;
    c.mode = 1;
    c.airtimePct = 3.0f;
    g.next(c);
    for (int i = 0; i < 20; ++i) g.report(100, true, 32, 28, 800, 1.5f, 0);
    CHECK(g.sessionMs(32, 2) < 1000 && g.sessionMs(32, 2) > 700);
    const FtmRange r = ftmToRange(1000, 2600, 8450.0f, 25, 2.0f);
    CHECK(r.tMidMs == 1800 && fabsf(r.range - 84.5f) < 1e-3f && fabsf(r.sd - 0.4f) < 1e-3f);
  }
  {
    printf("Radio: FTM per-frame spread, session limit, power saving\n");
    // 32 frames in 8 bursts, 2 m of noise: the same spread standing still
    // and flying past at 15 m/s, with 3 frames off by a reflection too.
    float t[64], d0[64], d1[64], d2[64];
    uint32_t seed = 7;
    float sum0 = 0.0f, sum1 = 0.0f, sum2 = 0.0f;
    const int runs = 200;
    for (int k = 0; k < runs; ++k) {
      for (int i = 0; i < 32; ++i) {
        float g = 0.0f;
        for (int j = 0; j < 12; ++j) { seed = seed * 1664525u + 1013904223u; g += (seed >> 8) / 16777216.0f; }
        t[i] = 0.2f * (i / 4);
        d0[i] = 80.0f + 2.0f * (g - 6.0f);
        d1[i] = d0[i] + 15.0f * t[i];
        d2[i] = d1[i] + (i % 11 == 5 ? 20.0f : 0.0f);
      }
      sum0 += ftmFrameSpread(t, d0, 32) / runs;
      sum1 += ftmFrameSpread(t, d1, 32) / runs;
      sum2 += ftmFrameSpread(t, d2, 32) / runs;
    }
    CHECK(fabsf(sum0 - 2.0f) < 0.3f);
    CHECK(fabsf(sum1 - sum0) < 0.05f);
    CHECK(fabsf(sum2 - sum0) < 0.5f);
    CHECK(!(ftmFrameSpread(t, d0, 5) == ftmFrameSpread(t, d0, 5)));  // too few: unknown
    for (int i = 0; i < 16; ++i) { t[i] = 1.0f; d0[i] = 50.0f; }
    CHECK(ftmFrameSpread(t, d0, 16) < 0.01f);  // no time base, no noise
    // One session at a time; given up at its limit; a late report is dropped.
    FtmSession s;
    CHECK(s.canStart(0) && !s.finish());
    s.start(1000, 5000);
    CHECK(s.running() && !s.canStart(1100) && !s.expired(6000));
    CHECK(s.finish() && s.canStart(6000));
    s.start(7000, 5000);
    CHECK(s.expired(12001) && !s.running() && !s.expired(12002));
    CHECK(!s.finish());                              // the late report
    CHECK(!s.canStart(12500) && s.canStart(13001));  // quiet, then the next one
    s.start(0xFFFFFF00u, 5000);                      // across the clock's wrap
    CHECK(!s.expired(100) && s.expired(5000));
    // Limit: twice the expected length, at least 5 s.
    FtmController f;
    FtmContext c;
    memset(&c, 0, sizeof(c));
    c.mode = 1;
    c.airtimePct = 3.0f;
    c.connected = c.armed = c.acquire = c.powerSave = true;
    c.acqPeriod100ms = 3;
    c.tier = TIER_GOOD;
    c.posSd = 20.0f;
    c.horiz = -1.0f;
    c.height = 10.0f;
    // Power saving leaves the search alone, and slows the rest.
    FtmChoice a = f.next(c);
    CHECK(a.frames == 16 && a.period100ms == 3 && a.reason == FTM_R_ACQUIRE && f.timeoutMs() == 5000);
    c.acquire = false;
    a = f.next(c);
    CHECK(a.period100ms >= 5 && a.airtimePct <= 1.0f && a.reason == FTM_R_SAVE);
    FtmController g;
    c.armed = c.powerSave = false;
    g.next(c);  // ground ring: 64 frames, 500 ms, 4 s
    CHECK(g.timeoutMs() == 8000);
  }
  {
    // Acquire (bearing to the dongle unresolved): 16 frames every 200 ms.
    // On the ground: 64 frames at 500 ms for the ring. Width changing: none.
    FtmController f;
    FtmContext c;
    memset(&c, 0, sizeof(c));
    c.mode = 1;
    c.airtimePct = 3.0f;
    c.connected = true;
    c.armed = true;
    c.tier = TIER_GOOD;
    c.vioOk = true;
    c.posSd = 2.0f;
    c.horiz = -1.0f;
    c.height = 30.0f;
    c.acquire = true;
    FtmChoice a = f.next(c);
    CHECK(a.run && a.frames == 16 && a.period100ms == 2 && a.reason == FTM_R_ACQUIRE);
    FtmController g;
    c.armed = false;
    c.acquire = false;
    a = g.next(c);
    CHECK(a.run && a.frames == 64 && a.period100ms == 5 && a.reason == FTM_R_GROUND && a.airtimePct <= 0.5f);
    c.armed = true;
    c.bwPause = true;
    CHECK(!g.next(c).run && g.last().reason == FTM_R_BWSWITCH);
  }
  {
    printf("Radio: 20/40 MHz channel width\n");
    BandwidthController b;
    FtmController f;
    BwContext c;
    memset(&c, 0, sizeof(c));
    c.mode = 1;
    c.tier = TIER_GOOD;
    c.rssi = -60;
    c.loss = 0.0f;
    c.connected = true;
    // Not before three FTM sessions at 20 MHz (the comparison base).
    c.nowMs = 1000;
    for (int i = 0; i < 12; ++i) { c.nowMs += 1000; CHECK(b.update(c, f) == -1); }
    CHECK(b.reason() == BW_R_WAIT);
    for (int i = 0; i < 3; ++i) f.report(500u + 100u * i, true, 16, 15, 800, 1.5f, 0);
    // Strong link: 40 MHz only after 10 s of it.
    BandwidthController b2;
    b = b2;
    c.nowMs = 1000;
    CHECK(b.update(c, f) == -1);
    c.nowMs = 10500;
    CHECK(b.update(c, f) == -1 && b.reason() == BW_R_WAIT);
    c.nowMs = 11100;
    CHECK(b.update(c, f) == BW_40 && b.switching() && b.pauseFtm(11100));
    // The dongle answers; FTM waits a further second.
    b.onAck(11400, BW_40);
    CHECK(b.bw() == BW_40 && b.pauseFtm(12000) && !b.pauseFtm(12500));
    CHECK(b.tainted(11000, 11300) && b.tainted(12300, 13000) && !b.tainted(12500, 14000));
    // Within 7 s of the change, loss from the change itself does not count ...
    c.loss = 0.4f;
    c.nowMs = 13000;
    CHECK(b.update(c, f) == -1 && b.bw() == BW_40);
    c.loss = 0.0f;
    // Signal falls below -72 dBm: back to 20 MHz at once.
    c.nowMs = 20000;
    b.update(c, f);
    c.rssi = -74;
    c.nowMs = 20100;
    CHECK(b.update(c, f) == BW_20 && b.reason() == BW_R_WEAK);
    b.onAck(20300, BW_20);
    CHECK(b.bw() == BW_20 && b.fallbacks() == 1);
    // Strong again: not before the back-off (30 s) ...
    c.rssi = -60;
    for (uint32_t t = 21000; t < 50000; t += 500) {
      c.nowMs = t;
      CHECK(b.update(c, f) == -1);
    }
    // ... then after another 10 s of strong link.
    int got = -1;
    for (uint32_t t = 50000; t < 65000 && got < 0; t += 500) {
      c.nowMs = t;
      got = b.update(c, f);
    }
    CHECK(got == BW_40);
    // No answer: back to 20 with a longer back-off.
    c.nowMs += 2100;
    CHECK(b.update(c, f) == BW_20 && b.reason() == BW_R_NOACK && b.bw() == BW_20);
    // Hand-flown: never switch up.
    BandwidthController h;
    c.handFlown = true;
    for (uint32_t t = 0; t < 30000; t += 500) {
      c.nowMs = t;
      CHECK(h.update(c, f) == -1);
    }
    CHECK(h.reason() == BW_R_MANUAL);
    c.handFlown = false;
    // FTM worse at 40 MHz than at 20 (mode 1): back to 20 and held there.
    BandwidthController q;
    FtmController f2;
    {
      // A failed session counts against the width it was flown at only.
      FtmController fw;
      for (int i = 0; i < 6; ++i) fw.report(100, true, 32, 28, 1600, 1.0f, 0);
      const float before = fw.validFracBw(0);
      for (int i = 0; i < 6; ++i) fw.report(200, false, 32, 0, 0, NAN, 1);
      CHECK(fw.validFracBw(0) == before && fw.validFracBw(1) < 0.5f);
    }
    for (int i = 0; i < 4; ++i) f2.report(100, true, 32, 28, 1600, 1.0f, 0);
    for (int i = 0; i < 4; ++i) f2.report(100, true, 32, 28, 1600, 2.0f, 1);
    for (uint32_t t = 0; t < 20000; t += 500) {
      c.nowMs = t;
      CHECK(q.update(c, f2) == -1);  // never goes up: 40 MHz known worse
    }
    // Mode 2 ignores FTM quality.
    c.mode = 2;
    got = -1;
    for (uint32_t t = 20000; t < 40000 && got < 0; t += 500) {
      c.nowMs = t;
      got = q.update(c, f2);
    }
    CHECK(got == BW_40);
    // Long-range mode or a weaker tier: 20 MHz.
    q.onAck(c.nowMs + 100, BW_40);
    c.nowMs += 1500;
    q.update(c, f2);
    c.longRange = true;
    c.nowMs += 100;
    CHECK(q.update(c, f2) == BW_20 && q.reason() == BW_R_LINK);
  }
}

// FTM reach learned in flight (ftm_reach.h): three countable failures in a
// row shrink it to 1.1 x the last good range (never under 40 m); successes
// beyond 90 % grow it 10 % at a time up to the setting; "out" after 5 s
// without a success while sessions fail.
static void testFtmReach() {
  printf("FTM reach\n");
  FtmReach r;
  r.reset(150.0f);
  CHECK(!r.out(10000) && !r.any);
  r.session(1000, true, 80.0f, true, 150.0f);
  CHECK(r.any && r.reach == 150.0f);
  CHECK(!r.session(1200, false, 0, true, 150.0f) && !r.session(1400, false, 0, true, 150.0f));
  CHECK(r.session(1600, false, 0, true, 150.0f));  // third in a row
  CHECK(fabsf(r.reach - 88.0f) < 0.01f);
  CHECK(!r.out(5000) && r.out(6100));               // 5 s without a success
  // Failures that are not about distance (link down) do not count.
  FtmReach q;
  q.reset(150.0f);
  q.session(0, true, 100.0f, true, 150.0f);
  for (int i = 0; i < 5; ++i) q.session(100 + i, false, 0, false, 150.0f);
  CHECK(q.reach == 150.0f && !q.out(20000));
  // A success in between resets the count.
  q.session(200, false, 0, true, 150.0f);
  q.session(300, false, 0, true, 150.0f);
  q.session(400, true, 100.0f, true, 150.0f);
  q.session(500, false, 0, true, 150.0f);
  CHECK(q.reach == 150.0f);
  // Grows back 10 % per success beyond 90 %, up to the setting.
  r.session(7000, true, 85.0f, true, 150.0f);
  CHECK(fabsf(r.reach - 96.8f) < 0.01f && !r.out(7100));
  for (int i = 0; i < 20; ++i) r.session(8000 + i, true, 0.95f * r.reach, true, 150.0f);
  CHECK(r.reach == 150.0f);
  // Floor: 40 m.
  FtmReach f;
  f.reset(150.0f);
  f.session(0, true, 10.0f, true, 150.0f);
  for (int i = 0; i < 3; ++i) f.session(10 + i, false, 0, true, 150.0f);
  CHECK(f.reach == 40.0f);
}

// FTM ring fit (ring_fit.h): finds the dongle and a range offset from noisy
// rings; on a straight path the mirror image is not ruled out, after a turn
// it is; an outlier does not drag it.
static void testRingFit() {
  printf("FTM ring fit\n");
  const float aN = 40.0f, aE = -30.0f, dz = 20.0f, bias = 1.2f;
  uint32_t rs = 12345u;
  auto noise = [&rs]() {  // ~N(0, 0.5) from a small LCG
    float acc = 0.0f;
    for (int i = 0; i < 6; ++i) { rs = rs * 1664525u + 1013904223u; acc += (rs >> 8) * (1.0f / 16777216.0f) - 0.5f; }
    return acc * 0.7f;
  };
  auto ring = [&](RingFit& f, float t, float pN, float pE, float extra) {
    const float r = sqrtf((aN - pN) * (aN - pN) + (aE - pE) * (aE - pE) + dz * dz) + bias + noise() + extra;
    f.add(t, pN, pE, dz, r, 0.7f);
  };
  // Straight leg north, 12 m/s, one ring a second, 100 m west of the dongle.
  RingFit f;
  for (int i = 0; i < 12; ++i) ring(f, i, -60.0f + 12.0f * i, -130.0f, 0.0f);
  RingFit::Result r = f.solve(aN + 10.0f, aE - 10.0f);
  CHECK(r.ok && r.used == 12);
  CHECK(r.mirror < 5.0f);                       // the mirror fits as well
  CHECK(r.pathWidth < 1.0f);
  // Then a turn: a quarter circle to the east.
  for (int i = 1; i <= 10; ++i) {
    const float a = i * 0.157f;
    ring(f, 11 + i, 72.0f + 40.0f * sinf(a), -90.0f - 40.0f * cosf(a), 0.0f);
  }
  r = f.solve(aN + 10.0f, aE - 10.0f);
  CHECK(r.ok && r.mirror > 25.0f);
  CHECK(fabsf(r.aN - aN) < 3.0f && fabsf(r.aE - aE) < 3.0f);
  CHECK(fabsf(r.bias - bias) < 1.0f);
  CHECK(r.sdMax < 5.0f && r.sdMax > 0.1f);
  // Started from the mirror side it still ends at the dongle.
  RingFit::Result m = f.solve(aN + 60.0f, aE + 120.0f);
  CHECK(m.ok && fabsf(m.aN - aN) < 3.0f && fabsf(m.aE - aE) < 3.0f);
  // One 15 m outlier changes it little (Huber).
  ring(f, 23, 100.0f, -60.0f, 15.0f);
  r = f.solve(aN, aE);
  CHECK(r.ok && fabsf(r.aN - aN) < 3.5f && fabsf(r.aE - aE) < 3.5f);
  // In two halves (two control cycles): the same answer.
  {
    const RingFit::Result one = f.solve(aN + 10.0f, aE - 10.0f);
    CHECK(!f.pending() && f.begin(aN + 10.0f, aE - 10.0f) && f.pending());
    const RingFit::Result two = f.finish();
    CHECK(!f.pending() && two.ok && two.aN == one.aN && two.aE == one.aE && two.mirror == one.mirror &&
          two.sdMax == one.sdMax && two.used == one.used);
    CHECK(!f.finish().ok);                      // nothing begun
    f.begin(aN, aE);
    RingFit c = f;
    c.reset();
    CHECK(!c.pending());                        // a reset drops a half-done solve
  }
  // Fewer than 6 rings: no fit.
  RingFit g;
  for (int i = 0; i < 5; ++i) ring(g, i, 10.0f * i, 0.0f, 0.0f);
  CHECK(!g.solve(aN, aE).ok);
  CHECK(!g.begin(aN, aE) && !g.pending());
  // Old rings fall out of the 30 s window.
  RingFit h;
  for (int i = 0; i < 10; ++i) ring(h, i, 10.0f * i, 0.0f, 0.0f);
  ring(h, 45.0f, 0.0f, 0.0f, 0.0f);
  CHECK(h.count() == 1);
}

// The glide planner: does following its path end on the landing point facing
// the right way, and does the height add up?
static void testGlidePlan() {
  namespace g = fc::glide;
  int fits = 0, reach = 0, exact = 0;
  for (int i = 0; i < 400; ++i) {
    const float a = 0.37f * static_cast<float>(i);
    g::State s;
    s.n = 90.0f * sinf(a); s.e = 110.0f * cosf(1.7f * a); s.chi = 2.3f * a - 6.0f * floorf(2.3f * a / 6.0f);
    s.h = 10.0f + 0.1f * static_cast<float>(i); s.va = 11.0f; s.ld = 10.0f; s.r = 30.0f;
    s.wN = 2.5f * sinf(3.1f * a); s.wE = 2.5f * cosf(2.9f * a);
    const float hdg = 0.9f * a - 6.0f * floorf(0.9f * a / 6.0f);
    const g::Path q = g::shortest(s, 10.0f, -5.0f, hdg);
    const g::Path p = g::fit(s, 10.0f, -5.0f, hdg, 1.1f);
    CHECK(q.ok);
    CHECK(p.ok == (q.need * 1.1f <= s.h));
    if (!p.ok) continue;
    ++reach;
    CHECK(p.need <= s.h / 1.1f + 1e-3f && p.need >= q.need - 1e-3f);
    if (p.need > 0.85f * s.h / 1.1f) ++fits;
    // walk it: turn, straight, turn, final
    float n = s.n, e = s.e, c = s.chi, need = 0.0f;
    const float mid = sqrtf((p.t2N - p.t1N) * (p.t2N - p.t1N) + (p.t2E - p.t1E) * (p.t2E - p.t1E));
    const float len[4] = {p.a1 * s.r, mid, p.a2 * s.r, p.lf}, side[4] = {p.s1, 0.0f, p.s2, 0.0f};
    for (int k = 0; k < 4; ++k) {
      const int m = 200;
      const float d = len[k] / static_cast<float>(m);
      for (int j = 0; j < m; ++j) {
        const float dc = side[k] * d / s.r;
        const float dir = c + 0.5f * dc;
        n += d * cosf(dir); e += d * sinf(dir); c += dc;
        need += d / g::groundSpeed(s, dir) * s.va / s.ld * (side[k] != 0.0f ? g::kTurnSink : 1.0f);
      }
    }
    // (turns within 0.06 rad of a full circle count as none: a few metres then)
    const float miss = sqrtf((n - 10.0f) * (n - 10.0f) + (e + 5.0f) * (e + 5.0f));
    CHECK(miss < 1.0f + 0.065f * p.len);
    if (miss < 1.0f) ++exact;
    CHECK(cosf(c - hdg) > 0.995f);
    CHECK(fabsf(need - p.need) < 0.06f * p.need + 0.3f);
  }
  CHECK(reach > 100 && fits > reach / 2 && exact > reach * 9 / 10);
  // More wind than airspeed: nowhere.
  g::State s = {0.0f, 0.0f, 0.0f, 50.0f, 11.0f, -20.0f, 0.0f, 10.0f, 30.0f};
  CHECK(!g::shortest(s, 100.0f, 0.0f, 0.0f).ok);
  printf("Glide plan: %d of 400 in reach, %d of those use the height within 15 %%\n", reach, fits);
}

static void testFlightPlan() {
  printf("Flight plan: loading, checksum, limits\n");
  FlightPlan p;
  CHECK(p.commit(0, 30.0f, 1.0f) != nullptr);           // nothing there
  CHECK(!p.begin(0, 1) && !p.begin(25, 1) && !p.begin(3, 21));
  CHECK(p.begin(2, 3) && p.receiving() && !p.ready());
  CHECK(p.set(1, "85.5/120/15/1/0/0t"));
  CHECK(!p.set(3, "85.5/120/15/1/0/0t"));                // no such point
  CHECK(p.commit(p.checksum(), 30.0f, 1.0f) != nullptr); // one missing
  const char* bad[] = {"", "85", "85/120/15/1/0/0", "85/120/15/1/0/0x", "85/120/15/3/0/0t", "85/361/15/1/0/0t", "85/120/2/1/0/0t",
                       "85/120/15/1/20/1t", "85/120/15/1/50/0t", "85/120/15/1/50/700s", "nan/120/15/1/0/0t", "85,120,15,1,0,0t", "85/120/15/1/0/0t "};
  for (const char* b : bad) CHECK(!p.set(2, b));
  CHECK(p.set(2, "60/300.5/12/2/-47.5/90s"));
  CHECK(p.at(1).seconds && p.at(1).speed == PLAN_FAST);
  CHECK_NEAR(p.at(1).radius, -47.5f, 1e-3f);
  CHECK(p.checksum() == 0xA984);   // the same number as ground/web/static/flightplan.js and sim/fcsil.py
  CHECK(p.commit(static_cast<uint16_t>(p.checksum() ^ 1), 30.0f, 1.0f) != nullptr);
  CHECK(p.commit(p.checksum(), 15.5f, 1.0f) != nullptr);  // above the ceiling
  CHECK(p.commit(p.checksum(), 30.0f, 1.0f) == nullptr && p.ready());
  CHECK(!p.set(1, "50/0/10/1/0/0t"));                     // fixed once accepted
  CHECK_NEAR(planGround(50.0f, 31.0f, 1.0f), 40.0f, 1e-3f);
  CHECK(planGround(10.0f, 21.0f, 1.0f) < 0.0f);           // closer than it is high
}

// No-fly areas (core/no_fly.h): loading, and the way round them.
static void testNoFly() {
  printf("No-fly areas: loading, steering round them\n");
  NoFly z;
  CHECK(!z.begin(0) && !z.begin(13) && z.begin(2));
  CHECK(z.set(1, "50/0/50/0/8/0") && !z.set(3, "50/0/50/0/8/0"));
  const char* bad[] = {"", "1/2/3/4/5", "1/2/3/4/0.5/0", "1/2/3/4/5/121", "1/2/3/4/5/0 ", "1001/0/0/0/5/0", "nan/0/0/0/5/0"};
  for (const char* b : bad) CHECK(!z.set(2, b));
  CHECK(z.commit(z.checksum()) != nullptr);  // one missing
  CHECK(z.set(2, "-20/100/20.5/-100/10/12"));
  CHECK(z.checksum() == 0x1711);             // the same number as nofly.js and fcsil.py
  CHECK(z.commit(static_cast<uint16_t>(z.checksum() ^ 1)) != nullptr && !z.ready());
  CHECK(z.commit(z.checksum()) == nullptr && z.ready());
  uint8_t w;
  CHECK_NEAR(z.nearest(50.0f, 20.0f, 10.0f, &w), 12.0f, 0.01f);
  CHECK(w == 1);
  CHECK(z.nearest(0.0f, 0.0f, 10.0f, &w) < 0.0f && w == 2);
  CHECK(z.nearest(0.0f, 0.0f, 17.0f, &w) > 0.0f && w == 1);   // 5 m above the second
  z.place(10.0f, 0.0f, kPi / 2.0f);                            // the dongle elsewhere, north turned to the east
  CHECK_NEAR(z.nearest(10.0f, 50.0f, 17.0f, &w), -8.0f, 0.01f);

  // Flown: towards a point straight behind one, two or three areas, from many
  // sides and speeds, in a point-mass turn: never inside, always there.
  int inside = 0, missed = 0, n = 0;
  float worst = 1e9f;
  const char* sets[3][3] = {{"0/0/0/0/12/0", nullptr, nullptr}, {"-25/10/25/10/8/0", "0/45/0/45/6/0", nullptr}, {"-20/0/20/0/8/0", "45/25/45/60/8/0", "-45/20/-45/20/10/0"}};
  for (auto& st : sets) {
    NoFly a;
    int k = 0;
    while (k < 3 && st[k]) ++k;
    a.begin(k);
    for (int i = 0; i < k; ++i) CHECK(a.set(i + 1, st[i]));
    CHECK(a.commit(a.checksum()) == nullptr);
    for (int dir = 0; dir < 24; ++dir) {
      for (float v = 10.0f; v < 18.0f; v += 3.5f) {
        const float th = static_cast<float>(dir) * 0.2618f;
        NoFlyState s = {-130.0f * cosf(th), -130.0f * sinf(th), th, v, 0.0f, 10.0f};
        const float gn = -s.n, ge = -s.e;
        int8_t side = 0;
        float course = 0.0f, near = 1e9f;
        bool there = false, on = false;
        for (int t = 0; t < 1200 && !there; ++t) {
          const float want = atan2f(ge - s.e, gn - s.n);
          if (t % 2 == 0) on = a.steer(s, NoFlyWish{true, want}, 8.0f, 0.5236f, 1.2f, &side, &course);
          const float roll = clampf(1.2f * wrapPi((on ? course : want) - s.course), -0.5236f, 0.5236f);
          s.bank += clampf(roll - s.bank, -0.05f, 0.05f);
          s.course = wrapPi(s.course + kGravity * tanf(s.bank) / v * 0.05f);
          s.n += v * cosf(s.course) * 0.05f;
          s.e += v * sinf(s.course) * 0.05f;
          near = minf(near, a.nearest(s.n, s.e, 10.0f, &w));
          there = sqrtf(sqf(s.n - gn) + sqf(s.e - ge)) < 15.0f;
        }
        ++n;
        inside += near < 0.0f;
        missed += !there;
        worst = minf(worst, near);
      }
    }
  }
  printf("  %d flights past them: nearest %.1f m, inside %d, did not get there %d\n", n, static_cast<double>(worst), inside, missed);
  CHECK(inside == 0 && missed == 0 && worst > 4.0f);
}

// ---------------------------------------------------------------------------
// Gyro zero: rest is accepted, slow steady turns are not.
struct GyroBench {
  fc::GyroCal cal;
  uint32_t t = 1000;
  unsigned seed = 7;
  float noise(float sd) {  // sum of uniforms, close enough to a bell
    float s = 0.0f;
    for (int i = 0; i < 6; ++i) {
      seed = seed * 1103515245u + 12345u;
      s += static_cast<float>((seed >> 16) & 0x7fff) / 32767.0f - 0.5f;
    }
    return s * sd * 1.41f;
  }
  // Turning at w (rad/s, body) from the level, zero error b; true if a window passes within secs.
  bool run(const float b[3], const float w[3], float secs, bool compass, float gyroNoise = 0.003f) {
    float roll = 0.0f, pitch = 0.0f, yaw = 0.3f;
    for (int i = 0; i < static_cast<int>(secs * 200.0f); ++i, t += 5) {
      roll += w[0] * 0.005f; pitch += w[1] * 0.005f; yaw += w[2] * 0.005f;
      const float g[3] = {w[0] + b[0] + noise(gyroNoise), w[1] + b[1] + noise(gyroNoise), w[2] + b[2] + noise(gyroNoise)};
      float a[3];
      staticAccel(roll * kRadToDeg, pitch * kRadToDeg, a);
      for (float& x : a) x += noise(0.04f);
      if (cal.add(t, g, a, wrapPi(yaw + noise(0.02f)), compass) == fc::GyroCal::REST) return true;
    }
    return false;
  }
};

static void testGyroCal() {
  printf("Gyro zero: rest passes, a slow steady turn does not\n");
  const float none[3] = {0, 0, 0}, small[3] = {0.012f, -0.008f, 0.005f}, large[3] = {0.05f, -0.03f, 0.02f};
  { GyroBench b; CHECK(b.run(small, none, 2.1f, true)); for (int i = 0; i < 3; ++i) CHECK_NEAR(b.cal.gyro()[i], small[i], 0.0006f); CHECK(b.cal.strict()); }
  { GyroBench b; CHECK(b.run(small, none, 2.1f, false)); }          // no compass
  { GyroBench b; CHECK(b.run(large, none, 2.1f, true)); }           // a poor part, compass says still
  { GyroBench b; CHECK(!b.run(large, none, 2.1f, false)); CHECK(b.run(large, none, 2.1f, false)); CHECK_NEAR(b.cal.gyro()[0], 0.05f, 0.0006f); }  // no compass: a second look
  // Turning steadily, slowly enough for the old limit (0.15 rad/s): 1 to 6 deg/s.
  const float turns[4] = {1.0f, 2.0f, 3.0f, 6.0f};
  for (float dps : turns) {
    const float r = dps * kDegToRad;
    const float wr[3] = {r, 0, 0}, wp[3] = {0, r, 0}, wy[3] = {0, 0, r};
    { GyroBench b; CHECK(!b.run(small, wr, 6.0f, false)); }
    { GyroBench b; CHECK(!b.run(small, wp, 6.0f, false)); }
    if (dps > 1.5f) { GyroBench b; CHECK(!b.run(small, wy, 6.0f, true)); }  // about the vertical only a compass can tell
  }
  // A plane rocking in the wind: takes longer, still ends; the zero is close.
  {
    GyroBench b;
    float t = 0.0f, done = 0.0f;
    for (int i = 0; i < 200 * 60 && done == 0.0f; ++i, b.t += 5) {
      t += 0.005f;
      const float ph = 0.02f * sinf(2.0f * t) + 0.012f * sinf(0.9f * t + 1.0f), w = 0.04f * cosf(2.0f * t) + 0.0108f * cosf(0.9f * t + 1.0f);
      const float g[3] = {small[0] + w, small[1], small[2]};
      float a[3];
      staticAccel(ph * kRadToDeg, 0.0f, a);
      if (b.cal.add(b.t, g, a, 0.3f, true) == fc::GyroCal::REST) done = t;
    }
    CHECK(done > 0.0f && done < 45.0f);
    CHECK_NEAR(b.cal.gyro()[0], small[0], 0.02f);
    float bias[3] = {0.0f, 0.0f, 0.0f};
    CHECK(!b.cal.strict() && !b.cal.refine(bias));  // good enough to start with, not to refine with
  }
  // Waiting on the ground: the zero follows a warming gyro, not a jump.
  {
    GyroBench b;
    float bias[3] = {0.0f, 0.0f, 0.0f};
    for (int k = 0; k < 6; ++k) if (b.run(small, none, 2.1f, true)) CHECK(b.cal.refine(bias));
    CHECK_NEAR(bias[0], small[0], 0.001f);
    CHECK(b.run(large, none, 2.1f, true) && !b.cal.refine(bias));
  }
  // The whole flight controller: carried round slowly it does not calibrate, put down it does.
  Bench e;
  e.s.gyro[2] = 0.05f;   // 3 deg/s about the vertical, no compass: needs a second look, and moves then
  e.run(2.5f);
  CHECK(e.fc.status().calibrated == 0);
  e.s.gyro[2] = 0.01f;
  e.run(6.0f);
  CHECK(e.fc.status().calibrated == 1);
}

// What the Pi is told about the motion, for starting VIO again in the air.
static void testMotionForPi() {
  printf("STATE: attitude, speed and the gyro bias of the IMU in use\n");
  Bench b;
  b.s.gyro[0] = 0.02f;
  b.run(3.0f);
  pilink::State st;
  b.fc.piState(&st);
  CHECK(b.fc.status().calibrated == 1);
  CHECK(st.moving == 0 && st.vel_sd == 0.0f);
  CHECK_NEAR(st.gyro_bias[0], 0.02f, 0.002f);
  // The backup takes over: the bias is the backup's own.
  b.s.imu2_ok = 1;
  for (int i = 0; i < 4000; ++i) {
    b.s.imu2_new = 1;
    for (int k = 0; k < 3; ++k) { b.s.gyro2[k] = b.s.gyro[k] + (k == 1 ? 0.03f : 0.0f); b.s.accel2[k] = b.s.accel[k]; }
    b.run(0.005f);
  }
  b.s.imu_ok = b.s.imu_new = 0;
  for (int i = 0; i < 40; ++i) { b.s.imu2_new = 1; b.run(0.005f); }
  CHECK(b.fc.redundancy().imu_active == 2);
  b.fc.piState(&st);
  CHECK_NEAR(st.gyro_bias[0], 0.02f, 0.003f);
  CHECK_NEAR(st.gyro_bias[1], 0.03f, 0.003f);
  CHECK(st.imu == 1);
}

// The way through a flight plan (core/plan_path.h).
namespace {
// Everything north of a line, or a round area, is closed.
class TestGround final : public PathGround {
 public:
  float north = 1e9f, n = 0.0f, e = 0.0f, r = 0.0f;
  float room(float pn, float pe, float) const override {
    const float a = north - pn, b = r > 0.0f ? sqrtf(sqf(pn - n) + sqf(pe - e)) - r : 1e9f;
    return a < b ? a : b;
  }
  uint8_t areas() const override { return r > 0.0f ? 1 : 0; }
  bool area(uint8_t, float, PathPose* a, PathPose* b) const override { a->n = b->n = n; a->e = b->e = e; return true; }
};
}  // namespace
static void testPlanPath() {
  const auto near = [](float a, float b, float e) { return absf(a - b) < e; };
  // Every kind of way ends where it should, and is no shorter than a straight line.
  uint32_t seed = 7;
  const auto rnd = [&seed](float a, float b) { seed = seed * 1664525u + 1013904223u; return a + (b - a) * static_cast<float>(seed >> 8) / 16777216.0f; };
  int bad = 0;
  for (int k = 0; k < 20000; ++k) {
    const PathPose a = {rnd(-80, 80), rnd(-80, 80), rnd(-3, 3)}, b = {rnd(-80, 80), rnd(-80, 80), rnd(-3, 3)};
    PathLeg l;
    const float L = shortestWay(a, b, rnd(18, 45), &l), d = sqrtf(sqf(a.n - b.n) + sqf(a.e - b.e));
    const PathPose q = l.at(L, nullptr);
    if (sqrtf(sqf(q.n - b.n) + sqf(q.e - b.e)) > 0.8f || absf(wrapPi(q.h - b.h)) > 0.03f || L < d - 0.01f) ++bad;
  }
  CHECK(bad == 0);
  // Straight on; back to the same place: once round.
  { const PathPose a = {0, 0, 0}, b = {50, 0, 0}; PathLeg l; CHECK(near(shortestWay(a, b, 20, &l), 50.0f, 0.1f)); CHECK(near(shortestWay(a, a, 20, &l), 125.7f, 0.2f)); }
  // Three points, a sharp corner: through the point itself, or within 5 m of it.
  static PlanPath path;
  const auto run = [](const PathPoint* p, uint8_t n, uint8_t laps, float by, const PathGround* g) { path.begin(p, n, laps, by, g); int k = 0; while (!path.step() && ++k < 20000) {} return k; };
  const PathPoint z[3] = {{0, 0, 10, 0, 28}, {50, 0, 10, 0, 28}, {0, 40, 10, 0, 28}};
  const auto length = [](int legs, float* worst) {
    PathPose q = path.first(); float t = 0.0f; *worst = 0.0f;
    for (int i = 1; i <= legs; ++i) { PathLeg l; CHECK(path.leg(q, 0, static_cast<uint8_t>(i), &l)); t += l.length(); q = l.at(l.length(), nullptr); if (i == 1) *worst = sqrtf(sqf(q.n - 50.0f) + sqf(q.e)); }
    return t; };
  float off;
  CHECK(run(z, 3, 1, 0.0f, nullptr) < 200);
  const float exact = length(2, &off);
  CHECK(off < 0.8f);
  run(z, 3, 1, 5.0f, nullptr);
  CHECK(length(2, &off) < exact - 3.0f && off < 5.8f && off > 4.0f);
  // Nowhere north of 88 m, and the swing round the point would go there: round it
  // the other way or in a loop, still over the point.
  const PathPoint y[3] = {{0, 0, 10, 0, 28}, {80, 0, 10, 0, 28}, {36, 86, 10, 0, 28}};
  TestGround north;
  north.north = 88.0f;
  run(y, 3, 1, 0.0f, &north);
  CHECK(path.ready() && !path.inside(1) && path.blockedLegs() == 0);
  { PathPose q = path.first(); PathLeg l; path.leg(q, 0, 1, &l); q = l.at(l.length(), nullptr); CHECK(near(q.n, 80.0f, 0.8f) && near(q.e, 0.0f, 0.8f)); }
  // An area on the line: round it, at little more length, and in slices of any size.
  const PathPoint x[2] = {{0, 0, 10, 0, 18}, {160, 0, 10, 0, 18}};
  TestGround tree;
  tree.n = 80.0f;
  tree.e = 3.0f;
  tree.r = 15.0f;
  run(x, 2, 1, 0.0f, &tree);
  for (uint16_t cut : {static_cast<uint16_t>(5), static_cast<uint16_t>(60000)}) {
    path.slice(cut);
    PlanPath::Search find;
    path.begin(&find, path.first(), 0, 1);
    int k = 0;
    while (!path.search(&find) && ++k < 5000) {}
    CHECK(PlanPath::found(find) && find.leg.length() < 170.0f);
    float least = 1e9f;
    for (float t = 0.0f; t < find.leg.length(); t += 1.0f) { const PathPose q = find.leg.at(t, nullptr); least = minf(least, tree.room(q.n, q.e, 10.0f)); }
    CHECK(least > -0.5f);
    const PathPose q = find.leg.at(find.leg.length(), nullptr);
    CHECK(near(q.n, 160.0f, 0.8f) && near(q.e, 0.0f, 0.8f));
  }
  path.slice(1500);
  // A circle is met where a line touches it, going its way round.
  const PathPoint c[2] = {{0, 0, 10, 0, 28}, {100, 0, 10, 40, 28}};
  run(c, 2, 1, 0.0f, nullptr);
  { PathLeg l; CHECK(path.leg(path.first(), 0, 1, &l)); const PathPose q = l.at(l.length(), nullptr); CHECK(near(sqrtf(sqf(q.n - 100.0f) + sqf(q.e)), 40.0f, 0.5f)); CHECK(q.e < 0.0f); }   // clockwise from the south: passes west of it
  { const PathPose in = {100, 10, 0}; PathLeg l; CHECK(!path.leg(in, 0, 1, &l)); }   // already inside
}

// No-fly areas while the dongle may be at either of two places.
static void testNoFlyTwoPlaces() {
  NoFly z;
  CHECK(z.begin(1));
  const NoFlyArea a = {50, 0, 50, 0, 8, 0};
  CHECK(z.set(1, a) && !z.commit(z.checksum()));
  uint8_t which;
  z.place(0.0f, 30.0f, 0.0f);
  CHECK(z.nearest(50.0f, 30.0f, 10.0f, &which) < -7.0f && z.nearest(50.0f, -30.0f, 10.0f, &which) > 40.0f);
  z.placeSecond(0.0f, -30.0f, 0.0f);
  CHECK(z.nearest(50.0f, 30.0f, 10.0f, &which) < -7.0f && z.nearest(50.0f, -30.0f, 10.0f, &which) < -7.0f && which == 1);
  z.place(0.0f, 30.0f, 0.0f);   // one of them ruled out
  CHECK(z.nearest(50.0f, -30.0f, 10.0f, &which) > 40.0f);
}

// Telemetry's IMU readings: the mean, and the vibration by itself.
static void testImuMean() {
  tlm::ImuMean m;
  FcSensorFrame f;
  memset(&f, 0, sizeof(f));
  f.imu_ok = 1;
  for (int i = 0; i < 10; ++i) { f.accel[2] = -9.8f + (i % 2 ? 1.0f : -1.0f); f.gyro[0] = 0.1f * static_cast<float>(i); m.add(f); }
  float vib = 0.0f;
  FcSensorFrame r = m.take(f, &vib);
  CHECK(absf(r.accel[2] + 9.8f) < 0.01f && absf(r.gyro[0] - 0.45f) < 0.001f && absf(vib - 1.414f) < 0.01f);
  r = m.take(f, &vib);   // nothing since: the last reading
  CHECK(r.accel[2] == f.accel[2] && vib == 0.0f);
}

int main() {
  testGyroCal();
  testMotionForPi();
  testFlightPlan();
  testPlanPath();
  testNoFlyTwoPlaces();
  testImuMean();
  testNoFly();
  testGlidePlan();
  testRingFit();
  testFtmReach();
  testRangeGeometry();
  testSensorManager();
  testTakeoffAndFbw();
  testPidDampingSign();
  testMixerConventions();
  testAttitudeEstimator();
  testAltitudeEstimator();
  testParams();
  testBenchStateMachine();
  testReadiness();
  testPiPower();
  testRangePower();
  testCpuGovernor();
  testSeenRunway();
  testSafetyReview();
  testEventText();
  testInflightCal();
  testTelemetryFrames();
  testTelemetryCommands();
  testBestCruiseSpeed();
  testEcoSpeed();
  testSpeedSweepWithoutPitot();
  testAccelHint();
  testGcsLinkRules();
  testTelemetryScheduler();
  testTelemetryEncoders();
  testPiLink();
  testNavFilter();
  testNavAirModelAndRanges();
  testDongleColdStart();
  testNavCovarianceLongFlight();
  testLogLine();
  testNavRate();
  testRangeLog();
  testRangePause();
  testPiState();
  testRadioLink();
  printf("\n%d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
