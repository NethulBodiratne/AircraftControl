// Unit tests for the flight core. Dependency-free: build with CMake and run
// `ctest` (or ./build/core_tests). Each CHECK prints the failing expression.
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "core/altitude_estimator.h"
#include "core/attitude_estimator.h"
#include "core/events.h"
#include "core/fc_math.h"
#include "core/flight_controller.h"
#include "core/mixer.h"
#include "core/params.h"
#include "core/pid.h"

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
  Efforts rollRight = {1.0f, 0.0f, 0.0f, 0.0f};
  mix(p, rollRight, true, out);
  CHECK(out.aileron_left_deg > 0.0f);   // left TE down
  CHECK(out.aileron_right_deg < 0.0f);  // right TE up
  // combined da = (right-left)/2 < 0 => roll right (standard convention)
  CHECK((out.aileron_right_deg - out.aileron_left_deg) * 0.5f < 0.0f);

  Efforts noseUp = {0.0f, 1.0f, 0.0f, 0.0f};
  mix(p, noseUp, true, out);
  CHECK(out.elevator_deg < 0.0f);  // TE up => nose up

  Efforts noseRight = {0.0f, 0.0f, 1.0f, 0.0f};
  mix(p, noseRight, true, out);
  CHECK(out.rudder_deg < 0.0f);  // TE right => nose right

  Efforts full = {0.0f, 0.0f, 0.0f, 1.0f};
  mix(p, full, false, out);
  CHECK(out.throttle == 0.0f);  // disarmed => no throttle
  CHECK(out.servo_us[SERVO_ESC] == 1000);
  mix(p, full, true, out);
  CHECK(out.servo_us[SERVO_ESC] == 2000);

  Efforts zero = {0, 0, 0, 0};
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
  CHECK(d.events[EV_TAKEOFF_ABORT] == 1);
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
  g.run(12.0f);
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

int main() {
  testPidDampingSign();
  testMixerConventions();
  testAttitudeEstimator();
  testAltitudeEstimator();
  testParams();
  testBenchStateMachine();
  testEventText();
  printf("\n%d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
