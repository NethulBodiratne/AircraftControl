// flight_controller.h - The complete, hardware-independent autopilot.
//
// One call to update() per control cycle:
//   sensors (FcSensorFrame) -> estimators -> mission state machine ->
//   attitude/altitude/speed loops -> mixer -> outputs (FcOutputs)
//
// The same code runs on the ESP32/Arduino (src/app.cpp) and on the PC inside
// the JSBSim software-in-the-loop simulator (sim/), so behaviour verified in
// simulation is the behaviour that flies.
#ifndef FC_FLIGHT_CONTROLLER_H
#define FC_FLIGHT_CONTROLLER_H

#include "altitude_estimator.h"
#include "attitude_estimator.h"
#include "events.h"
#include "fc_types.h"
#include "flight_plan.h"
#include "plan_path.h"
#include "no_fly.h"
#include "gyro_cal.h"
#include "eco_speed.h"
#include "glide_plan.h"
#include "inflight_cal.h"
#include "mixer.h"
#include "nav_filter.h"
#include "pilink.h"
#include "readiness.h"
#include "params.h"
#include "pid.h"
#include "sensor_manager.h"
#include "fly_by_wire.h"
#include "ftm_reach.h"
#include "takeoff_perf.h"

namespace fc {

// RC channel assignment (PPM order). Set transmitter reversing so that
// roll-right, stick-back (nose up) and right-rudder all INCREASE the pulse.
enum RcChannel { RC_ROLL = 0, RC_PITCH = 1, RC_THROTTLE = 2, RC_YAW = 3,
                 RC_MODE = 4, RC_AUX = 5 };

class FlightController {
 public:
  FlightController();

  // Call once at start-up. Loads default parameters.
  void begin();

  Params& params() { return p_; }
  const Params& params() const { return p_; }
  // Re-check parameters after editing them (console / simulator).
  bool applyParams();

  void setEventSink(EventSink sink, void* ctx) {
    sink_ = sink;
    sinkCtx_ = ctx;
  }

  // Run one control cycle. nowUs must be monotonic (micros()).
  void update(const FcSensorFrame& s, uint32_t nowUs, FcOutputs& out);

  const FcStatus& status() const { return st_; }
  const CalStatus& calStatus() const { return cal_.status(); }

  // ---- waiting for a take-off (core/readiness.h) ----
  void setReadyInputs(const ReadyInputs& r) { readyIn_ = r; }
  const ReadyStatus& ready() const { return ready_; }
  // "arm override": stop waiting for the READY_* items and count down.
  // Only during the wait; tryArm's own checks still apply.
  bool requestArmOverride();
  // The current arm request is used up (refused, cancelled, flown): the app
  // clears a latched console request, so the next "arm yes" is a new one.
  bool armRequestSpent() const { return needArmRelease_ && !armed_ && phase_ != FC_PHASE_WAIT_READY; }

  // Ask for a new sensor calibration (only honoured while disarmed).
  void requestCalibration();
  // Immediate disarm (console "kill"); only honoured on the ground unless
  // force is true.
  void requestDisarm(bool force);
  // Obstacle avoidance from the ground station: 1 climb, 2 turn left,
  // 3 turn right, 0 cancel. Bounded by avoid_* parameters and time-limited.
  // Returns false (and emits EV_AVOID_REFUSED) if not allowed now.
  bool requestAvoid(int kind);
  // The runway to land on with land_at 2, from the ground station, relative
  // to the ground dongle (m north, east) with its take-off heading (rad).
  // ok = found in the video or confirmed by the pilot: land there; until then
  // the plane circles beside it. Forgotten at every arming (cold start).
  bool setRunway(float dN, float dE, float hdg, bool ok);
  // The plane took off from that runway again: it is this flight's take-off
  // point, whether or not the dongle has been located.
  void setRunwayHere();
  struct RunwayInfo {
    uint8_t src;      // landing where: 0 headings and timers, 1 take-off point, 2 the named runway
    uint8_t known, ok, waiting;
    uint8_t stage;    // 0 not landing, 1 to the downwind leg, 2 downwind, 3 turning, 4 final
    float n, e, hdg;  // the landing point and direction (rad) in this flight's frame
    float off, togo;  // m right of the centre line, m to the landing point
  };
  RunwayInfo runwayInfo() const;
  // Could the plane glide to a landing now? Worked out all flight long; flown
  // once the motor is off (failed, "glide", failsafe or battery critical).
  struct GlideInfo {
    uint8_t src;      // best reachable: 1 original runway, 2 take-off point, 3 beside the dongle; 0 = none in reach
    uint8_t active;   // gliding along it: 1 first turn, 2 straight, 3 turn to final, 4 final; 5 circling down
    float have, need; // m of height above the flare, m the path costs (0 = no path)
    float ld;         // glide ratio in use
    float len;        // m along the path
    glide::Path path;
  };
  const GlideInfo& glideInfo() const { return gl_; }
  // Ground-station "glide": motor off, circle down and land, now.
  bool requestGlide();
  // Ground-station "return": end the mission, fly back and land.
  // nullptr = on its way, else why not.
  const char* requestReturn();
  // Retractable gear, pilot command (manual flying only, or "down" any time).
  bool requestGear(bool down);
  // Bench calibration of the gear position feedback (disarmed, plane held
  // off the ground): drives the gear up then down and stores both servo
  // readings in gear_fb_up / gear_fb_down. Result in EV_GEAR_CAL.
  bool requestGearCal();
  bool gearCalRunning() const { return gearCalStage_ != 0; }
  // Nothing to fly and nothing running: the app may poll at minimum rates.
  bool idle() const;

  // ---- restart in the air (watchdog, crash or brown-out) ----
  // What the board keeps across a warm reset so it can carry on: the gyro
  // bias, the ground pressure reference and the runway heading.
  struct AirState {
    float gyroBias[3];
    float groundPressurePa;
    float headingRef;
  };
  // True while armed and airborne: the app saves airState() each second.
  bool inFlight() const { return armed_ && airborne_; }
  AirState airState() const;
  // Call once after begin() when the board restarted while flying: skips
  // the ground calibration, arms in the air and glides down (motor off).
  void airRestart(const AirState& a);

  // Take-off performance and landing-gear state for telemetry.
  struct TakeoffInfo {
    TakeoffSpeeds speeds;
    float rollSpeed;      // m/s estimated during the roll
    float rollDist;       // m rolled
    uint8_t gear;         // 0 none, 1 fixed, 2 up, 3 moving, 4 down, 5 not confirmed
    uint8_t gearPos;      // servo feedback: 0 up .. 100 down, 255 = no feedback
    float touchdownVz;    // m/s at the last touchdown (- = down)
    uint8_t fbwStab;      // 1 when manual flying is stabilized
    float accelRatio;     // last take-off roll: measured / predicted acceleration
  };
  const TakeoffInfo& takeoff() const { return tk_; }
  int avoidActive() const { return avoidKind_; }

  // ---- redundant sensors (sensor_manager.h) ----
  // Compass calibration: start, then turn the plane through every
  // orientation; it finishes by itself (or call with start = false).
  bool requestMagCal(bool start);
  // Compass motor test (disarmed, propeller ON - hold the plane).
  bool requestMagMot(bool start);
  // Zero the two-barometer airspeed (as_src = 1); keep the pitot covered.
  void requestAirspeedZero();
#if FC_REDUNDANCY
  const RedundancyStatus& redundancy() const { return smgr_.status(); }
#endif
  // ---- visual-inertial navigation (Pi Zero, pi/vio) ----
  // Messages from the Pi; the app reads them off the UART and hands them
  // over. They are applied in the next update().
  void pushVio(const pilink::Vio& m);
  void pushFix(const pilink::Fix& m);
  void pushRunway(const pilink::Runway& r);
  void pushPiHealth(const pilink::Health& h);
  const pilink::Runway& seenRunway() const { return seen_; }  // width_m 0: none
  // What to tell the Pi (sent at 5 Hz): whether to run VIO, and the state
  // it needs. vio_req decides whether the Pi's camera is on at all.
  void piState(pilink::State* st) const;
  // True while the Pi has reported its health within the last 3 s.
  bool piAlive() const;
  const pilink::Health& piHealth() const { return piHealth_; }
#if FC_NAV
  // The flight plan (mission 6): the "plan" command and what telemetry shows.
  const char* planCommand(const char* a, const char* b, const char* c);
  struct PlanInfo {
    uint8_t state, n, laps, cur, lap, stage, why;  // PlanState, PlanEnd; cur, lap from 1
    uint16_t crc;
    float togo, tN, tE, alt, left;                 // left: turns or s still to circle
  };
  PlanInfo planInfo() const;
  // No-fly areas (no_fly.h): the "nofly" command and what telemetry shows.
  const char* noFlyCommand(const char* a, const char* b);
  struct NoFlyInfo {
    uint8_t state, n, act, which;  // state as PlanState up to 2; act: NoFlyAct; which: nearest area, from 1
    uint16_t crc;
    float near;                    // m to its edge, negative inside
  };
  NoFlyInfo noFlyInfo() const;
  const NavOutput& nav() const { return nav_.out(); }
  const NavFilter& navFilter() const { return nav_; }
  // The speed that goes farthest on the battery (eco_speed.h).
  const EcoSpeed& eco() const { return eco_; }
  bool ecoFlying() const { return ecoUsed_; }
  void loadEco(const EcoLearned& l) { eco_.load(l); }
  void ecoSaved() { eco_.clearChanged(); }
  bool forgetEco() {   // refused while armed
    if (armed_) return false;
    eco_.forget();
    return true;
  }
  // 0 off, 1 finding out how fast it flies, 2 knows it, 3 flying the tuned
  // speed, 4 too slow for this bank: climb power.
  uint8_t ecoState() const {
    if (p_.eco < 0.5f) return 0;
    if (ecoUsed_) return eco_.low() ? 4 : 3;
    return eco_.ok() ? 2 : 1;
  }
  // Simulator baseline only ("the dongle is at the take-off point", the old
  // assumption): start this flight with the dongle given.
  void navSetDongleForTest(float n, float e, float sd) { nav_.setDongleForTest(n, e, sd); }
  // A radio range to the ground dongle (FTM session, or an RSSI median),
  // applied in the next navigation step.
  void pushRange(const RangeMeas& m) {
    nav_.addRange(m);
#ifdef FC_WASM
    if (navTap.range) navTap.range(m);
#endif
  }
#ifdef FC_WASM
  // Browser simulator only: everything the navigation filter is fed, so
  // copies of it can run beside it with other sensors (dead reckoning page).
  struct NavTap {
    void (*vio)(const pilink::Vio&);
    void (*range)(const RangeMeas&);
    void (*step)(const NavInputs&);
  };
  NavTap navTap = {nullptr, nullptr, nullptr};
#endif
  // Every finished FTM session, good or not (ftm_reach.h): ok with its slant
  // range, or a failure; countable = the link itself was fine (dongle heard
  // in the last 0.5 s, not long-range mode, no width change).
  void ftmSession(bool ok, float range, bool countable);
  // For telemetry: the FTM reach now, the range judged against it (0 =
  // none), state bit 0 = turning back, bit 1 = out of reach (sessions
  // failing).
  struct ReachInfo { float reach, range; uint8_t state; };
  ReachInfo reachInfo() const { return ReachInfo{ftmReach_.reach, reachRange_, static_cast<uint8_t>((reachBack_ ? 1 : 0) | (reachOut_ ? 2 : 0))}; }
#endif

  // The sensor readings the controller actually used last cycle (after the
  // redundancy layer picked the healthy ones); raw is returned without it.
  const FcSensorFrame& usedFrame(const FcSensorFrame& raw) const {
#if FC_REDUNDANCY
    (void)raw;
    return sel_;
#else
    return raw;
#endif
  }

 private:
  enum YawMode { YAW_NONE, YAW_DAMPER, YAW_STEER, YAW_FLARE };
  enum CircuitLeg { LEG_TURN_DOWNWIND, LEG_DOWNWIND, LEG_TURN_FINAL,
                    LEG_G_JOIN, LEG_G_DOWNWIND, LEG_G_TURN, LEG_G_FINAL };  // guided (land_at)

  // --- helpers ---
  void emit(EventId id, float value = 0.0f);
  void setPhase(uint8_t phase);
  float phaseTime() const;  // seconds in current phase
  void updateHealth(const FcSensorFrame& s);
  void updateEstimates(const FcSensorFrame& s, float dt);
  void runCalibration(const FcSensorFrame& s);
  GyroCal::Result stillWindow(const FcSensorFrame& s);
  void followGyroZero(const FcSensorFrame& s);
  float smgrGyroOffset(int i) const;
  void runStateMachine(const FcSensorFrame& s, float dt);
  void runSafetyChecks(const FcSensorFrame& s);
  void handleDisarmed(const FcSensorFrame& s, float dt);
  bool tryArm(const FcSensorFrame& s);
  uint32_t armProblems(const FcSensorFrame& s, bool deferPi, bool report);
  uint8_t readyUnmet(const FcSensorFrame& s) const;
  void runWaitReady(const FcSensorFrame& s);
  uint8_t waitCancelled();  // ReadyCancel, 0 = carry on
  void endWait();
  ReadyInputs readyIn_ = {0, 0, 0, 0};
  ReadyStatus ready_ = {0, 0, 0, 0.0f};
  uint32_t readyStartMs_ = 0, readyCountMs_ = 0, readyMoveMs_ = 0, readyBadMs_ = 0;
  float readyRoll_ = 0.0f, readyPitch_ = 0.0f;
  bool readyLinkSeen_ = false;
  void disarm();
  void chooseLandingHeading();
  void startLandingCircuit();
  // Landing by position (land_at): see runGuidedCircuit.
  bool landTarget(float* n, float* e, float* hdg, uint8_t* src) const;
  bool guidedPossible() const;
  bool waitForRunway() const;
  bool startGuided();
  void toRunway(float* x, float* y) const;
  float lineRoll(float cross, float dir, float limDeg, float maxTurn = 1.05f) const;
  void runGuidedCircuit();
  void landTimed();
  bool finalGearCheck();
  static const float kSlowS, kGlideFloatS, kRoundS;
  float landX() const;
  void landShape(float* s1, float* len) const;
  float landHeight(float d, float* slope) const;
  float landDist(float h) const;
  float landAirspeed() const;
  bool flyFinal();
  bool mayGoAround() const;
  bool runwaySeen() const;
  pilink::Runway seen_ = {0, 0, 0, 0};  // the runway of this flight, by the camera
  bool onSpot_ = false;           // this landing was flown to a point on the runway
  bool seenPlain_ = false;
  float landSlope_ = 0.08f;       // glide path of this landing, planSlope()
  void planSlope();
  void followRunway();
  float landBlind() const;
  void homeRunway(float* n, float* e, float* hdg) const;
  float homeLength() const;
  bool farEdgeKnown() const { return seen_.length_m > 3.0f || p_.runway_length_m > 0.5f; }
  uint32_t lastFixMs_ = 0;        // last runway fix from the Pi
  bool brakeVio_ = false, headKnown_ = false;
  float headWind_ = 0.0f;         // measured in the take-off roll
  float touchdownGroundSpeed() const;
  float gustLp_ = 0.0f;
  float lineOff_ = 0.0f;   // rad the direction of travel is off, learned on the final approach
  float landLow_ = 0.0f;          // m below the profile while still short of the edge
  bool precise_ = false;          // final approach by position: pitch holds the height profile, power the speed
  uint32_t landOffSinceMs_ = 0;
  bool guided_ = false;          // this landing is flown by position
  bool rwyKnown_ = false, rwyHere_ = false, rwyOk_ = false, rwyWait_ = false;
  float rwyDN_ = 0.0f, rwyDE_ = 0.0f, rwyHdg_ = 0.0f;
  float gN_ = 0.0f, gE_ = 0.0f, gR_ = 60.0f, gSide_ = 1.0f;
  uint8_t gSrc_ = 0, gAround_ = 0;
  bool glideState(glide::State* s) const;
  void planGlide(float margin);
  bool stretchHome();
  void keepGlide();
  bool flyGlide(float dt);
  void learnGlide(float dt);
  GlideInfo gl_ = {0, 0, 0.0f, 0.0f, 9.0f, 0.0f, glide::Path()};
  uint32_t glPlanMs_ = 0;
  float glSide_ = 0.0f;          // swinging out to lose height: +1 right, -1 left
  float glLearnS_ = 0.0f, glLearnH_ = 0.0f, glLearnT_ = 0.0f, glLearnK_ = 0.0f;
  void enterEmergencyLand();
  void enterLinkRecover(bool fence = false);
#if FC_NAV
  void checkFence();
#endif
  // Heading back to the take-off point when the navigation knows where the
  // plane is and it is further than link_home_r_m; false otherwise.
  bool homeHeading(float* hdg) const;
  // While flying home on the navigation's word: if the radio range grows
  // instead of shrinking, the position (or which side of home the plane is
  // on) is wrong; stop homing until VIO is back.
  void checkHoming(bool homing);
  uint32_t homeCheckMs_ = 0;
  float homeCheckRange_ = 0.0f;
  bool homeDoubt_ = false;
  bool handoffHome_ = false;     // hand-off orbit: home reached once
  bool homeWindSet_ = false;     // wind when homing started (no VIO)
  float homeWindN_ = 0.0f, homeWindE_ = 0.0f;
  uint32_t boundSinceMs_ = 0;    // a lower bound beyond the estimate since
  // Geofence and homing helpers
  uint32_t fenceSinceMs_ = 0;
  uint32_t critReachMs_ = 0;     // battery critical: flying on into glide range since then (0 = not)
  bool fenceReturn_ = false;     // LINK_RECOVER phase flown because of the fence
  bool fenceToDongle_ = false;   // that breach was the radio range: home = the dongle
  bool manualBlock_ = false;     // the plane took over: manual needs the switch released first
  float rateRange_ = 0.0f, rateRangeRate_ = 0.0f;  // range-rate homing
  uint32_t rateRangeMs_ = 0;
  bool rateValid_ = false;
  uint32_t linkLostMs_ = 0;      // LINK_RECOVER: when the link was lost
  bool rcWasHealthy_ = false;
  bool linkRecoverUsed_ = false;
  bool rolloutOwnHeading_ = false;   // landed > 20 deg off the runway heading: gentle steering  // LINK_RECOVER already used since the pilot last flew
  uint32_t linkBackSinceMs_ = 0; // LINK_RECOVER: link healthy again since
  void runControllers(const FcSensorFrame& s, float dt, Efforts& e);
  void runInflightCal(float dt, Efforts& e);
  void checkCrash(const FcSensorFrame& s);
  void applyAvoidance();
  void resetControllers();
  bool isFlyingPhase(uint8_t ph) const;
  bool rcModeSwitchManual(const FcSensorFrame& s) const;
  void updateLeds(FcOutputs& out);
  void fillStatus(const FcSensorFrame& s, float dtMs);

  // --- configuration ---
  Params p_;
  bool paramsOk_;
  EventSink sink_;
  void* sinkCtx_;

  // --- estimators / controllers ---
  AttitudeEstimator att_;
  AltitudeEstimator alt_;
  Pid rollPid_, pitchPid_, vzPid_, spdPid_, sinkThrPid_;

  // --- time ---
  uint32_t nowMs_;
  uint32_t lastUs_;
  bool firstUpdate_;
  uint32_t phaseStartMs_;
  uint32_t flightStartMs_;

  // --- sensor health ---
  uint32_t lastImuMs_, lastBaroMs_, lastRangeMs_, lastAirspeedMs_, lastRcMs_;
  bool imuHealthy_, baroHealthy_, rangeHealthy_, airspeedHealthy_, rcHealthy_;
  uint32_t rangeResumeMs_ = 0;  // rangefinder restarted after a pause, waiting for its first sample
  bool rangeWasPaused_ = false;
  bool rcEverSeen_;
  float batteryV_;
  float batteryA_;      // A from the current sensor, < 0 if none
  // fly-by-wire, take-off performance, landing gear
  FlyByWire fbw_;
  FbwCommand fbwCmd_;
  TakeoffInfo tk_;
  uint32_t tkCalcMs_;
  float rollAccelSum_, rollPredSum_;
  uint32_t rollAccelN_;
  bool v1Passed_, v2Reached_, accelChecked_, runwayEndWarned_;
  float touchdownPitch_;
  float landHdg_ = 0.0f;         // landing direction (take-off heading or its reciprocal, into wind)
  bool landChosen_ = false;
  float rolloutHdg_ = 0.0f;      // roll-out steering target (moves if weathervaning wins)
  uint32_t steerSatSinceMs_ = 0;
  float prevSteerErr_ = 0.0f;
  float rolloutElev_ = 0.0f;     // roll-out elevator (tail-dragger), slewed
  uint32_t tailDownSinceMs_ = 0;  // roll-out: full up elevator since
  float armPitch_ = 0.0f;       // attitude it was armed in (resting on its wheels)
  bool gearCmdDown_, gearPilotDown_;
  uint32_t gearMoveMs_;
  uint8_t gearRetries_;
  uint8_t bounces_ = 0;          // this landing: back in the air after touchdown
  uint32_t bounceSinceMs_ = 0;
  bool wingDown_ = false;        // roll-out: a wing going down, no spoilers
  bool lastGearDownCmd_;
  float baroTempC_;
  void updateGear(const FcSensorFrame& s);
  bool gearReady() const;
  float gearPosition(uint16_t raw) const;
  bool gearJammed_;
  float brakeV_;        // ground speed estimate while braking, m/s
  bool brakeActive_;
  float brakeRev_ = 0.0f;       // reverse throttle now, 0..1
  float brakeK_ = 1.0f;         // reverse thrust needed / worked out, learned while braking
  float brakeWay_ = 0.0f;       // rolled since the touchdown, m
  bool brakeAbort_ = false;     // rejected take-off: as hard as it can
  float brakeEnd() const;
  float brakeWanted() const;    // deceleration to stop in time, m/s2
  uint8_t gearCalStage_;
  uint32_t gearCalMs_;
  float airDensity() const;
  uint32_t motorFailSinceMs_;  // high throttle with no current since
  float rangeStuckAt_ = 0.0f;
  bool rangeRejected_ = false;   // rangefinder disagrees with the barometer
  uint32_t rangeAgreeSinceMs_ = 0;
  uint32_t brakeStillSinceMs_ = 0;
  bool airRestartPending_ = false;
  float groundPressureRef_ = 0.0f;
  void glidePitch();             // motor-off glide: pitch holds glide speed
  bool canReverse() const;       // reverse-thrust braking allowed now
  bool magYawInit_;
#if FC_REDUNDANCY
  SensorManager smgr_;
  FcSensorFrame sel_;   // the frame after sensor selection
#endif
  bool glideForced_;    // "glide" command: glide down even if glide_failsafe = 0
  uint32_t battLowSinceMs_, battCritSinceMs_;
  uint32_t faults_;

  // --- calibration ---
  bool calibrated_;
  bool calibRequested_;
  bool calibMoved_;     // "moved during calibration" has been said
  GyroCal gyroCal_;
  float calibPressure_;
  uint16_t calibPressureCount_;
  float gyroBias_[3];
  float tiltAtCalibDeg_;

  // --- derived measurements ---
  float gyro_[3];       // bias-corrected
  float accel_[3];
  uint32_t navQuietSinceMs_ = 0;  // gyro and accelerometer quiet since (0 = moving)
  uint8_t dlStatePrev_ = 0, dlRechecksPrev_ = 0, fitReopensPrev_ = 0, dlMovesPrev_ = 0, dlCheckPrev_ = 0;
  float fitApart_ = 0.0f;  // m between the re-check fit and the located dongle (for the event)
  float airspeed_;      // m/s, < 0 if unavailable
  float agl_;           // m
  bool aglFromRange_;
  float lastRangeAgl_;
  // Ground-relative height and climb rate from the rangefinder and the
  // accelerometer only (no barometer), for the flare and the touchdown.
  float gH_ = 0.0f, gVz_ = 0.0f;
  bool gOk_ = false;
  float climbRateForControl() const;
  float runwayAccel() const;
  float pressureLp_;

  // --- mission state ---
  uint8_t phase_;
  uint8_t mission_;
  uint8_t phaseBeforeUpset_;
  bool armed_;
  bool airborne_;
  bool needArmRelease_;
  uint32_t armHoldStartMs_;
  bool armHolding_;
  bool rotated_;
  uint32_t fullPowerMs_;
  uint32_t liftoffCandidateMs_;
  uint32_t touchdownCandidateMs_;
  uint32_t quietSinceMs_;
  uint32_t upsetClearSinceMs_;
  CircuitLeg leg_;
  uint32_t legStartMs_;
  float headingRef_;    // runway heading at arming (rad, gyro-relative)
  bool missionTimeUp_;
  bool landingStarted_;
  bool manualWasActive_;

  // --- setpoints for the controllers ---
  float rollSp_, pitchSp_, vzSp_, altSp_, hdgSp_;
  float rollCmd_ = 0.0f, pitchCmd_ = 0.0f, vzCmd_ = 0.0f;  // what the loops follow: the setpoints, eased
  bool easing_ = false;     // the three above run on from the last cycle
  int8_t turnSide_ = 0;     // a turn of nearly 180 deg goes on this way round
  float turnError(float err);
  bool easeSetpoints() const;
  bool useHeading_, useAlt_, useVz_, useSpeed_;
  bool powerForSink_;  // descend: fixed pitch, throttle controls sink rate
  float speedSp_;
  float thrTarget_, thrCur_;
  float pitchMinLim_, pitchMaxLim_;
  YawMode yawMode_;
  bool controlsActive_;   // false => neutral surfaces
  bool manual_;
  float manualRoll_, manualPitch_, manualYaw_, manualThr_;

  // --- in-flight calibration ---
  InflightCal cal_;
  bool tuneTurning_;
  bool lowEnergy_;          // stall protection active
  uint32_t stillSinceMs_;   // crash detection: motionless near the ground since
  bool bankThr_ = false;    // circling: more throttle in a bank
  bool ecoUsed_ = false;    // the tuned speed sets the throttle
  int avoidKind_;           // 0 none, 1 climb, 2 left, 3 right
  uint32_t avoidUntilMs_;
  float avoidHdg_;
  float avoidAlt_;
  uint32_t lowEnergySinceMs_, lowEnergyOkSinceMs_;
  float tuneHdg_;
  bool tuneLane_;            // ... on two lanes over the ground (position known)
  float tuneN0_, tuneE0_;    // start of the first lane
  uint32_t tuneLegMs_;

  // --- visual-inertial navigation ---
  pilink::Health piHealth_;
  uint32_t piHealthMs_ = 0;
  bool piWasAlive_ = false;
  bool piWasUv_ = false;
  bool piWasHot_ = false;
  uint8_t vioResetSeq_ = 0;   // counts up: the Pi starts VIO again
  uint8_t relearnsPrev_ = 0;
  uint32_t relearnMs_ = 0, vioResetMs_ = 0;
  bool vioMedium_ = false;    // auto quality: medium settings in use
  bool noBaroVioAlt_ = false; // flying on VIO height (no barometer)
#if FC_NAV
  NavFilter nav_;
  EcoSpeed eco_;
  void runEco(float dt);
  bool ecoWant_ = false, ecoSlow_ = false, ecoLowPrev_ = false;
  uint32_t navStepMs_ = 0;
  uint8_t navModePrev_ = NAV_OFF;
  void runNav(float dt);
  bool vioHeightUsable() const;
  // Staying within FTM reach in autonomous flight (search, orbit, circuit,
  // tune): turn back past 80 % of the reach, resume under 60 %.
  FtmReach ftmReach_;
  bool reachBack_ = false, reachOut_ = false;
  float reachRange_ = 0.0f;
  void updateReach();
  int8_t reachSteer(float* v) const;
  bool nearTakeoff() const;
  void fallbackCentre(float* cN, float* cE) const;
  void applySteer(int8_t kind, float v);
  float circleRoll(float cN, float cE, float R, float turn = 1.0f) const;  // turn: 1 clockwise, -1 the other way
  int8_t loiter(float* hdg, float* R, bool search);
  void sideCentre(float n, float e, float R, float* cN, float* cE) const;
  // The dongle search (SEARCH phase)
  bool wantSearch() const;
  static const float kEarlySearchAltM;
  int8_t searchMode_ = -1;      // -1 not started, 0 range band, 1 circle
  uint8_t searchBand_ = 0;      // band: 0 circling, 1 closing in, 2 opening out
  float searchHold_ = 0.0f;     // heading held while opening out
#endif
#if FC_NAV
  // --- flight plan (plan_flight.cpp) ---
  struct PlanFlight {
    uint8_t state = 0, why = 0;                    // PlanState, PlanEnd
    uint8_t cur = 0, lap = 0, stage = 0;           // stage: 0 on the way, 1 circling
    uint8_t retries = 0;
    float oN = 0.0f, oE = 0.0f;                    // the dongle, m from the take-off point
    PathLeg way, after;                            // the path to this point, and on to the next (m from the dongle)
    bool noWay = false;                            // already inside the circle
    bool hasWay = false, hasAfter = false, best = false;  // best: made with the finished table
    float cross = 0.0f;                            // m beside it, right +
    float s = 0.0f, limitS = 0.0f, sAlt = 0.0f;    // m along it; time it may take; height it began at
    float togo = 0.0f, done = 0.0f, left = 0.0f, th = 0.0f, outAt = 0.0f;
    bool out = false;                              // circled enough, waiting for the way out
    uint32_t originMs = 0, posMs = 0, vioMs = 0, legMs = 0, circleMs = 0, wayMs = 0;
  };
  FlightPlan plan_;
  PlanPath path_;
  PlanFlight pf_;
  bool planEditable() const;
  bool planFlyable(bool report);
  void planOffset(uint8_t i, float* n, float* e) const;
  void startPlan();
  void planPath(bool flying);                      // the work of finding the path starts (again)
  // Where the plan may go, m from the dongle.
  class PlanGround final : public PathGround {
   public:
    explicit PlanGround(const FlightController& f) : f_(f) {}
    float room(float n, float e, float alt) const override;
    uint8_t areas() const override;
    bool area(uint8_t i, float alt, PathPose* a, PathPose* b) const override;

   private:
    const FlightController& f_;
  };
  PlanGround ground_{*this};
  float noFlyMargin(float dist) const;             // m to keep from an area dist m from the dongle
  bool dongleSpot(float* n, float* e) const;       // where the dongle is: located, or one place left
  void updateSpot();
  uint32_t spotMs_ = 0;                            // only one place left since
  bool planClearAhead(float vg) const;             // the path itself keeps clear of the areas
  void planWay();                                  // the path to this point from where the plane is
  bool planAfter(uint8_t* i, uint8_t* lap) const;  // the point after this one
  bool planFollow(float vg);                       // bank for the path; false: at its end
  void planLeg();
  void seek(const PathPose& from, bool after);
  void planSeek();
  PlanPath::Search seek_;
  bool seekAfter_ = false;
  float pathSig_ = 0.0f;                           // the settings the path was worked out with
  void planNext(bool on);                          // on: straight on along the path
  void endPlan(uint8_t why);
  void runPlan();
  // --- no-fly areas ---
  enum NoFlyAct { NOFLY_OFF = 0, NOFLY_WATCHING, NOFLY_TURNING, NOFLY_INSIDE, NOFLY_BLIND };
  NoFly noFly_;
  uint8_t nfAct_ = NOFLY_OFF, nfWhich_ = 0;
  int8_t nfSide_ = 0;
  bool nfPlaced_ = false, nfTold_ = false;
  float nfNear_ = 0.0f, nfCourse_ = 0.0f;
  uint32_t nfMs_ = 0, nfSeenMs_ = 0, nfEvMs_ = 0;
  void runNoFly();
#endif
  bool returnReq_ = false;      // "return": the mission is over, land
  void enterMission();          // after the climb (or the search): orbit, tune or circuit

  FcStatus st_;
};

}  // namespace fc

#endif  // FC_FLIGHT_CONTROLLER_H
