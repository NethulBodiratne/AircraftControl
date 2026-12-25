#include "flight_controller.h"
#include "range_geom.h"

#include <string.h>

#include "fc_math.h"

namespace fc {

namespace {
const uint32_t kImuTimeoutMs = 100;
const uint32_t kBaroTimeoutMs = 500;
const uint32_t kRangeTimeoutMs = 500;
const uint32_t kAirspeedTimeoutMs = 500;
const uint32_t kRcTimeoutMs = 500;
const uint32_t kArmingDelayMs = 1500;     // motor-start warning period
const uint32_t kBattPersistMs = 2000;     // voltage must stay low this long
const float kStillGyro = 0.08f;           // rad/s  (~4.6 deg/s)
const float kStillAccel = 0.6f;           // m/s^2 deviation from 1 g
const float kMaxCalibTiltDeg = 15.0f;
const uint16_t kRcManualUs = 1700;

bool finite3(const float v[3]) {
  for (int i = 0; i < 3; ++i) {
    if (!(v[i] == v[i]) || v[i] > 1e4f || v[i] < -1e4f) return false;
  }
  return true;
}
}  // namespace

FlightController::FlightController()
    : paramsOk_(false), sink_(0), sinkCtx_(0) {
  memset(&st_, 0, sizeof(st_));
  memset(&piHealth_, 0, sizeof(piHealth_));
}

void FlightController::begin() {
  loadDefaultParams(p_);
  applyParams();
  nowMs_ = 0;
  lastUs_ = 0;
  firstUpdate_ = true;
  phase_ = FC_PHASE_BOOT;
  phaseStartMs_ = 0;
  flightStartMs_ = 0;
  lastImuMs_ = lastBaroMs_ = lastRangeMs_ = lastAirspeedMs_ = lastRcMs_ = 0;
  imuHealthy_ = baroHealthy_ = rangeHealthy_ = airspeedHealthy_ = false;
  rcHealthy_ = rcEverSeen_ = false;
  batteryV_ = 0.0f;
  batteryA_ = -1.0f;
  motorFailSinceMs_ = 0;
  rangeRejected_ = false;
  rangeAgreeSinceMs_ = 0;
  brakeStillSinceMs_ = 0;
  airRestartPending_ = false;
  groundPressureRef_ = 0.0f;
  magYawInit_ = false;
  fbw_.reset();
  memset(&fbwCmd_, 0, sizeof(fbwCmd_));
  memset(&tk_, 0, sizeof(tk_));
  tk_.speeds = computeTakeoffSpeeds(p_, 1.225f);
  tkCalcMs_ = 0;
  rollAccelSum_ = rollPredSum_ = 0.0f;
  rollAccelN_ = 0;
  v1Passed_ = v2Reached_ = accelChecked_ = runwayEndWarned_ = false;
  touchdownPitch_ = 0.0f;
  gearCmdDown_ = gearPilotDown_ = true;
  gearMoveMs_ = 0;
  gearRetries_ = 0;
  lastGearDownCmd_ = true;
  gearJammed_ = false;
  brakeV_ = 0.0f;
  brakeActive_ = false;
  gearCalStage_ = 0;
  gearCalMs_ = 0;
  baroTempC_ = 20.0f;
#if FC_REDUNDANCY
  smgr_.reset();
#endif
  glideForced_ = false;
  battLowSinceMs_ = battCritSinceMs_ = 0;
  faults_ = 0;
  calibrated_ = false;
  calibRequested_ = true;
  calibMoved_ = false;
  calibPressure_ = 0.0f;
  calibPressureCount_ = 0;
  for (int i = 0; i < 3; ++i) {
    gyroBias_[i] = 0.0f;
    gyro_[i] = accel_[i] = 0.0f;
  }
  tiltAtCalibDeg_ = 0.0f;
  airspeed_ = -1.0f;
  agl_ = 0.0f;
  aglFromRange_ = false;
  lastRangeAgl_ = -1.0f;
  pressureLp_ = 0.0f;
  mission_ = FC_MISSION_NONE;
  phaseBeforeUpset_ = FC_PHASE_CRUISE;
  armed_ = airborne_ = false;
  needArmRelease_ = false;
  armHoldStartMs_ = 0;
  armHolding_ = false;
  rotated_ = false;
  fullPowerMs_ = liftoffCandidateMs_ = touchdownCandidateMs_ = 0;
  quietSinceMs_ = upsetClearSinceMs_ = 0;
  leg_ = LEG_TURN_DOWNWIND;
  legStartMs_ = 0;
  headingRef_ = 0.0f;
  missionTimeUp_ = landingStarted_ = manualWasActive_ = false;
  rollSp_ = pitchSp_ = vzSp_ = altSp_ = hdgSp_ = 0.0f;
  useHeading_ = useAlt_ = useVz_ = useSpeed_ = false;
#if FC_NAV
  ecoWant_ = ecoSlow_ = false;
#endif
  powerForSink_ = precise_ = bankThr_ = false;
  speedSp_ = 0.0f;
  thrTarget_ = thrCur_ = 0.0f;
  pitchMinLim_ = pitchMaxLim_ = 0.0f;
  yawMode_ = YAW_NONE;
  controlsActive_ = false;
  manual_ = false;
  manualRoll_ = manualPitch_ = manualYaw_ = manualThr_ = 0.0f;
  tuneTurning_ = false;
  lowEnergy_ = false;
  lowEnergySinceMs_ = lowEnergyOkSinceMs_ = 0;
  stillSinceMs_ = 0;
  avoidKind_ = 0;
  avoidUntilMs_ = 0;
  avoidHdg_ = 0.0f;
  avoidAlt_ = 0.0f;
  tuneHdg_ = 0.0f;
  tuneLane_ = false;
  tuneN0_ = tuneE0_ = 0.0f;
  tuneLegMs_ = 0;
  cal_.reset(0, p_);
  att_.reset();
  alt_.reset();
  resetControllers();
}

bool FlightController::applyParams() {
  const int code = validateParams(p_);
  paramsOk_ = (code == 0);
  if (!paramsOk_) {
    faults_ |= FC_FAULT_CONFIG;
    emit(EV_PARAMS_INVALID, static_cast<float>(code));
  } else {
    faults_ &= ~static_cast<uint32_t>(FC_FAULT_CONFIG);
  }
  att_.setGains(p_.att_kp, p_.att_ki);
  alt_.setGains(p_.alt_baro_kpos, p_.alt_baro_kvel);
  return paramsOk_;
}

void FlightController::emit(EventId id, float value) {
  if (sink_) sink_(sinkCtx_, nowMs_, id, value);
}

void FlightController::setPhase(uint8_t phase) {
  if (phase == FC_PHASE_ORBIT) handoffHome_ = false;
  if (phase == FC_PHASE_ROLLOUT && phase_ != FC_PHASE_ROLLOUT) {
    // after a landing: the landing heading; an aborted take-off: the runway's
    rolloutHdg_ = phase_ == FC_PHASE_TAKEOFF_ROLL ? headingRef_ : landHdg_;
    steerSatSinceMs_ = 0;
    prevSteerErr_ = 0.0f;
  }
  if (phase == phase_) return;
#if FC_NAV
  // (An upset recovery comes back to the plan.)
  if (pf_.state == PLAN_FLYING && phase != FC_PHASE_PLAN && phase != FC_PHASE_RECOVERY)
    endPlan(phase == FC_PHASE_MANUAL ? PLAN_END_PILOT : PLAN_END_SAFETY);
#endif
  if (phase == FC_PHASE_ROLLOUT) {  // ground speed to brake from
    brakeV_ = phase_ == FC_PHASE_TAKEOFF_ROLL
                  ? tk_.rollSpeed
                  : touchdownGroundSpeed();
    // (Speed sensor lost in flight and no camera: the ground speed is a guess,
    // and reverse thrust on a plane that has nearly stopped stands it on its
    // nose. It rolls out instead.)
    bool guess = (faults_ & FC_FAULT_AIRSPEED) && (faults_ & (FC_FAULT_BARO_BACKUP | FC_FAULT_BARO));
#if FC_NAV
    guess = guess && nav_.out().mode != NAV_VIO;
#endif
    brakeActive_ = armed_ && !guess && (p_.brake_spoiler_deg > 0.5f || canReverse());
    if (brakeActive_ && canReverse()) emit(EV_BRAKE, brakeV_);
    brakeRev_ = brakeWay_ = 0.0f;
    brakeK_ = 0.8f;
    brakeAbort_ = phase_ == FC_PHASE_TAKEOFF_ROLL;
  }
  phase_ = phase;
  phaseStartMs_ = nowMs_;
  emit(EV_PHASE, static_cast<float>(phase));
}

float FlightController::phaseTime() const {
  return static_cast<float>(nowMs_ - phaseStartMs_) * 0.001f;
}

void FlightController::requestCalibration() {
  if (!armed_) calibRequested_ = true;
}

bool FlightController::requestAvoid(int kind) {
  if (kind == 0) {
    avoidKind_ = 0;
    return true;
  }
  const bool ok = armed_ && airborne_ && !manual_ && kind >= 1 && kind <= 3 &&
                  (phase_ == FC_PHASE_CLIMB || phase_ == FC_PHASE_CRUISE ||
                   phase_ == FC_PHASE_ORBIT || phase_ == FC_PHASE_TUNE || phase_ == FC_PHASE_SEARCH || phase_ == FC_PHASE_PLAN);
  if (!ok) {
    emit(EV_AVOID_REFUSED, static_cast<float>(kind));
    return false;
  }
  avoidKind_ = kind;
  avoidUntilMs_ = nowMs_ + static_cast<uint32_t>(p_.avoid_time_s * 1000.0f);
  const float turn = p_.avoid_turn_deg * kDegToRad;
  avoidHdg_ = wrapPi(att_.yaw() + (kind == 2 ? -turn : kind == 3 ? turn : 0.0f));
  avoidAlt_ = maxf(altSp_, alt_.altitude()) + p_.avoid_climb_m;
  emit(EV_AVOID, static_cast<float>(kind));
  return true;
}

// Runs after the phase logic and before the controllers: bends the targets
// the phase chose, for avoid_time_s, then the phase takes over again.
void FlightController::applyAvoidance() {
  if (!avoidKind_) return;
  const bool stillOk = armed_ && airborne_ && !manual_ &&
                       (phase_ == FC_PHASE_CLIMB || phase_ == FC_PHASE_CRUISE ||
                        phase_ == FC_PHASE_ORBIT || phase_ == FC_PHASE_TUNE || phase_ == FC_PHASE_SEARCH || phase_ == FC_PHASE_PLAN);
  if (!stillOk || static_cast<int32_t>(nowMs_ - avoidUntilMs_) >= 0) {
    avoidKind_ = 0;
    emit(EV_AVOID_DONE);
    return;
  }
  if (avoidKind_ == 1) {
    useAlt_ = true;
    altSp_ = maxf(altSp_, avoidAlt_);
    thrTarget_ = maxf(thrTarget_, p_.thr_climb);
  } else {
    // Roll firmly into the turn, then hold the new heading.
    const float err = wrapPi(avoidHdg_ - att_.yaw());
    if (absf(err) > 15.0f * kDegToRad) {
      useHeading_ = false;
      rollSp_ = (err > 0.0f ? 1.0f : -1.0f) * minf(p_.avoid_bank_deg, p_.roll_max_deg) * kDegToRad;
    } else {
      useHeading_ = true;
      hdgSp_ = avoidHdg_;
    }
  }
}

bool FlightController::requestMagCal(bool start) {
#if FC_REDUNDANCY
  if (start) {
    if (armed_) return false;
    smgr_.startMagCal();
    return true;
  }
  if (smgr_.magCalRunning()) return smgr_.finishMagCal(p_);
#else
  (void)start;
#endif
  return false;
}

bool FlightController::requestMagMot(bool start) {
#if FC_REDUNDANCY
  if (!start) {
    smgr_.abortMagMot();
    return true;
  }
  if (armed_) return false;
  return smgr_.startMagMot(batteryA_ >= 0.0f);
#else
  (void)start;
  return false;
#endif
}

void FlightController::requestAirspeedZero() {
#if FC_REDUNDANCY
  smgr_.startAirspeedZero(nowMs_, 3000);
#endif
}

bool FlightController::requestGear(bool down) {
  if (p_.gear_type < 1.5f) return false;
  if (down) {
    gearPilotDown_ = true;
    gearCmdDown_ = true;
    return true;
  }
  if (!airborne_ || phase_ != FC_PHASE_MANUAL) return false;  // never on the ground
  gearPilotDown_ = false;
  return true;
}

bool FlightController::gearReady() const {
  return p_.gear_type < 1.5f || tk_.gear == 4;
}

// Reverse thrust on the ground: needs a bidirectional ESC, a working motor
// and the wheels down (after a gear-up landing the propeller is next to the
// ground, so it must stay still).
bool FlightController::canReverse() const {
  return p_.esc_3d > 0.5f && p_.brake_rev > 0.01f && gearReady() &&
         !(faults_ & FC_FAULT_MOTOR);
}

// Motor-off glide: pitch holds glide_speed_mps when the airspeed is known,
// otherwise a fixed glide attitude.
void FlightController::glidePitch() {
  if (airspeedHealthy_) {
    pitchSp_ = clampf(p_.glide_pitch_deg * kDegToRad +
                          0.03f * (airspeed_ - p_.glide_speed_mps),
                      p_.pitch_min_deg * kDegToRad, 4.0f * kDegToRad);
  } else {
    pitchSp_ = p_.glide_pitch_deg * kDegToRad;
  }
}

FlightController::AirState FlightController::airState() const {
  AirState a;
  for (int i = 0; i < 3; ++i) a.gyroBias[i] = gyroBias_[i];
  a.groundPressurePa = alt_.groundReference();
  a.headingRef = headingRef_;
  return a;
}

// The board restarted while flying (watchdog, crash, brown-out). There is
// no time and no stillness for a ground calibration: reuse the saved gyro
// bias and ground pressure, take the attitude from the accelerometer on
// the first IMU sample (good enough in a steady glide; the filter settles
// within seconds), arm in the air and glide down with the motor off.
void FlightController::airRestart(const AirState& a) {
  for (int i = 0; i < 3; ++i) gyroBias_[i] = (a.gyroBias[i] == a.gyroBias[i]) ? a.gyroBias[i] : 0.0f;
  groundPressureRef_ = a.groundPressurePa;
  headingRef_ = a.headingRef;
  airRestartPending_ = true;
}

float FlightController::airDensity() const {
  if (pressureLp_ > 50000.0f && pressureLp_ < 110000.0f)
    return pressureLp_ / (287.05f * (baroTempC_ + 273.15f));
  return 1.225f;
}

// Gear position 0 (up) .. 1 (down) from the servo's own potentiometer, or
// -1 when there is no usable reading: no feedback wire, not calibrated, or
// a reading far outside the calibrated travel (broken wire, shorted pin).
float FlightController::gearPosition(uint16_t raw) const {
  if (raw == FC_GEAR_FB_NONE) return -1.0f;
  const float up = p_.gear_fb_up, dn = p_.gear_fb_down;
  const float span = dn - up;
  if (absf(span) < 100.0f) return -1.0f;  // not calibrated
  const float pos = (static_cast<float>(raw) - up) / span;
  if (pos < -0.5f || pos > 1.5f) return -1.0f;
  return clampf(pos, 0.0f, 1.0f);
}

bool FlightController::requestGearCal() {
  if (p_.gear_type < 1.5f || armed_ || airborne_ || gearCalStage_ != 0) return false;
  gearCalStage_ = 1;
  gearCalMs_ = nowMs_;
  return true;
}

// Retractable landing gear: up after take-off, down for every landing.
// Its position is read back from the gear servo itself (no switch): down
// and locked when the servo reaches 90 % of its calibrated travel, jammed
// when it has not got there gear_transit_s + 0.5 s after the command.
void FlightController::updateGear(const FcSensorFrame& s) {
  if (p_.gear_type < 0.5f) { tk_.gear = 0; tk_.gearPos = 255; return; }
  if (p_.gear_type < 1.5f) { tk_.gear = 1; tk_.gearPos = 255; return; }
  const float h = aglFromRange_ ? agl_ : alt_.altitude();
  const uint32_t transitMs = static_cast<uint32_t>(p_.gear_transit_s * 1000.0f);
  // Bench calibration (disarmed, plane held off the ground): drive up, note
  // the reading, drive down, note the reading.
  if (gearCalStage_ != 0) {
    if (armed_ || airborne_) {
      gearCalStage_ = 0;
    } else if (nowMs_ - gearCalMs_ > transitMs + 700) {
      const bool ok = s.gear_fb != FC_GEAR_FB_NONE;
      if (gearCalStage_ == 1) {
        if (ok) p_.gear_fb_up = s.gear_fb;
        gearCalStage_ = ok ? 2 : 0;
        gearCalMs_ = nowMs_;
        if (!ok) emit(EV_GEAR_CAL, 0.0f);
      } else {
        if (ok) p_.gear_fb_down = s.gear_fb;
        gearCalStage_ = 0;
        const bool good = ok && absf(p_.gear_fb_down - p_.gear_fb_up) >= 100.0f;
        emit(EV_GEAR_CAL, good ? absf(p_.gear_fb_down - p_.gear_fb_up) : 0.0f);
      }
    }
  }
  // Up once clear of the ground in the climb or a holding pattern - unless
  // a retraction has already jammed this flight (then it stays down).
  if ((phase_ == FC_PHASE_CLIMB || phase_ == FC_PHASE_ORBIT || phase_ == FC_PHASE_TUNE ||
       phase_ == FC_PHASE_SEARCH || phase_ == FC_PHASE_PLAN) &&
      h > p_.gear_up_agl_m && !landingStarted_ && !gearJammed_)
    gearCmdDown_ = false;
  bool down;
  if (!airborne_) {
    down = gearCalStage_ != 1;  // weight on wheels: never retract (bench cal aside)
    gearCmdDown_ = gearPilotDown_ = true;
    if (!armed_) gearJammed_ = false;
  } else if (phase_ == FC_PHASE_MANUAL) {
    down = gearPilotDown_ || gearJammed_;
    if (!down && h < 0.5f * p_.gear_up_agl_m && alt_.climbRate() < -0.5f) {
      gearPilotDown_ = true;
      down = true;
      emit(EV_GEAR_AUTO_DOWN, h);
    }
  } else if (phase_ == FC_PHASE_APPROACH || phase_ == FC_PHASE_FLARE ||
             phase_ == FC_PHASE_EMERGENCY_LAND || phase_ == FC_PHASE_GLIDE_FAILSAFE ||
             phase_ == FC_PHASE_RECOVERY || landingStarted_) {
    down = true;
  } else {
    down = gearCmdDown_ || gearJammed_;  // downwind leg sets it (startLandingCircuit/CRUISE)
  }
  const bool wasDown = lastGearDownCmd_;
  if (down != wasDown) {
    gearMoveMs_ = nowMs_;
    lastGearDownCmd_ = down;
  }
  const uint32_t since = nowMs_ - gearMoveMs_;
  const bool moving = since < transitMs;
  const float pos = gearPosition(s.gear_fb);
  const bool fb = pos >= 0.0f;
  uint8_t st;
  if (down) {
    const bool locked = fb ? pos >= 0.9f : !moving;
    if (locked) st = 4;
    else if (since < transitMs + 500) st = 3;
    else st = 5;  // should be down by now, the servo says it is not
  } else {
    const bool up = fb ? pos <= 0.1f : !moving;
    if (up) {
      st = 2;
    } else if (since < transitMs + 500) {
      st = 3;
    } else {  // jammed on the way up: lower it again and leave it down
      st = 3;
      if (!gearJammed_) {
        gearJammed_ = true;
        emit(EV_GEAR_JAM, pos * 100.0f);
      }
    }
  }
  if (st != tk_.gear) {
    if (st == 4 && airborne_) emit(EV_GEAR_DOWN);
    if (st == 2) emit(EV_GEAR_UP);
  }
  tk_.gear = st;
  tk_.gearPos = fb ? static_cast<uint8_t>(pos * 100.0f + 0.5f) : 255;
}

bool FlightController::idle() const {
  return !armed_ && phase_ == FC_PHASE_DISARMED && !armHolding_ && !calibRequested_
#if FC_REDUNDANCY
         && !smgr_.magCalRunning() && !smgr_.magMotRunning()
#endif
      ;
}

bool FlightController::requestGlide() {
  if (!armed_ || !airborne_) {
    emit(EV_GLIDE_REFUSED);
    return false;
  }
  if (manual_) return false;  // the pilot is flying
  glideForced_ = true;
  avoidKind_ = 0;
  if (phase_ != FC_PHASE_EMERGENCY_LAND && phase_ != FC_PHASE_FLARE &&
      phase_ != FC_PHASE_GLIDE_FAILSAFE)
    enterEmergencyLand();
  else
    emit(EV_GLIDE_DOWN);
  return true;
}

const char* FlightController::requestReturn() {
  if (!armed_ || !airborne_) {
    emit(EV_RETURN_NO);
    return "not flying";
  }
  const bool own = phase_ == FC_PHASE_CLIMB || phase_ == FC_PHASE_SEARCH || phase_ == FC_PHASE_PLAN ||
                   phase_ == FC_PHASE_ORBIT || phase_ == FC_PHASE_TUNE || phase_ == FC_PHASE_LINK_RECOVER ||
                   phase_ == FC_PHASE_MANUAL || (phase_ == FC_PHASE_CRUISE && !landingStarted_ && leg_ < LEG_G_JOIN);
  if (!own) emit(EV_RETURN_NO);
  if (!own) return phase_ == FC_PHASE_CRUISE || phase_ == FC_PHASE_APPROACH || phase_ == FC_PHASE_FLARE ? "already landing" : "not now";
  if (manual_) {  // it takes over from the pilot, as at the geofence
    manual_ = false;
    manualBlock_ = true;
    resetControllers();
  }
  emit(EV_RETURN);
  returnReq_ = true;
  missionTimeUp_ = true;
  manualWasActive_ = false;
  fenceReturn_ = false;
#if FC_NAV
  if (phase_ == FC_PHASE_PLAN) endPlan(PLAN_END_PILOT);
#endif
  if (phase_ != FC_PHASE_CLIMB) setPhase(FC_PHASE_ORBIT);  // a climb is finished first
  return nullptr;
}

void FlightController::requestDisarm(bool force) {
  if (armed_ && (!airborne_ || force)) disarm();
}

bool FlightController::isFlyingPhase(uint8_t ph) const {
  switch (ph) {
    case FC_PHASE_CLIMB:
    case FC_PHASE_CRUISE:
    case FC_PHASE_ORBIT:
    case FC_PHASE_TUNE:
    case FC_PHASE_SEARCH:
    case FC_PHASE_PLAN:
    case FC_PHASE_LINK_RECOVER:
    case FC_PHASE_APPROACH:
    case FC_PHASE_FLARE:
    case FC_PHASE_RECOVERY:
    case FC_PHASE_EMERGENCY_LAND:
    case FC_PHASE_GLIDE_FAILSAFE:
      return true;
    default:
      return false;
  }
}

bool FlightController::rcModeSwitchManual(const FcSensorFrame& s) const {
  return rcHealthy_ && s.rc_us[RC_MODE] >= kRcManualUs;
}

void FlightController::resetControllers() {
  rollPid_.reset();
  pitchPid_.reset();
  vzPid_.reset();
  spdPid_.reset();
  sinkThrPid_.reset();
}

// ---------------------------------------------------------------------------
// Main cycle
// ---------------------------------------------------------------------------
void FlightController::update(const FcSensorFrame& raw, uint32_t nowUs,
                              FcOutputs& out) {
  float dt;
  if (firstUpdate_) {
    dt = 0.005f;
    firstUpdate_ = false;
    emit(EV_BOOT);
  } else {
    dt = static_cast<float>(nowUs - lastUs_) * 1e-6f;
  }
  lastUs_ = nowUs;
  nowMs_ = nowUs / 1000u;
  const float dtMs = dt * 1000.0f;
  dt = clampf(dt, 0.0005f, 0.05f);

#if FC_REDUNDANCY
  // Pick healthy sensors, cross-check the redundant ones.
  {
    float v = -1.0f;
#if FC_NAV
    if (!airborne_) v = phase_ == FC_PHASE_TAKEOFF_ROLL ? tk_.rollSpeed : phase_ == FC_PHASE_ROLLOUT ? maxf(brakeV_, 0.0f) : 0.0f;
    else if (nav_.out().mode != 0) v = clampf(nav_.out().va, 0.8f * tk_.speeds.vs, 35.0f);
#endif
    smgr_.setAirspeedGuess(v);
  }
  smgr_.process(raw, sel_, p_, nowMs_, dt, airborne_, att_.roll(), att_.pitch());
  float evValue = 0.0f;
  for (int ev = smgr_.takeEvent(&evValue); ev != 0; ev = smgr_.takeEvent(&evValue))
    emit(static_cast<EventId>(ev), evValue);
  faults_ &= ~static_cast<uint32_t>(FC_FAULT_IMU_BACKUP | FC_FAULT_BARO_BACKUP |
                                    FC_FAULT_DISAGREE | FC_FAULT_MAG);
  faults_ |= smgr_.faultBits();
  if (p_.mag_use > 0.5f && p_.mag_field > 0.05f && !smgr_.headingValid())
    faults_ |= FC_FAULT_MAG;
  const FcSensorFrame& s = sel_;
#else
  const FcSensorFrame& s = raw;
#endif

  updateHealth(s);
  if (airRestartPending_ && imuHealthy_) {
    airRestartPending_ = false;
    att_.reset();
    att_.setGains(p_.att_kp, p_.att_ki);
    att_.initFromAccel(s.accel);
    alt_.reset();
    if (groundPressureRef_ > 0.0f) alt_.setGroundReference(groundPressureRef_);
    calibrated_ = true;
    calibRequested_ = false;
    magYawInit_ = true;
    armed_ = true;
    airborne_ = true;
    flightStartMs_ = nowMs_;
    mission_ = FC_MISSION_NONE;
    landingStarted_ = true;
    glideForced_ = true;
    needArmRelease_ = true;
    resetControllers();
    emit(EV_AIR_RESTART);
    enterEmergencyLand();
  }
  updateEstimates(s, dt);
  runSafetyChecks(s);
  runStateMachine(s, dt);
  updateGear(s);
#if FC_NAV
  runNav(dt);
  runEco(dt);
#endif
  // Take-off speeds: refreshed every second on the ground (density follows
  // the barometer), frozen from the start of the roll.
  if (!armed_ && nowMs_ - tkCalcMs_ > 1000) {
    tkCalcMs_ = nowMs_;
    tk_.speeds = computeTakeoffSpeeds(p_, airDensity());
  }
  tk_.fbwStab = (phase_ == FC_PHASE_MANUAL && fbwCmd_.stabilized) ? 1 : 0;
  checkCrash(s);
#if FC_NAV
  updateSpot();
  runNoFly();
  if (path_.working()) {   // a slice a cycle; more while nothing else matters
    path_.slice(armed_ ? 1200 : 5000);
    path_.step();
  }
#endif
  applyAvoidance();

  Efforts e = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
  runControllers(s, dt, e);
  if (armed_ && (controlsActive_ || phase_ == FC_PHASE_MANUAL)) {
    e.roll += p_.trim_roll;    // learned trims (inflight_cal.h)
    e.pitch += p_.trim_pitch;
  }
  runInflightCal(dt, e);
  // Roll-out, tail dragger, slower than 3/4 of the rotate speed (it cannot
  // fly off again): full up elevator over half a second, pressing the tail
  // wheel down so it steers.
  // Near walking pace with a tailwind the air flows over the tail from
  // behind and up elevator would lift the tail (a nose-over): then neutral,
  // and stick forward once the tailwind is stronger than the ground speed.
  // Without a wind estimate (no VIO) it cannot tell: neutral below 3 m/s.
  // (Air speed decides, and the wheels must be down: pulled up earlier, or in
  // a hop, it lifts the plane off again.)
  const float airNow = airspeedHealthy_ && airspeed_ > brakeV_ ? airspeed_ : brakeV_ + (headKnown_ ? maxf(headWind_, 0.0f) : 2.0f);
  if (armed_ && phase_ == FC_PHASE_ROLLOUT && p_.tail_dragger > 0.5f && airNow < 0.88f * tk_.speeds.vs && !(aglFromRange_ && agl_ > 0.05f)) {
    float tgt = brakeV_ > 3.0f ? 1.0f : 0.0f;
#if FC_NAV
    if (nav().mode >= 1) {
      const float yaw = att_.yaw();
      const float tail = nav().wN * cosf(yaw) + nav().wE * sinf(yaw);  // wind along the nose, + = from behind
      tgt = brakeV_ > tail + 1.0f ? 1.0f : (tail > brakeV_ ? -0.6f : 0.0f);
    }
#endif
    if (tailDownSinceMs_ == 0) { tailDownSinceMs_ = nowMs_ ? nowMs_ : 1; rolloutElev_ = maxf(e.pitch, 0.0f); }
    rolloutElev_ += clampf(tgt - rolloutElev_, -2.0f * dt, 2.0f * dt);   // 0.5 s end to end
    e.pitch = rolloutElev_ > 0.0f ? maxf(e.pitch, rolloutElev_) : rolloutElev_;
  } else if (phase_ != FC_PHASE_ROLLOUT) {
    tailDownSinceMs_ = 0;
  }
  // Arming: only the rudder / tail wheel works (heading hold); ailerons and
  // elevator stay neutral unless the wind tips the plane (below).
  if (phase_ == FC_PHASE_ARMING) e.roll = e.pitch = 0.0f;
  // On the ground (arming, the roll before rotating, the roll-out): the
  // ailerons have little bite at these speeds, so a wing that starts to
  // go down gets the aileron against it, full at 6 deg; while arming, a
  // tail that lifts (wind from behind) gets up elevator, full 6 deg below
  // the attitude it was armed in.
  if (armed_ && !airborne_ &&
      (phase_ == FC_PHASE_ARMING || phase_ == FC_PHASE_ROLLOUT || phase_ == FC_PHASE_TAXI ||
       (phase_ == FC_PHASE_TAKEOFF_ROLL && !rotated_))) {
    const float roll = att_.roll();
    const bool bouncedUp = aglFromRange_ && agl_ > 0.15f;
    // Roll-out in a crosswind (the navigation's wind estimate): hold the
    // upwind wing down a little, half aileron at 2 m/s across.
    float into = 0.0f;
#if FC_NAV
    if (phase_ == FC_PHASE_ROLLOUT && nav().mode >= 1) {
      const float yaw = att_.yaw();
      const float toRight = -nav().wN * sinf(yaw) + nav().wE * cosf(yaw);  // wind blowing towards the right wing
      into = clampf(-toRight / 4.0f, -0.5f, 0.5f);
    }
#endif
    if (absf(roll) > 1.5f * kDegToRad && !bouncedUp)
      e.roll = clampf(into - roll / (6.0f * kDegToRad) - 0.05f * gyro_[0], -1.0f, 1.0f);
    else if (phase_ == FC_PHASE_ROLLOUT && !bouncedUp)
      e.roll = into;
    // (Only while arming: after a landing the tail is still up at first,
    // which is not the wind lifting it.)
    const float lift = armPitch_ - att_.pitch();
    if (phase_ == FC_PHASE_ARMING && p_.tail_dragger > 0.5f && lift > 2.0f * kDegToRad)
      e.pitch = maxf(e.pitch, clampf((lift - 2.0f * kDegToRad) / (4.0f * kDegToRad), 0.0f, 1.0f));
  }
  // Not while bounced back into the air: ailerons up as spoilers there take
  // away the roll control and drop a wing.
  const bool bounced = aglFromRange_ && agl_ > 0.15f;
  // Nor while a wing is going down (crosswind gust on the roll-out): the
  // ailerons need their full travel to hold the wings level.
  // Until it is back within 2 deg: switching at one angle had the ailerons
  // flapping between spoilers and full roll several times a second.
  const float bank = absf(att_.roll());
  if (phase_ != FC_PHASE_ROLLOUT || bank < 2.0f * kDegToRad) wingDown_ = false;
  else if (bank > 4.0f * kDegToRad) wingDown_ = true;
  if (armed_ && phase_ == FC_PHASE_ROLLOUT && brakeActive_ && !bounced && !wingDown_) {
    e.spoiler = 1.0f;
    // taper the reverse thrust off as the plane slows, so it stops rather
    // than backing up while the propeller spins down
    if (canReverse()) e.throttle = -brakeRev_ * clampf((brakeV_ - brakeEnd()) / (brakeAbort_ ? 2.0f : 1.5f), 0.0f, 1.0f);
  }
  memset(&out, 0, sizeof(out));
  mix(p_, e, armed_, out);
  out.gear_down = lastGearDownCmd_ ? 1 : 0;
#if FC_REDUNDANCY
  if (smgr_.magMotRunning()) {
    if (armed_) {
      smgr_.abortMagMot();
    } else {  // compass motor test drives the motor while disarmed
      out.throttle = smgr_.magmotThrottle();
      out.servo_us[SERVO_ESC] = escPulse(p_, out.throttle);
    }
  }
#endif
  updateLeds(out);
  fillStatus(s, dtMs);
}

// ---------------------------------------------------------------------------
// Sensor health
// ---------------------------------------------------------------------------
void FlightController::updateHealth(const FcSensorFrame& s) {
  const bool valuesOk = finite3(s.gyro) && finite3(s.accel);
  if (s.imu_ok && s.imu_new && valuesOk) lastImuMs_ = nowMs_;
  const bool imuNow = s.imu_ok && valuesOk && lastImuMs_ != 0 &&
                      (nowMs_ - lastImuMs_) < kImuTimeoutMs;
  if (imuNow != imuHealthy_) {
    emit(imuNow ? EV_IMU_OK : EV_IMU_FAIL);
    imuHealthy_ = imuNow;
  }
  if (imuHealthy_) faults_ &= ~static_cast<uint32_t>(FC_FAULT_IMU);
  else faults_ |= FC_FAULT_IMU;

  if (s.baro_ok && s.baro_new && s.baro_pressure_pa > 30000.0f &&
      s.baro_pressure_pa < 120000.0f)
    lastBaroMs_ = nowMs_;
  const bool baroNow = s.baro_ok && lastBaroMs_ != 0 &&
                       (nowMs_ - lastBaroMs_) < kBaroTimeoutMs;
  if (baroHealthy_ && !baroNow) {
    emit(EV_BARO_FAIL);
    faults_ |= FC_FAULT_BARO;
  }
  baroHealthy_ = baroNow;

  if (s.range_paused) {
    // Stopped on purpose high in cruise (saves power; it sees nothing up
    // there): no height from it, and not a failure.
    rangeHealthy_ = false;
    lastRangeMs_ = 0;
    rangeResumeMs_ = 0;
    rangeWasPaused_ = true;
  } else {
    if (rangeWasPaused_) {  // first cycle after the restart
      rangeWasPaused_ = false;
      rangeResumeMs_ = nowMs_ ? nowMs_ : 1;
    }
    if (s.range_ok && s.range_new) {
      lastRangeMs_ = nowMs_;
      rangeResumeMs_ = 0;
    }
    const bool rangeNow = s.range_ok && lastRangeMs_ != 0 &&
                          (nowMs_ - lastRangeMs_) < kRangeTimeoutMs;
    // Restarted after a pause but nothing came within the timeout: failed.
    const bool noRestart = rangeResumeMs_ != 0 && nowMs_ - rangeResumeMs_ > 2 * kRangeTimeoutMs;
    if ((rangeHealthy_ && !rangeNow) || noRestart) {
      emit(EV_RANGE_FAIL);
      faults_ |= FC_FAULT_RANGE;
      rangeResumeMs_ = 0;
    }
    rangeHealthy_ = rangeNow;
  }

  if (s.airspeed_ok && s.airspeed_new) lastAirspeedMs_ = nowMs_;
  const bool aspdNow = s.airspeed_ok && lastAirspeedMs_ != 0 &&
                       (nowMs_ - lastAirspeedMs_) < kAirspeedTimeoutMs;
  if (airspeedHealthy_ && !aspdNow) {
    emit(EV_AIRSPEED_FAIL);
    faults_ |= FC_FAULT_AIRSPEED;
  }
  airspeedHealthy_ = aspdNow;

  if (s.rc_ok) {
    lastRcMs_ = nowMs_;
    rcEverSeen_ = true;
  }
  rcHealthy_ = rcEverSeen_ && (nowMs_ - lastRcMs_) < kRcTimeoutMs;

  if (s.current_ok && s.battery_a > -5.0f && s.battery_a < 200.0f) {
    batteryA_ = batteryA_ < 0.0f ? s.battery_a : batteryA_ + (s.battery_a - batteryA_) * 0.05f;
  } else {
    batteryA_ = -1.0f;
  }
  // Battery: 1 Hz low-pass, thresholds must persist before acting. Under
  // load the pack sags by I x R (pack, connectors, fuse, shunt): with a
  // current sensor the thresholds see the voltage the pack would have at
  // rest, so a long climb late in the flight does not read as an empty pack.
  if (s.battery_ok) {
    const float restV = s.battery_v + (batteryA_ > 0.0f ? batteryA_ * p_.batt_r_ohm : 0.0f);
    if (batteryV_ <= 0.0f) batteryV_ = restV;
    batteryV_ += (restV - batteryV_) * clampf(0.005f, 0.0f, 1.0f);
    if (batteryV_ < p_.batt_warn_v) {
      if (battLowSinceMs_ == 0) battLowSinceMs_ = nowMs_;
      if (nowMs_ - battLowSinceMs_ > kBattPersistMs &&
          !(faults_ & FC_FAULT_BATTERY_LOW)) {
        faults_ |= FC_FAULT_BATTERY_LOW;
        emit(EV_BATT_WARN, batteryV_);
      }
    } else {
      battLowSinceMs_ = 0;
    }
    if (batteryV_ < p_.batt_crit_v) {
      if (battCritSinceMs_ == 0) battCritSinceMs_ = nowMs_;
      if (nowMs_ - battCritSinceMs_ > kBattPersistMs &&
          !(faults_ & FC_FAULT_BATTERY_CRIT)) {
        faults_ |= FC_FAULT_BATTERY_CRIT;
        emit(EV_BATT_CRIT, batteryV_);
      }
    } else {
      battCritSinceMs_ = 0;
    }
  }
}

// ---------------------------------------------------------------------------
// Estimation
// ---------------------------------------------------------------------------
void FlightController::updateEstimates(const FcSensorFrame& s, float dt) {
  if (!imuHealthy_) return;
  for (int i = 0; i < 3; ++i) {
    gyro_[i] = s.gyro[i] - gyroBias_[i];
    accel_[i] = s.accel[i];
  }

  // Airspeed from differential pressure.
  if (airspeedHealthy_) {
    float rho = kRhoSeaLevel;
    if (baroHealthy_) {
      rho = s.baro_pressure_pa / (287.05f * (s.baro_temp_c + 273.15f));
      rho = clampf(rho, 0.6f, 1.5f);
    }
    const float dp = maxf(s.diff_pressure_pa, 0.0f);
    const float v = sqrtf(2.0f * dp / rho);
    airspeed_ = (airspeed_ < 0.0f) ? v : airspeed_ + (v - airspeed_) * 0.2f;
  } else {
    airspeed_ = -1.0f;
  }

  if (calibrated_) {
    float trust = 1.0f;
    if (phase_ == FC_PHASE_TAKEOFF_ROLL || phase_ == FC_PHASE_ROLLOUT ||
        phase_ == FC_PHASE_TAXI ||
        (phase_ == FC_PHASE_CLIMB && phaseTime() < 2.0f))
      trust = 0.05f;
    att_.setAccelTrustScale(trust);
    // Turn compensation needs the flight speed. Without a pitot tube: the
    // navigation's airspeed (from VIO, or its thrust-drag model while VIO is
    // missing: jumping back to the cruise speed there upset the bank), else the
    // cruise speed. Flying faster than the speed assumed here under-reads the
    // bank, and the plane then banks too far.
    float vComp = airspeed_;
    bool measured = vComp >= 0.0f;
    if (vComp < 0.0f && airborne_) {
      const float vc = p_.cruise_speed_mps;
      vComp = vc;
#if FC_NAV
      const NavOutput& no = nav_.out();
      if (no.mode == NAV_VIO || no.mode == NAV_DEADRECKON) vComp = clampf(no.va, 0.7f * vc, 2.0f * vc);
      measured = no.mode == NAV_VIO;
#endif
    }
#if FC_NAV
    const bool hint = airborne_ && !airspeedHealthy_ && nav_.out().vaDotOk;
    // 0.8 m/s^2 either way: 0.4 and 0.15 made the pitch angle on the approach
    // worse in the simulator (the thrust and drag model has errors too).
    att_.setAccelHint(hint ? nav_.out().vaDot : 0.0f, hint ? 0.8f : -1.0f);
#endif
    att_.update(gyro_, accel_, vComp, dt, measured);
#if FC_REDUNDANCY
    // Magnetometer heading: snap on the first fix, follow it quickly while
    // disarmed (the plane is being carried about), then only a slow pull in
    // flight so a bad sample cannot swing the heading.
    if (smgr_.headingValid()) {
      if (!magYawInit_ && !airborne_) att_.snapYaw(smgr_.heading());
      else att_.correctYaw(smgr_.heading(), armed_ ? p_.mag_gain : 2.0f, dt);
      magYawInit_ = true;
    }
#endif
  }

  // Vertical acceleration (earth frame, up +, gravity removed).
  Vec3 f = {accel_[0], accel_[1], accel_[2]};
  const Vec3 fn = att_.bodyToNed(f);
  const float accelUp = -(fn.z + kGravity);

  if (baroHealthy_) {
    pressureLp_ = (pressureLp_ <= 0.0f)
                      ? s.baro_pressure_pa
                      : pressureLp_ + (s.baro_pressure_pa - pressureLp_) * 0.05f;
    if (s.baro_temp_c > -40.0f && s.baro_temp_c < 85.0f) baroTempC_ = s.baro_temp_c;
  }

  // While parked, keep the altitude locked at zero and track slow
  // barometric changes (weather) in the ground reference.
  if (!armed_ || (!airborne_ && (phase_ == FC_PHASE_ARMING ||
                                 phase_ == FC_PHASE_TAXI ||
                                 phase_ == FC_PHASE_LANDED))) {
    alt_.holdOnGround(accelUp, dt);
    if (baroHealthy_ && pressureLp_ > 0.0f) alt_.setGroundReference(pressureLp_);
  } else {
    alt_.predict(accelUp, dt);
    // The pitot barometer standing in for the static one reads the total
    // pressure: without an airspeed to take the dynamic part off, it reads
    // several metres low at cruise. VIO's height is better then.
    bool baroUse = baroHealthy_;
#if FC_NAV
    if (baroUse && (faults_ & FC_FAULT_BARO_BACKUP) && !airspeedHealthy_ && vioHeightUsable())
      baroUse = false;
#endif
    if (baroUse) alt_.correctBaro(s.baro_pressure_pa);
#if FC_NAV
    else if (vioHeightUsable()) alt_.correctHeight(nav_.out().height);
    else if (airborne_) {
      // Climbing is where the nose points, less the angle of attack: from the
      // trim at cruise speed, more the slower it flies.
      const float vc = p_.cruise_speed_mps, v = nav_.out().mode != 0 ? clampf(nav_.out().va, 0.7f * vc, 2.0f * vc) : vc;
      alt_.correctClimb(v * sinf(att_.pitch() - p_.pitch_trim_deg * kDegToRad * vc * vc / (v * v)), dt);
    }
#endif
  }
  const bool baroAltLive = baroHealthy_ && alt_.hasReference() && armed_ &&
                           !(!airborne_ && (phase_ == FC_PHASE_ARMING || phase_ == FC_PHASE_TAXI ||
                                            phase_ == FC_PHASE_LANDED));

  // Height of the main wheels above the ground from the rangefinder:
  // the slant reading is turned into a vertical height with the attitude,
  // and the sensor's offset from the wheels (ahead of them, in the ventral
  // hatch) is rotated the same way. See core/range_geom.h.
  const Vec3 down = att_.downInBody();
  const float cosTilt = down.z;  // cos(roll)*cos(pitch)
  aglFromRange_ = false;
  // Cross-check against the barometer: a rangefinder that froze, sees a
  // bush or reads through a dirty window can be metres off. More than 3 m
  // apart -> ignore the rangefinder until they agree within 2 m for 1 s.
  // (Only while the barometric height is live, i.e. armed and off the
  // parking spot. Landing on ground 3 m higher or lower than the take-off
  // point also trips it: the flare then uses the barometer.)
  if (rangeHealthy_ && cosTilt > 0.8f && s.range_in_limits && baroAltLive) {
    const float h = rangeToWheelHeight(s.range_m, down, p_.range_dx_m, p_.main_half_track_m, p_.range_mount_m);
    const float diff = absf(alt_.baroAltitude() - h);
    // (With the static port lost and no airspeed the barometric height is the
    // poorer of the two: only what cannot be is ignored then.)
    const float most = (faults_ & FC_FAULT_BARO_BACKUP) && !airspeedHealthy_ ? 15.0f : 3.0f;
    if (!rangeRejected_ && diff > most) {
      rangeRejected_ = true;
      rangeAgreeSinceMs_ = 0;
      rangeStuckAt_ = h;
      faults_ |= FC_FAULT_RANGE;
      emit(EV_RANGE_DISAGREE, alt_.baroAltitude() - h);
    } else if (rangeRejected_) {
      // (a reading stuck at one value agrees by itself once the plane is low:
      // it must have moved)
      if (diff < most - 1.0f && absf(h - rangeStuckAt_) > 0.15f) {
        if (rangeAgreeSinceMs_ == 0) rangeAgreeSinceMs_ = nowMs_;
        if (nowMs_ - rangeAgreeSinceMs_ > 1000) {
          rangeRejected_ = false;
          emit(EV_RANGE_AGREE);
        }
      } else {
        rangeAgreeSinceMs_ = 0;
      }
    }
  }
  if (!armed_) rangeRejected_ = false;
  if (rangeHealthy_ && !rangeRejected_ && cosTilt > 0.8f) {
    if (s.range_in_limits) {
      const float h = rangeToWheelHeight(s.range_m, down, p_.range_dx_m, p_.main_half_track_m, p_.range_mount_m);
      lastRangeAgl_ = maxf(h, 0.0f);
      aglFromRange_ = true;
    } else if (lastRangeAgl_ >= 0.0f && lastRangeAgl_ < 0.35f) {
      // Reading fell BELOW the sensor's minimum range (TF-Luna: 0.2 m): we
      // are in the last few centimetres. Coast on the climb rate down to 0
      // instead of jumping to 0, so touchdown is not declared early.
      lastRangeAgl_ = maxf(0.0f, lastRangeAgl_ + minf(gOk_ ? gVz_ : alt_.climbRate(), 0.0f) * dt);
      aglFromRange_ = true;
    } else {
      lastRangeAgl_ = -1.0f;  // above max range
    }
  }
  if (aglFromRange_) {
    agl_ = lastRangeAgl_;
    const float maxCorr = baroHealthy_ ? 3.0f : 8.0f;
    if (armed_ && agl_ < maxCorr && (alt_.hasReference() || !baroHealthy_)) {
#if FC_REDUNDANCY
      if ((faults_ & FC_FAULT_BARO_BACKUP) && !airspeedHealthy_ && baroHealthy_) smgr_.teachGuess(alt_.baroAltitude() - agl_, dt);
#endif
      if (!baroHealthy_ && absf(alt_.altitude() - agl_) > 3.0f) alt_.setHeight(agl_);
      alt_.correctRange(agl_);
    }
  } else {
    agl_ = alt_.altitude();
  }
  // Near the ground the barometer lags and is disturbed by ground effect,
  // which made the flare read the sink rate about 0.1 m/s too low. A second
  // filter uses only the rangefinder and the accelerometer.
  if (aglFromRange_ && armed_ && airborne_) {
    if (!gOk_) {
      gH_ = agl_;
      gVz_ = alt_.climbRate();
      gOk_ = true;
    } else {
      const float a = clampf(accelUp, -30.0f, 30.0f) - alt_.accelBias();
      gH_ += gVz_ * dt + 0.5f * a * dt * dt;
      gVz_ += a * dt;
      const float e = agl_ - gH_;
      gH_ += 4.0f * e * dt;
      gVz_ += 5.0f * e * dt;
    }
  } else {
    gOk_ = false;
  }
}

// Acceleration along a level runway from the forward specific force.
// Ground speed when the wheels touch, to brake from. Too high would leave the
// reverse thrust on after the plane has stopped and push it backwards, so
// without a camera the headwind of the take-off roll is taken off (measured
// with a pitot; 2 m/s assumed without one).
float FlightController::touchdownGroundSpeed() const {
#if FC_NAV
  const NavOutput& no = nav_.out();
  if (no.mode == NAV_VIO) return sqrtf(no.vN * no.vN + no.vE * no.vE);
#endif
  const float va = airspeedHealthy_ ? airspeed_ : 1.1f * tk_.speeds.vs;
  const float head = headKnown_ ? maxf(headWind_ * cosf(wrapPi(att_.yaw() - headingRef_)), 0.0f) : 2.0f;
  return maxf(va - head, 0.0f);
}

// Ground speed at which the reverse thrust ends. Without the camera the speed is
// a guess after a landing (the headwind is only assumed): it ends earlier then
// and the plane rolls out, rather than being pushed backwards onto its nose.
float FlightController::brakeEnd() const { return brakeVio_ || brakeAbort_ ? 0.5f : 2.2f; }

// How hard to brake on the ground. A rejected take-off: fully, the runway left
// is what V1 was computed with. A landing: evenly over the runway there is up to
// brake_stop_frac of it, never softer than brake_mps2. Worked out again all the
// time, so weak reverse thrust or a tailwind brings in more by itself.
float FlightController::brakeWanted() const {
  if (brakeAbort_ || p_.brake_mps2 < 0.05f) return 100.0f;
#if FC_NAV
  // Wind across: it turns the plane into itself while it rolls, off the side of
  // a narrow runway. A short roll matters more there than a gentle one.
  if (onSpot_ && absf(-nav_.out().wN * sinf(landHdg_) + nav_.out().wE * cosf(landHdg_)) > 1.2f) return 100.0f;
#endif
  float left = p_.brake_stop_frac * tk_.speeds.runwayLen - 3.0f - brakeWay_;  // place not known: touched down 3 m in
#if FC_NAV
  if (onSpot_) {
    float x, y;
    toRunway(&x, &y);
    const float len = homeLength();
    left = p_.brake_stop_frac * len - p_.tail_edge_m - x - minf(landBlind(), 0.35f * len);
  }
#endif
  return maxf(p_.brake_mps2, brakeV_ * brakeV_ / (2.0f * maxf(left, 0.3f)));
}

float FlightController::runwayAccel() const {
  const float th = att_.pitch();
  return (accel_[0] - kGravity * sinf(th)) / maxf(cosf(th), 0.5f);
}

float FlightController::climbRateForControl() const {
  return (gOk_ && agl_ < 3.0f) ? gVz_ : alt_.climbRate();
}

// ---------------------------------------------------------------------------
// Calibration: the aircraft must stand still for GyroCal::kWindowMs, and be
// seen to (gyro_cal.h: a slow steady turn must not pass for the gyro's zero)
// ---------------------------------------------------------------------------
void FlightController::runCalibration(const FcSensorFrame& s) {
  if (phase_ != FC_PHASE_CALIBRATING) {
    setPhase(FC_PHASE_CALIBRATING);
    emit(EV_CALIB_START);
    if (p_.as_src > 0.5f) requestAirspeedZero();
    gyroCal_.reset();
    calibMoved_ = false;
    calibPressureCount_ = 0;
    calibPressure_ = 0.0f;
  }
  if (!imuHealthy_) {
    gyroCal_.reset();
    return;
  }
  const GyroCal::Result r = stillWindow(s);
  if (r == GyroCal::MOVED) {
    if (!calibMoved_) emit(EV_CALIB_MOVED);  // once, not every window
    calibMoved_ = true;
    calibPressureCount_ = 0;
    calibPressure_ = 0.0f;
    return;
  }
  if (baroHealthy_ && s.baro_new) {
    calibPressure_ += s.baro_pressure_pa;
    ++calibPressureCount_;
  }
  if (r != GyroCal::REST) return;

  const float* a = gyroCal_.accel();
  for (int i = 0; i < 3; ++i) gyroBias_[i] = gyroCal_.gyro()[i];
  att_.reset();
  att_.setGains(p_.att_kp, p_.att_ki);
  att_.initFromAccel(a);
  magYawInit_ = false;
  const float an = sqrtf(sqf(a[0]) + sqf(a[1]) + sqf(a[2]));
  const float cosTilt = an > 0.1f ? -a[2] / an : 0.0f;
  tiltAtCalibDeg_ = acosf(clampf(cosTilt, -1.0f, 1.0f)) * kRadToDeg;
  if (tiltAtCalibDeg_ > kMaxCalibTiltDeg) {
    faults_ |= FC_FAULT_NOT_LEVEL;
    emit(EV_CALIB_NOT_LEVEL, tiltAtCalibDeg_);
  } else {
    faults_ &= ~static_cast<uint32_t>(FC_FAULT_NOT_LEVEL);
  }
  alt_.reset();
  if (calibPressureCount_ > 0) {
    pressureLp_ = calibPressure_ / calibPressureCount_;
    alt_.setGroundReference(pressureLp_);
  }
  calibrated_ = true;
  calibRequested_ = false;
  const float biasDps = sqrtf(sqf(gyroBias_[0]) + sqf(gyroBias_[1]) +
                              sqf(gyroBias_[2])) * kRadToDeg;
  emit(EV_CALIB_DONE, biasDps);
  setPhase(FC_PHASE_DISARMED);
  gyroCal_.reset();
}

GyroCal::Result FlightController::stillWindow(const FcSensorFrame& s) {
#if FC_REDUNDANCY
  const bool compass = smgr_.headingValid();
  const float heading = compass ? smgr_.heading() : 0.0f;
#else
  const bool compass = false;
  const float heading = 0.0f;
#endif
  return gyroCal_.add(nowMs_, s.gyro, s.accel, heading, compass, s.imu_new != 0);
}

// Calibrated and waiting on the ground: the gyro's zero moves while the board
// warms up (minutes, up to a few tenths of a degree per second). Every quiet
// window takes it again.
void FlightController::followGyroZero(const FcSensorFrame& s) {
  if (!imuHealthy_) {
    gyroCal_.reset();
    return;
  }
  if (stillWindow(s) == GyroCal::REST) gyroCal_.refine(gyroBias_);
}

// ---------------------------------------------------------------------------
// Safety checks that can override the mission
// ---------------------------------------------------------------------------
void FlightController::runSafetyChecks(const FcSensorFrame& s) {
  const bool rcFell = rcWasHealthy_ && !rcHealthy_;
  rcWasHealthy_ = rcHealthy_;
  // ---- Pilot override (highest priority while armed) ----
  // After the plane took over (geofence) the pilot must release manual
  // before taking it again.
  if (manualBlock_ && !rcModeSwitchManual(s)) manualBlock_ = false;
  const bool wantManual = armed_ && phase_ != FC_PHASE_ARMING &&
                          rcModeSwitchManual(s) && !manualBlock_;
  if (wantManual && !manual_) {
    manual_ = true;
    manualWasActive_ = true;
    linkRecoverUsed_ = false;
  critReachMs_ = 0;
    emit(EV_MANUAL_ON);
    setPhase(FC_PHASE_MANUAL);
  } else if (manual_ && !wantManual && armed_) {
    manual_ = false;
    resetControllers();
    if (!rcHealthy_) {
      emit(EV_RC_LOST);
      faults_ |= FC_FAULT_RC_LOST;
    } else {
      emit(EV_MANUAL_OFF);
    }
    if (airborne_) {
      // Hand-off from pilot: hold current altitude in an orbit, then land
      // with the failsafe descending orbit (no position knowledge).
      altSp_ = clampf(alt_.altitude(), 5.0f, p_.max_alt_m - 1.0f);
      missionTimeUp_ = false;
      // Link lost while hand-flown: first climb, head home and wait for it
      // (link_wait_s); the failsafe landing only if it does not come back.
      if (!rcHealthy_) enterLinkRecover();
      else setPhase(FC_PHASE_ORBIT);
    } else {
      setPhase(FC_PHASE_ROLLOUT);
    }
  }
#if FC_NAV
  checkFence();
  updateReach();
#endif
  if (manual_) return;

  if (!armed_) return;

  // ---- Link lost just after the ground station let go ----
  // Its stick frames stop first (back to auto after 0.5 s: the hand-off
  // orbit), the link counts as lost 0.5 s later: same step as above.
  // Once per hand-flown stretch: a link flickering at the edge of its range
  // must not restart the wait over and over.
  if (rcFell && airborne_ && manualWasActive_ && phase_ == FC_PHASE_ORBIT && !linkRecoverUsed_)
    enterLinkRecover();

  // ---- IMU failure ----
  if (!imuHealthy_) {
    if (airborne_) {
      if (phase_ != FC_PHASE_GLIDE_FAILSAFE) setPhase(FC_PHASE_GLIDE_FAILSAFE);
    } else {
      disarm();
    }
    return;
  }
  if (phase_ == FC_PHASE_GLIDE_FAILSAFE) {
    // IMU came back: land with the descending orbit.
    enterEmergencyLand();
  }

  const float rollDeg = att_.roll() * kRadToDeg;
  const float pitchDeg = att_.pitch() * kRadToDeg;

  // ---- Battery ----
  if (faults_ & FC_FAULT_BATTERY_CRIT) {
    if (!airborne_) {
      if (phase_ == FC_PHASE_TAKEOFF_ROLL || phase_ == FC_PHASE_TAXI ||
          phase_ == FC_PHASE_ARMING) {
        disarm();
        return;
      }
    } else if (phase_ != FC_PHASE_EMERGENCY_LAND && phase_ != FC_PHASE_FLARE &&
               phase_ != FC_PHASE_APPROACH && phase_ != FC_PHASE_RECOVERY) {
#if FC_NAV
      if (!stretchHome())
#endif
        enterEmergencyLand();
    }
  }
  if ((faults_ & FC_FAULT_BATTERY_LOW) && airborne_) missionTimeUp_ = true;

  // ---- Motor / ESC failure: throttle up, but the pack gives no current ----
  // At the tuned speed the throttle stays near 0.4. There a turning motor still
  // draws well over the limit, unless the air drives the propeller: too fast for
  // the throttle. So a lower throttle counts while the propeller must be pulling.
  bool pulling = st_.throttle > 0.5f;
#if FC_NAV
  if (!pulling && st_.throttle > 0.33f && eco_.ok()) {
    const float vp = (p_.air_prop_speed_mps > 0.0f ? p_.air_prop_speed_mps : p_.prop_speed_mps) * st_.throttle /
                     maxf(p_.thr_climb, 0.1f);
    pulling = eco_.speed() < 0.55f * vp;
  }
#endif
  if (armed_ && airborne_ && p_.motor_fail_a > 0.0f && batteryA_ >= 0.0f &&
      pulling && batteryA_ < p_.motor_fail_a) {
    if (motorFailSinceMs_ == 0) motorFailSinceMs_ = nowMs_;
    if (nowMs_ - motorFailSinceMs_ > 2000u && !(faults_ & FC_FAULT_MOTOR)) {
      faults_ |= FC_FAULT_MOTOR;
      emit(EV_MOTOR_FAIL, batteryA_);
      glideForced_ = true;  // no thrust: glide down, never try to climb
      avoidKind_ = 0;
      if (phase_ != FC_PHASE_EMERGENCY_LAND && phase_ != FC_PHASE_FLARE &&
          phase_ != FC_PHASE_GLIDE_FAILSAFE)
        enterEmergencyLand();
    }
  } else {
    motorFailSinceMs_ = 0;
  }

  // ---- Barometer lost in the air: altitude would drift, land now ----
  // (With vio_use_alt the plane carries on while VIO supplies the height;
  // losing VIO as well then lands it.)
  bool heightFromVio = false;
#if FC_NAV
  heightFromVio = !baroHealthy_ && vioHeightUsable();
#endif
  if (airborne_ && heightFromVio && !noBaroVioAlt_) emit(EV_VIO_HEIGHT, alt_.altitude());
  noBaroVioAlt_ = airborne_ && heightFromVio;
  if (airborne_ && !baroHealthy_ && !heightFromVio && phase_ != FC_PHASE_EMERGENCY_LAND &&
      phase_ != FC_PHASE_FLARE && phase_ != FC_PHASE_APPROACH &&
      phase_ != FC_PHASE_RECOVERY) {
    enterEmergencyLand();
  }

  // ---- Flight time ----
  if (airborne_ && flightStartMs_ != 0) {
    const float ft = static_cast<float>(nowMs_ - flightStartMs_) * 0.001f;
    if (ft > p_.max_flight_s && !(faults_ & FC_FAULT_FLIGHT_TIME)) {
      faults_ |= FC_FAULT_FLIGHT_TIME;
      emit(EV_FLIGHT_TIME);
      missionTimeUp_ = true;
    }
    // (Time enough for one more circuit.)
    if (ft > p_.max_flight_s + 150.0f && phase_ != FC_PHASE_EMERGENCY_LAND &&
        phase_ != FC_PHASE_FLARE && phase_ != FC_PHASE_APPROACH &&
        phase_ != FC_PHASE_RECOVERY) {
      enterEmergencyLand();
    }
  }

  // ---- Attitude upset ----
  if (airborne_ && phase_ != FC_PHASE_RECOVERY &&
      (absf(rollDeg) > p_.upset_roll_deg ||
       absf(pitchDeg) > p_.upset_pitch_deg)) {
    phaseBeforeUpset_ = phase_;
    faults_ |= FC_FAULT_UPSET;
    emit(EV_UPSET, rollDeg);
    upsetClearSinceMs_ = 0;
    resetControllers();
    setPhase(FC_PHASE_RECOVERY);
  }
}

// ---------------------------------------------------------------------------
// Mission state machine: decides WHAT to do; runControllers decides HOW.
// ---------------------------------------------------------------------------
void FlightController::enterEmergencyLand() {
  landingStarted_ = true;
  resetControllers();
  setPhase(FC_PHASE_EMERGENCY_LAND);
  if (p_.glide_failsafe > 0.5f || glideForced_) emit(EV_GLIDE_DOWN);
#if FC_NAV
  gl_.active = 0;
  glSide_ = glLearnT_ = 0.0f;
#endif
}

#if FC_NAV
bool FlightController::glideState(glide::State* s) const {
  const NavOutput& no = nav_.out();
  if (!guidedPossible() || !(baroHealthy_ || aglFromRange_)) return false;
  const float vg = sqrtf(no.vN * no.vN + no.vE * no.vE), w = sqrtf(no.wN * no.wN + no.wE * no.wE);
  s->n = no.pN;
  s->e = no.pE;
  s->chi = vg > 3.0f ? atan2f(no.vE, no.vN) : att_.yaw();
  // Above the take-off point, where the runway is, not above whatever hill
  // is below the plane now.
  s->h = (baroHealthy_ ? alt_.altitude() : agl_) - p_.flare_agl_m;
  s->va = p_.glide_speed_mps;
  s->wN = no.wN;
  s->wE = no.wE;
  s->ld = gl_.ld;
  s->r = clampf(sqf(s->va + w) / (kGravity * 0.466f), 28.0f, 90.0f);  // 25 deg of bank
  return true;
}

// Fills gl_: the first of runway, take-off point and beside the dongle that is
// in reach with the height margin.
void FlightController::planGlide(float margin) {
  glide::State s;
  gl_.src = 0;
  gl_.need = gl_.len = 0.0f;
  if (!glideState(&s)) {
    gl_.have = 0.0f;
    return;
  }
  gl_.have = s.h;
  const NavOutput& no = nav_.out();
  const bool dl = no.dlState == DL_LOCKED;
  float missing = glide::kNever;
  for (uint8_t src = 1; src <= 3; ++src) {
    float n = 0.0f, e = 0.0f, hdg = headingRef_;
    if (src == 2) homeRunway(&n, &e, &hdg);
    int ways = src == 2 ? 10 : 2;  // the take-off point: across it as well, if neither runway direction works
    float len = tk_.speeds.runwayLen;
    if (src == 1) {
      if (!rwyKnown_ || rwyHere_ || !dl) continue;
      n = no.dlN + rwyDN_;
      e = no.dlE + rwyDE_;
      hdg = rwyHdg_;
    } else if (src == 3) {
      // Someone stands at the dongle: pass it 35 m to the side, facing the wind.
      if (!dl) continue;
      hdg = sqf(s.wN) + sqf(s.wE) > 1.0f ? atan2f(-s.wE, -s.wN) : atan2f(no.dlE - s.e, no.dlN - s.n);
      ways = 2;
      len = 0.0f;
    }
    glide::Path pick;
    float pickNeed = glide::kNever, pickTail = 0.0f;
    for (int w = 0; w < ways; ++w) {
      if (w >= 2 && w % 2 == 0 && pickNeed < glide::kNever) break;
      float h = hdg, tn = n, te = e;
      if (src == 3) {
        const float side = w ? -35.0f : 35.0f;
        tn = no.dlN - side * sinf(hdg);
        te = no.dlE + side * cosf(hdg);
      } else if (w >= 2) {
        h = wrapPi(hdg + (w % 2 ? kPi : 0.0f) + 0.628f * static_cast<float>(w / 2));
      } else if (w) {
        h = wrapPi(hdg + kPi);
        tn = n + len * cosf(hdg);
        te = e + len * sinf(hdg);
      }
      const float tail = s.wN * cosf(h) + s.wE * sinf(h);
      const float fl = kGlideFloatS * maxf(glide::groundSpeed(s, h), 3.0f);
      const glide::Path p = glide::shortest(s, tn - fl * cosf(h), te - fl * sinf(h), h);
      if (!p.ok || p.need * margin > s.h) {
        missing = minf(missing, p.need * margin - s.h);
        continue;
      }
      // Into the wind if both ends are in reach.
      if (pickNeed >= glide::kNever || tail < pickTail) {
        pick = p;
        pickNeed = p.need;
        pickTail = tail;
      }
    }
    if (pickNeed < glide::kNever) {
      gl_.src = src;
      pick = glide::fit(s, pick.n, pick.e, pick.hdg, margin);
      gl_.path = pick;
      gl_.need = pick.need;
      gl_.len = pick.len;
      return;
    }
  }
  if (missing < glide::kNever * 0.5f) gl_.need = s.h + missing;
}

// The glide ratio this plane really has today: air distance flown against
// height (and speed) given up, over 4 s stretches; the share of a bank taken off.
void FlightController::learnGlide(float dt) {
  const NavOutput& no = nav_.out();
  if (!baroHealthy_) {
    glLearnT_ = 0.0f;
    return;
  }
  const float va = airspeedHealthy_ ? airspeed_ : no.va;
  const float eh = alt_.altitude() + va * va / (2.0f * kGravity);
  if (glLearnT_ <= 0.0f) {
    glLearnT_ = glLearnS_ = glLearnK_ = 0.0f;
    glLearnH_ = eh;
  }
  glLearnT_ += dt;
  glLearnS_ += va * dt;
  glLearnK_ += (1.0f + (glide::kTurnSink - 1.0f) * sqf(att_.roll() / 0.436f)) * dt;
  if (glLearnT_ > 4.0f) {
    const float drop = glLearnH_ - eh;
    if (drop > 0.5f) gl_.ld += 0.4f * (clampf(glLearnS_ * glLearnK_ / (glLearnT_ * drop), 4.0f, 16.0f) - gl_.ld);
    glLearnT_ = 0.0f;
  }
}

// Under way: the same landing worked out again from here. Fails: a little low,
// the old path still leads closer than circling down would.
void FlightController::keepGlide() {
  glide::State s;
  if (!glideState(&s)) return;
  gl_.have = s.h;
  const glide::Path p = glide::fit(s, gl_.path.n, gl_.path.e, gl_.path.hdg, 1.0f);
  if (!p.ok) {  // a little short now: keep flying the path, but say what it costs from here
    if (p.need < glide::kNever * 0.5f) {
      gl_.need = p.need;
      gl_.len = p.len;
    }
    return;
  }
  gl_.path = p;
  gl_.need = p.need;
  gl_.len = p.len;
}

// Battery critical, but no landing place in glide range yet: the last of the
// battery is worth more flying towards home than circling down where it is.
// For kStretchMs at most, only when that is enough to get in range, and only
// while the pack still holds up. true = still flying there.
bool FlightController::stretchHome() {
  const uint32_t kStretchMs = 20000u;
  if (p_.glide_home < 0.5f || manual_ || glideForced_ || (faults_ & FC_FAULT_MOTOR) || !(batteryV_ > p_.batt_crit_v - 0.45f)) return false;
  if (gl_.src || !(gl_.need > 0.0f)) return false;  // in range: motor off now; or no idea where home is
  float home;
  if (!homeHeading(&home)) return false;
  if (!critReachMs_) {
    if ((gl_.need * 1.12f - gl_.have) * p_.glide_ld > 0.001f * kStretchMs * p_.cruise_speed_mps) return false;  // too far for that
    critReachMs_ = nowMs_ ? nowMs_ : 1;
    emit(EV_BATT_REACH, gl_.need - gl_.have);
    fenceReturn_ = true;  // straight home, no waiting for a link
    fenceToDongle_ = false;
    altSp_ = clampf(alt_.altitude(), 5.0f, p_.max_alt_m - 1.0f);
    resetControllers();
    setPhase(FC_PHASE_LINK_RECOVER);
  }
  return phase_ == FC_PHASE_LINK_RECOVER && nowMs_ - critReachMs_ < kStretchMs;
}

// Motor off: along the planned path. false = nothing in reach, circle down.
bool FlightController::flyGlide(float dt) {
  if (p_.glide_home < 0.5f) return false;
  learnGlide(dt);
  // Circling down: another heading may bring a spot into reach, look on.
  if (gl_.active == 5 && nowMs_ - glPlanMs_ >= 400) {
    glPlanMs_ = nowMs_;
    planGlide(1.08f);
    if (gl_.src) {
      emit(EV_GLIDE_HOME, gl_.src);
      gl_.active = gl_.path.a1 > 0.12f ? 1 : 2;
    }
  }
  if (gl_.active == 5) return false;
  glide::State s;
  if (!glideState(&s)) {
    if (gl_.active == 4) return true;  // short final: hold what it has
    gl_.active = 0;
    return false;
  }
  const float vg = maxf(sqrtf(sqf(nav_.out().vN) + sqf(nav_.out().vE)), 3.0f);
  // Up to the turn onto final the path is worked out again five times a
  // second from where the plane is.
  if (gl_.active == 0 || (gl_.active <= 2 && nowMs_ - glPlanMs_ >= 200)) {
    glPlanMs_ = nowMs_;
    const bool first = gl_.active == 0;
    if (first) planGlide(1.08f);
    else keepGlide();
    if (!gl_.src) {
      emit(EV_GLIDE_SHORT, maxf(gl_.need - gl_.have, 0.0f));
      gl_.active = 5;
      return false;
    }
    if (first) emit(EV_GLIDE_HOME, gl_.src);
    gl_.active = gl_.path.a1 > 0.12f ? 1 : 2;
  }
  const glide::Path& p = gl_.path;
  gl_.have = s.h;
  if (gl_.active <= 2) {
    const float left = (p.t2N - s.n) * cosf(p.psi) + (p.t2E - s.e) * sinf(p.psi);
    // More height than any path uses up: swing out to the side, the way home
    // grows until it fits.
    const float over = s.h - p.need;
    if (over > (glSide_ == 0.0f ? 3.5f : 2.5f) && s.h > 5.0f) {
      if (glSide_ == 0.0f) glSide_ = -p.s2;
      rollSp_ = lineRoll(0.0f, p.psi + glSide_ * clampf(0.15f * over, 0.3f, 1.5f), 25.0f);
      return true;
    }
    glSide_ = 0.0f;
    if (gl_.active == 1) rollSp_ = circleRoll(p.c1N, p.c1E, s.r, p.s1);
    else rollSp_ = lineRoll(0.0f, p.psi, 25.0f);
    if (gl_.active == 2 && left < 0.6f * vg) gl_.active = 3;
  }
  if (gl_.active == 3) {
    rollSp_ = circleRoll(p.c2N, p.c2E, s.r, p.s2);
    // Off the circle when it points at the final, unless there is still a
    // whole circle's height to lose.
    const float turn = glide::norm2pi(p.s2 * wrapPi(p.hdg - s.chi));
    const float final = glide::lossStraight(s, p.lf, p.hdg);
    const float circle = glide::lossTurn(s, p.hdg, 2.0f * kPi, p.s2);
    if ((turn < 0.45f || turn > 6.0f) && s.h < final * 1.05f + circle) gl_.active = 4;
  }
  if (gl_.active == 4) {
    const float c = cosf(p.hdg), sn = sinf(p.hdg), dN = s.n - p.n, dE = s.e - p.e;
    const float x = dN * c + dE * sn, y = -dN * sn + dE * c;
    const bool low = s.h < 3.0f;
    rollSp_ = lineRoll(y, p.hdg, s.h < 1.5f ? 8.0f : 25.0f, low ? 0.05f : 1.05f);
    // Too high: a steeper, faster glide costs height over the same ground.
    const float over = s.h - glide::lossStraight(s, maxf(-x, 0.0f), p.hdg);
    if (over > 0.5f && s.h > 2.0f) pitchSp_ -= clampf(0.03f * over, 0.0f, 0.14f);
    gl_.need = glide::lossStraight(s, maxf(-x, 0.0f), p.hdg);
    gl_.len = maxf(-x, 0.0f);
    landHdg_ = p.hdg;
  }
  hdgSp_ = landHdg_;
  return true;
}
#endif

#if FC_NAV
// Geofence (fence_r_m from the take-off point, fence_range_m radio range to
// the dongle): outside for 2 s while airborne -> the plane takes over and
// flies back (the LINK_RECOVER phase, without waiting for a link), then the
// hand-off orbit once back inside with a 20 % margin. Also keeps the range
// rate for homing without a position.
void FlightController::checkFence() {
  const NavOutput& no = nav_.out();
  // Range rate (from measured ranges, FTM or RSSI), over ~1 s steps.
  if (no.measRange > 0.0f && no.measAgeMs < 2000u && (no.measSrc == 1 || no.measSrc == 2)) {
    if (!rateRangeMs_ || nowMs_ - rateRangeMs_ > 5000u) {
      rateRangeMs_ = nowMs_;
      rateRange_ = no.measRange;
      rateValid_ = false;
    } else if (nowMs_ - rateRangeMs_ >= 1000u) {
      const float r = (no.measRange - rateRange_) / (static_cast<float>(nowMs_ - rateRangeMs_) * 0.001f);
      rateRangeRate_ = rateValid_ ? rateRangeRate_ + (r - rateRangeRate_) * 0.5f : r;
      rateValid_ = true;
      rateRangeMs_ = nowMs_;
      rateRange_ = no.measRange;
    }
  } else if (rateRangeMs_ && nowMs_ - rateRangeMs_ > 5000u) {
    rateValid_ = false;
  }
  if (!armed_ || !airborne_ || (p_.fence_r_m <= 0.0f && p_.fence_range_m <= 0.0f)) {
    fenceSinceMs_ = 0;
    return;
  }
  const bool landingOrFailing = phase_ == FC_PHASE_APPROACH || phase_ == FC_PHASE_FLARE ||
                                phase_ == FC_PHASE_ROLLOUT || phase_ == FC_PHASE_EMERGENCY_LAND ||
                                phase_ == FC_PHASE_GLIDE_FAILSAFE || phase_ == FC_PHASE_RECOVERY;
  const float d = sqrtf(no.pN * no.pN + no.pE * no.pE);
  const bool posOk = no.mode == NAV_VIO || no.mode == NAV_DEADRECKON;
  const bool rangeFresh = no.measRange > 0.0f && no.measAgeMs < 3000u && (no.measSrc == 1 || no.measSrc == 3);
  const bool outHome = p_.fence_r_m > 0.0f && posOk && d > p_.fence_r_m;
  const bool outRange = p_.fence_range_m > 0.0f && rangeFresh && no.measRange > p_.fence_range_m;
  if (critReachMs_ && phase_ == FC_PHASE_LINK_RECOVER) return;  // battery critical, on the way into glide range
  if (fenceReturn_ && phase_ == FC_PHASE_LINK_RECOVER) {
    // Flying back: inside again with a margin -> hand-off orbit.
    const bool inHome = p_.fence_r_m <= 0.0f || !posOk || d < 0.8f * p_.fence_r_m;
    const bool inRange = p_.fence_range_m <= 0.0f || !rangeFresh || no.measRange < 0.8f * p_.fence_range_m;
    if (inHome && inRange) {
      fenceReturn_ = false;
      emit(EV_FENCE_BACK);
      altSp_ = clampf(alt_.altitude(), 5.0f, p_.max_alt_m - 1.0f);
      setPhase(FC_PHASE_ORBIT);
    }
    return;
  }
  if (landingOrFailing || phase_ == FC_PHASE_LINK_RECOVER || !(outHome || outRange)) {
    fenceSinceMs_ = 0;
    return;
  }
  if (!fenceSinceMs_) fenceSinceMs_ = nowMs_ ? nowMs_ : 1;
  if (nowMs_ - fenceSinceMs_ < 2000u) return;
  fenceSinceMs_ = 0;
  emit(EV_FENCE, outRange ? no.measRange : d);
  fenceToDongle_ = outRange && !outHome;
  if (manual_) {
    manual_ = false;
    manualBlock_ = true;
    resetControllers();
  }
  enterLinkRecover(true);
}
#endif

// After the climb, or after the dongle search: the selected mission.
void FlightController::enterMission() {
  if (mission_ == FC_MISSION_ORBIT || returnReq_) {
    setPhase(FC_PHASE_ORBIT);
#if FC_NAV
  } else if (mission_ == FC_MISSION_PLAN) {
    startPlan();
#endif
  } else if (mission_ == FC_MISSION_TUNE) {
    tuneTurning_ = false;
    tuneHdg_ = headingRef_;
    tuneLane_ = false;
    tuneLegMs_ = nowMs_;
    setPhase(FC_PHASE_TUNE);
#if FC_NAV
  } else if (waitForRunway()) {
    // A circuit to a runway not confirmed yet: circle beside it first.
    missionTimeUp_ = true;
    setPhase(FC_PHASE_ORBIT);
#endif
  } else {
    // Circuit: fly the downwind leg first, then land.
    startLandingCircuit();
  }
}

#if FC_NAV
// Search when there is a dongle (an FTM session has succeeded this flight)
// that is not located yet, and searching is allowed (ftm_acquire_s > 0).
// Only before the orbit: the circuit and the tuning racetrack start from the
// climb-out on the runway line, and after a search they would not (an
// approach not lined up with the runway, a racetrack among the trees).
// Lowest height at which the climb hands over to the search early (beyond
// 80 % of FTM's reach): the 2 m wing dips ~0.5 m at 30 deg of bank.
const float FlightController::kEarlySearchAltM = 5.0f;

bool FlightController::wantSearch() const {
  const bool flightMission = mission_ == FC_MISSION_ORBIT || mission_ == FC_MISSION_PLAN || (mission_ == FC_MISSION_CIRCUIT && p_.land_at > 1.5f);
  float n, e;
  if (mission_ == FC_MISSION_PLAN && dongleSpot(&n, &e)) return false;   // good enough to begin on
  return flightMission && p_.ftm_acquire_s > 0.0f && ftmReach_.any && nav_.out().dlState != DL_LOCKED;
}

// Clockwise circle of radius R round (cN, cE), as a bank command: the
// track wanted is the tangent, turned in or out by the distance from the
// circle (fully toward the centre 25 m+ outside); the bank is what that
// circle needs at the ground speed now (v^2 / gR, faded out away from the
// circle) plus hdg_kp x the ground-track error. At most 30 deg (roll_max_deg
// if lower): at 20 deg a 50 m circle cannot be held downwind in 4 m/s.
float FlightController::circleRoll(float cN, float cE, float R, float turn) const {
  const NavOutput& no = nav_.out();
  const float dN = no.pN - cN, dE = no.pE - cE;
  const float d = sqrtf(dN * dN + dE * dE);
  const float th = atan2f(dE, dN);
  const float corr = clampf(atan2f(d - R, 25.0f), -0.5f * kPi, 0.5f * kPi);
  const float chiWant = wrapPi(th + turn * (0.5f * kPi + corr));
  const float vg = sqrtf(no.vN * no.vN + no.vE * no.vE);
  const float chi = vg > 3.0f ? atan2f(no.vE, no.vN) : att_.yaw();
  const float ff = atan2f(vg * vg, kGravity * maxf(R, 10.0f)) * cosf(corr);
  const float lim = minf(30.0f, p_.roll_max_deg) * kDegToRad;
  return clampf(turn * ff + p_.hdg_kp * wrapPi(chiWant - chi), -lim, lim);
}

// The centre of a circle of radius R that touches (n, e) and lies on the
// circuit side (right of the take-off heading: the circuit turns right, and
// that is the side kept clear of obstacles).
void FlightController::sideCentre(float n, float e, float R, float* cN, float* cE) const {
  *cN = n - R * sinf(headingRef_);
  *cE = e + R * cosf(headingRef_);
}

// Where to loiter (the search, the orbit). Every circle lies on the circuit
// side of the point it is about (sideCentre). 1 = a circle (*hdg is the bank
// command, radius *R):
// round the located dongle (orbit_r_m); before the lock, with VIO and a
// ground ring, round the take-off point - in the search the largest circle
// keeping a dongle anywhere on the ring within 70 % of the reach (at least
// 40 m), in the orbit orbit_r_m if the ring is under 60 % of the reach.
// 2 = the range band [search_rmin_m, search_rmax_frac x reach] steers
// (*hdg). 0 = a plain constant-bank circle (inside the band, or no dongle).
int8_t FlightController::loiter(float* hdg, float* R, bool search) {
  const NavOutput& no = nav_.out();
  *R = 0.0f;
  if (!ftmReach_.any) return 0;  // no dongle this flight: the plain orbit
  const float reach = ftmReach_.reach;
  float cN, cE;
  if (no.dlState == DL_LOCKED && no.mode != NAV_LOST) {
    *R = p_.orbit_r_m;
    sideCentre(no.dlN, no.dlE, *R, &cN, &cE);
    *hdg = circleRoll(cN, cE, *R);
    return 1;
  }
  if (no.mode == NAV_VIO && no.dlR0 > 0.0f) {
    if (search) {
      // The circle touches the take-off point and lies on the circuit
      // side: its far side is 2R from the take-off point, so a dongle
      // anywhere on the ring stays within 70 % of the reach if 2R + r0 is.
      const float dz = alt_.altitude() - p_.anchor_up_m;
      const float slant = 0.7f * reach;
      const float horiz = slant > absf(dz) ? sqrtf(slant * slant - dz * dz) : 0.0f;
      *R = 0.5f * (horiz - no.dlR0);
      if (*R < 40.0f) *R = 0.0f;
    } else if (no.dlR0 < 0.6f * reach) {
      *R = p_.orbit_r_m;
    }
    if (*R > 0.0f) {
      sideCentre(0.0f, 0.0f, *R, &cN, &cE);
      *hdg = circleRoll(cN, cE, *R);
      return 1;
    }
  }
  // Range band: circle while inside; close in by the range rate above it;
  // fly straight out below it.
  float r;
  const float rMax = p_.search_rmax_frac * reach;
  const float rMin = minf(p_.search_rmin_m, 0.5f * rMax);
  if (ftmReach_.fresh(nowMs_, &r)) {
    if (searchBand_ == 0 && r > rMax) searchBand_ = 1;
    else if (searchBand_ == 1 && r < 0.5f * (rMin + rMax)) searchBand_ = 0;
    else if (searchBand_ == 0 && r < rMin) {
      searchBand_ = 2;
      searchHold_ = att_.yaw();
    } else if (searchBand_ == 2 && r > rMin + 10.0f) searchBand_ = 0;
  }
  if (searchBand_ == 1 && rateValid_ && no.measAgeMs < 3000u) {
    *hdg = rateRangeRate_ < -1.0f ? att_.yaw() : wrapPi(att_.yaw() + 1.0f);
    return 2;
  }
  if (searchBand_ == 2) {
    *hdg = searchHold_;
    return 2;
  }
  return 0;
}

void FlightController::ftmSession(bool ok, float range, bool countable) {
  if (ftmReach_.session(nowMs_, ok, range, countable && airborne_, p_.ftm_reach_m))
    emit(EV_REACH_SHORT, ftmReach_.reach);
}

// The range judged against the reach (slant): to the located dongle, else
// the last FTM range (at most 5 s old). Out of reach (sessions failing, none
// good for 5 s) counts as beyond it. Turn back past 80 %, resume under 60 %.
void FlightController::updateReach() {
  const NavOutput& no = nav_.out();
  if (ftmReach_.reach > p_.ftm_reach_m) ftmReach_.reach = p_.ftm_reach_m;
  float r = 0.0f;
  bool have = false;
  if (no.dlState == DL_LOCKED && no.dlHoriz >= 0.0f) {
    const float dz = alt_.altitude() - p_.anchor_up_m;
    r = sqrtf(no.dlHoriz * no.dlHoriz + dz * dz);
    have = true;
  } else {
    have = ftmReach_.fresh(nowMs_, &r);
  }
  reachRange_ = have ? r : 0.0f;
  reachOut_ = airborne_ && ftmReach_.out(nowMs_);
  if (!armed_ || !airborne_) {
    reachBack_ = false;
    return;
  }
  const float reach = ftmReach_.reach;
  if (!reachBack_) {
    if ((reachOut_ || (have && r > 0.8f * reach))) {
      reachBack_ = true;
      const bool autonomous = phase_ == FC_PHASE_SEARCH || phase_ == FC_PHASE_ORBIT ||
                              phase_ == FC_PHASE_CRUISE || phase_ == FC_PHASE_TUNE;
      if (autonomous && !manualWasActive_) emit(EV_REACH_BACK, have ? r : reach);
    }
  } else if (!reachOut_ && have && r < 0.6f * reach) {
    reachBack_ = false;
  } else if (!reachOut_ && no.dlState != DL_LOCKED && have && r < 0.8f * reach && nearTakeoff() &&
             (no.mode == NAV_VIO || no.mode == NAV_DEADRECKON)) {
    // Before the lock, circling the take-off point with ranges arriving:
    // the search (or the orbit's band) takes over again.
    reachBack_ = false;
  }
}

// Which way is back into reach (1 = *v a heading, 2 = *v a bank command,
// 0 = nothing usable). The located dongle. Before the lock: the locator's
// leading guess once it holds half the weight, while FTM ranges arrive
// (out of reach nothing would correct a wrong one - a mirror image - and
// the plane could chase it); else, with a position (VIO or dead
// reckoning), the take-off point - FTM reached the dongle from there on the
// ground - circling it (orbit_r_m) once there; with no position at all,
// the range rate.
int8_t FlightController::reachSteer(float* v) const {
  const NavOutput& no = nav_.out();
  float rf;
  const bool ftmFresh = ftmReach_.fresh(nowMs_, &rf);
  float cN, cE;
  if (no.mode != NAV_LOST && no.dlState == DL_LOCKED) {
    sideCentre(no.dlN, no.dlE, p_.orbit_r_m, &cN, &cE);   // the orbit's circle
    *v = atan2f(cE - no.pE, cN - no.pN);
    return 1;
  }
  if (no.mode != NAV_LOST && no.dlState == DL_ACQUIRE && no.dlLeadW >= 0.5f && ftmFresh) {
    *v = atan2f(no.dlE - no.pE, no.dlN - no.pN);
    return 1;
  }
  if (no.mode == NAV_VIO || no.mode == NAV_DEADRECKON) {
    fallbackCentre(&cN, &cE);
    if (nearTakeoff()) {
      *v = circleRoll(cN, cE, p_.orbit_r_m);
      return 2;
    }
    *v = atan2f(cE - no.pE, cN - no.pN);
    return 1;
  }
  if (rateValid_ && no.measAgeMs < 3000u) {
    *v = rateRangeRate_ < -1.0f ? att_.yaw() : wrapPi(att_.yaw() + 1.0f);
    return 1;
  }
  return 0;
}

// The out-of-reach fallback's circle (orbit_r_m) by the take-off point: on
// the circuit side while the ground ring is under half the reach (a dongle
// anywhere on it is then still in reach of that circle) or there is no ring
// (nothing says the dongle is on the far side), else centred on the take-off
// point (a far-side dongle 150 m out was beyond reach of an offset circle and
// never located).
void FlightController::fallbackCentre(float* cN, float* cE) const {
  const NavOutput& no = nav_.out();
  if (no.dlR0 < 0.5f * ftmReach_.reach) {
    sideCentre(0.0f, 0.0f, p_.orbit_r_m, cN, cE);
  } else {
    *cN = 0.0f;
    *cE = 0.0f;
  }
}

// Near the out-of-reach fallback's circle.
bool FlightController::nearTakeoff() const {
  const NavOutput& no = nav_.out();
  float cN, cE;
  fallbackCentre(&cN, &cE);
  const float lim = p_.orbit_r_m + 15.0f;
  return sqf(no.pN - cN) + sqf(no.pE - cE) < lim * lim;
}

void FlightController::applySteer(int8_t kind, float v) {
  useHeading_ = kind == 1;
  if (kind == 1) hdgSp_ = v;
  else if (kind == 2) rollSp_ = v;
  else rollSp_ = p_.orbit_bank_deg * kDegToRad;
}
#endif

bool FlightController::homeHeading(float* hdg) const {
#if FC_NAV
  const NavOutput& no = nav_.out();
  // Where to: the ground dongle once it is located when the link is what is
  // wanted (link lost, or the radio-range fence), else the take-off point.
  // Both are known from the IMU-and-camera record of this flight (the
  // navigation estimate) whatever the link does.
  const bool toDongle = no.dlState == DL_LOCKED && (!fenceReturn_ || fenceToDongle_);
  const float tN = toDongle ? no.dlN : 0.0f, tE = toDongle ? no.dlE : 0.0f;
  const float dN = tN - no.pN, dE = tE - no.pE;
  const float d = sqrtf(dN * dN + dE * dE);
  // Far out a coarse position still points the right way: accept an
  // uncertainty up to half the distance (RSSI ranges at a few hundred m).
  const bool posOk = no.mode == NAV_VIO || no.mode == NAV_DEADRECKON ||
                     (no.mode == NAV_LOST && no.posSd < 0.5f * d && no.rangeAgeMs < 30000u);
  if (posOk && !homeDoubt_) {
    if (d <= p_.link_home_r_m) return false;
    *hdg = atan2f(dE, dN);
    return true;
  }
  // No usable position but ranges still arrive: steer by the range rate.
  // Shrinking: hold the heading; growing or flat: keep turning (right)
  // until it shrinks. Near the dongle (under link_home_r_m): circle.
  if (rateValid_ && no.measAgeMs < 3000u && no.measRange > p_.link_home_r_m) {
    *hdg = rateRangeRate_ < -1.0f ? att_.yaw() : wrapPi(att_.yaw() + 1.0f);
    return true;
  }
  return false;
#else
  (void)hdg;
  return false;
#endif
}

void FlightController::checkHoming(bool homing) {
#if FC_NAV
  const NavOutput& no = nav_.out();
  if (no.mode == NAV_VIO) homeDoubt_ = false;
  if (!homing) {
    homeWindSet_ = false;
    boundSinceMs_ = 0;
  } else if (no.mode != NAV_VIO && !homeDoubt_) {
    // Without VIO: the wind estimate jumping while homing means the filter
    // is explaining something else (a wrong bearing) as wind - stop.
    if (!homeWindSet_) {
      homeWindSet_ = true;
      homeWindN_ = no.wN;
      homeWindE_ = no.wE;
    } else if (sqf(no.wN - homeWindN_) + sqf(no.wE - homeWindE_) > sqf(3.0f)) {
      homeDoubt_ = true;
      emit(EV_HOME_DOUBT);
    }
    // A lower bound ("at least this far": link lost, weak signal) staying
    // more than 20 % beyond the range the estimate expects for 15 s: the
    // estimate is wrong - stop.
    if (!homeDoubt_) {
      const float dz = st_.altitude_m - p_.anchor_up_m;
      const float d = sqrtf(no.pN * no.pN + no.pE * no.pE);
      const float expect = no.dlState == DL_LOCKED
                               ? sqrtf(sqf(no.pN - no.dlN) + sqf(no.pE - no.dlE) + dz * dz)
                               : d + no.dlR0;
      const bool above = no.measSrc == 3 && no.measAgeMs < 5000u && no.measRange > 1.2f * expect;
      if (!above) {
        boundSinceMs_ = 0;
      } else if (!boundSinceMs_) {
        boundSinceMs_ = nowMs_ ? nowMs_ : 1;
      } else if (nowMs_ - boundSinceMs_ >= 15000u) {
        homeDoubt_ = true;
        emit(EV_HOME_DOUBT);
      }
    }
  }
  const bool fresh = no.measRange > 0.0f && no.measAgeMs < 5000u;
  if (!homing || !fresh) {
    homeCheckMs_ = 0;
    return;
  }
  // Home is the take-off point; the dongle need not be there, so the range
  // to it need not shrink on the way home. What is checked is the range
  // beyond what the estimate explains: with the dongle located, the
  // measured range minus the range expected from the estimate; before
  // that, the range beyond the farthest the dongle can be (distance from
  // home + the ground ring). Without a ring, only a large growth counts.
  const float d = sqrtf(no.pN * no.pN + no.pE * no.pE);
  float excess;
  float limit = 30.0f;
  if (no.dlState == DL_LOCKED) {
    const float dz = st_.altitude_m - p_.anchor_up_m;
    excess = no.measRange - sqrtf(sqf(no.pN - no.dlN) + sqf(no.pE - no.dlE) + dz * dz);
    // RSSI-implied ranges far out can be ~40 % off: a clear growth only.
    limit = maxf(30.0f, 0.3f * no.measRange);
  } else if (no.dlR0 > 0.0f) {
    // (RSSI-implied ranges can be ~40 % off: a wide margin, and it must
    // hold at two checks in a row.)
    excess = no.measRange - (d + no.dlR0 + 10.0f + 0.4f * no.measRange);
    limit = 0.0f;
  } else {
    excess = no.measRange;
    limit = maxf(60.0f, 0.5f * homeCheckRange_);
  }
  if (homeCheckMs_ == 0) {
    homeCheckMs_ = nowMs_;
    homeCheckRange_ = excess;
  } else if (nowMs_ - homeCheckMs_ >= 15000) {
    // 15 s towards home at cruise is 150+ m; RSSI ranges are rough, so
    // only a clear growth counts.
    if ((no.dlState == DL_LOCKED || no.dlR0 <= 0.0f) ? (excess > homeCheckRange_ + limit && excess > 0.2f * no.measRange)
                                                     : (excess > limit && homeCheckRange_ > limit)) {
      homeDoubt_ = true;
      emit(EV_HOME_DOUBT);
    }
    homeCheckMs_ = nowMs_;
    homeCheckRange_ = excess;
  }
#else
  (void)homing;
#endif
}

void FlightController::enterLinkRecover(bool fence) {
  fenceReturn_ = fence;
  if (p_.link_wait_s < 0.5f && !fence) {
    enterEmergencyLand();
    return;
  }
  linkLostMs_ = nowMs_;
  if (!fence) linkRecoverUsed_ = true;
  linkBackSinceMs_ = 0;
  altSp_ = clampf(maxf(alt_.altitude(), p_.link_alt_m), 5.0f, p_.max_alt_m - 1.0f);
  resetControllers();
  setPhase(FC_PHASE_LINK_RECOVER);
  if (!fence) emit(EV_LINK_RECOVER, p_.link_wait_s);
}

// Landing direction: the take-off heading, or its reciprocal when the wind
// (the navigation's estimate) would be behind on the take-off heading by
// more than 2 m/s (clear of the estimate's own error, 1-1.5 m/s). Chosen
// once per landing, as the circuit is joined;
// without a wind estimate it stays the take-off heading.
void FlightController::chooseLandingHeading() {
  if (landChosen_) return;
  landChosen_ = true;
  landHdg_ = wrapPi(headingRef_ + seen_.axis_rad);
#if FC_NAV
  const NavOutput& n = nav();
  if (n.mode >= 1) {
    const float head = -(n.wN * cosf(headingRef_) + n.wE * sinf(headingRef_));  // headwind on the take-off heading
    if (head < -2.0f) {
      landHdg_ = wrapPi(landHdg_ + kPi);
      emit(EV_LAND_RECIPROCAL, -head);
    }
  }
#endif
}

#if FC_NAV
// ---------------------------------------------------------------------------
// Landing by position (land_at 1 or 2). The pattern, in the frame of the
// landing: x along the landing heading from the landing point, y to its right.
//
//            <---- downwind, y = 2R on the circuit side ----  E
//          (                                                  ^ join
//   turn, R (                                                 |
//          ( -------- final, y = 0 -------> landing point ---- runway
//
// Every leg steers by the ground track, so wind bends none of them. Without a
// position good enough (or lost on the way before final) the old circuit on
// headings and timers is flown instead.
// ---------------------------------------------------------------------------
bool FlightController::setRunway(float dN, float dE, float hdg, bool ok) {
  if (!isfinite(dN) || !isfinite(dE) || !isfinite(hdg) || dN * dN + dE * dE > 1000.0f * 1000.0f) return false;
  rwyDN_ = dN;
  rwyDE_ = dE;
  rwyHdg_ = wrapPi(hdg);
  if (ok && !rwyOk_ && armed_) emit(EV_RWY_OK);
  rwyKnown_ = true;
  rwyHere_ = false;
  rwyOk_ = ok;
  return true;
}

void FlightController::setRunwayHere() {
  if (!rwyOk_ && armed_) emit(EV_RWY_OK);
  rwyKnown_ = rwyHere_ = rwyOk_ = true;
}

const float FlightController::kSlowS = 3.0f;
const float FlightController::kGlideFloatS = 4.2f;  // flare to touchdown, motor off

bool FlightController::guidedPossible() const {
  const NavOutput& no = nav_.out();
  // (25 m until Dec 25, when the filter claimed half its real error; the figure
  // is honest now, and at 25 it flew the blind circuit with an 8 m error.)
  return (no.mode == NAV_VIO || no.mode == NAV_DEADRECKON) && no.posSd < 35.0f && !homeDoubt_;
}

// The runway of this take-off: its middle line where the plane stood, and its
// direction. By the camera when it has seen it: the plane may have stood a
// little askew, or been turned by the wind.
float FlightController::homeLength() const {  // (the camera's metres, corrected as the navigation has found)
  return seen_.length_m > 3.0f ? seen_.length_m / clampf(nav_.out().s, 0.7f, 1.4f) : tk_.speeds.runwayLen;
}

void FlightController::homeRunway(float* n, float* e, float* hdg) const {
  const float c = seen_.centre_m / clampf(nav_.out().s, 0.7f, 1.4f);
  *n = -c * sinf(headingRef_);
  *e = c * cosf(headingRef_);
  *hdg = wrapPi(headingRef_ + seen_.axis_rad);
}

bool FlightController::landTarget(float* n, float* e, float* hdg, uint8_t* src) const {
  const NavOutput& no = nav_.out();
  homeRunway(n, e, hdg);
  *src = 0;
  if (p_.land_at < 0.5f) return false;
  *src = 1;
  if (p_.land_at > 1.5f && rwyHere_) {
    *src = 2;
  } else if (p_.land_at > 1.5f && rwyKnown_ && no.dlState == DL_LOCKED) {
    *n = no.dlN + rwyDN_;
    *e = no.dlE + rwyDE_;
    *hdg = rwyHdg_;
    *src = 2;
  }
  return true;
}

// land_at 2: circle until the runway is known and confirmed. Not for ever: a
// low battery or the flight-time limit lands at this flight's take-off point.
bool FlightController::waitForRunway() const {
  if (p_.land_at < 1.5f || (faults_ & (FC_FAULT_FLIGHT_TIME | FC_FAULT_BATTERY_LOW | FC_FAULT_BATTERY_CRIT))) return false;
  return !(rwyKnown_ && rwyOk_ && (rwyHere_ || nav_.out().dlState == DL_LOCKED));
}

bool FlightController::startGuided() {
  float n, e, h;
  uint8_t src;
  if (!landTarget(&n, &e, &h, &src)) return false;
  if (src == 2 && !rwyOk_) { homeRunway(&n, &e, &h); src = 1; }
  if (!guidedPossible()) {
    emit(EV_LAND_TIMED, nav_.out().posSd);
    return false;
  }
  const NavOutput& no = nav_.out();
  // Into the wind when it blows more than 2 m/s along the runway and the far
  // edge is known (seen, or runway_length_m set): then from the far end, with the pattern still on the circuit side.
  landHdg_ = h;
  gSide_ = 1.0f;
  const float head = -(no.wN * cosf(h) + no.wE * sinf(h));
  if (head < -2.0f && (src == 2 || farEdgeKnown())) {
    landHdg_ = wrapPi(h + kPi);
    gSide_ = -1.0f;
    const float far = (src == 1 || rwyHere_ ? homeLength() : tk_.speeds.runwayLen) - 2.0f * p_.tail_edge_m;  // the other edge, tail_edge_m before it
    n += far * cosf(h);
    e += far * sinf(h);
    if (!landChosen_) emit(EV_LAND_RECIPROCAL, -head);
  }
  landChosen_ = true;
  gN_ = n;
  gE_ = e;
  gSrc_ = src;
  const float v = maxf(no.va, p_.cruise_speed_mps) + sqrtf(no.wN * no.wN + no.wE * no.wE);
  gR_ = clampf(v * v / (kGravity * 0.51f), 45.0f, 110.0f);  // 27 deg of bank
  guided_ = true;
  leg_ = LEG_G_JOIN;
  legStartMs_ = nowMs_;
  emit(EV_LAND_GUIDED, src);
  setPhase(FC_PHASE_CRUISE);
  return true;
}

void FlightController::toRunway(float* x, float* y) const {
  const NavOutput& no = nav_.out();
  const float dN = no.pN - gN_, dE = no.pE - gE_, c = cosf(landHdg_), s = sinf(landHdg_);
  *x = dN * c + dE * s;
  *y = -dN * s + dE * c;
}

// The final approach as one curve: height of the wheels against the distance d
// still to go to the touchdown point. A straight glide path (land_slope), bent
// over the last kRoundS seconds to the touchdown sink rate. x is measured from
// where the main wheels stood at take-off, tail_edge_m past the edge.
const float FlightController::kRoundS = 3.0f;

// How far off the position may be when no picture of the runway has corrected it
// on this approach.
float FlightController::landBlind() const {
  return lastFixMs_ != 0 && nowMs_ - lastFixMs_ < 20000 ? 0.0f : 3.0f + 0.7f * nav_.out().posSd;
}

// Gusts scatter the touchdown: aim a little further in, so that the short ones
// still reach the runway.
float FlightController::landX() const {
  // No picture of the runway has corrected the position on this approach:
  // further in by most of what it may be off and a little more, up to a third of the
  // runway.
  // (The far edge, seen from the other side, is known less well.)
  const float far = gSide_ < 0.0f && seen_.length_m > 3.0f ? 0.35f : 0.0f;
  return far + minf(landBlind(), 0.35f * homeLength()) + p_.land_aim_m + clampf(6.0f * (gustLp_ - 0.15f), 0.0f, 1.5f) - p_.tail_edge_m;
}

// The glide path: little steeper than the plane sinks by itself at the approach
// speed (the idling propeller brakes too), or it would only gain speed. From the drag
// learned in this flight (cd0_air until then), its weight and span; land_slope
// at most.
void FlightController::planSlope() {
  const NavOutput& no = nav_.out();
  const float cl = 2.0f * p_.mass_kg * kGravity / (1.2f * p_.wing_area_m2 * sqf(maxf(p_.land_vapp * tk_.speeds.vs, 3.0f)));
  const float cd = (no.cdAir > 0.0f ? no.cdAir : p_.cd0_air) + cl * cl * p_.wing_area_m2 / (kPi * 0.8f * sqf(p_.wing_span_m));
  landSlope_ = clampf(1.15f * cd / maxf(cl, 0.2f), 0.04f, maxf(p_.land_slope, 0.04f));
}

void FlightController::landShape(float* s1, float* len) const {
  const NavOutput& no = nav_.out();
  const float vg = maxf(sqrtf(no.vN * no.vN + no.vE * no.vE), 4.0f);
  *s1 = minf(p_.land_sink_mps / vg, landSlope_);
  *len = p_.land_round_s * vg;
}

float FlightController::landHeight(float d, float* slope) const {
  float s1, len;
  landShape(&s1, &len);
  const float k = (landSlope_ - s1) / len;
  if (d < len) {
    d = maxf(d, 0.0f);
    if (slope) *slope = s1 + k * d;
    return (s1 + 0.5f * k * d) * d;
  }
  if (slope) *slope = landSlope_;
  return (s1 + 0.5f * k * len) * len + landSlope_ * (d - len);
}

float FlightController::landDist(float h) const {
  float s1, len;
  landShape(&s1, &len);
  const float hl = 0.5f * (s1 + landSlope_) * len;
  return len + maxf(h - hl, 0.0f) / landSlope_;
}

// Air speed as well as it is known: pitot, else the navigation.
float FlightController::landAirspeed() const { return airspeedHealthy_ ? airspeed_ : nav_.out().va; }

// Steers the final approach and the flare to the touchdown point. false: no
// position good enough, or no motor: the approach by time and sink rate.
bool FlightController::flyFinal() {
  if (!guided_ || !guidedPossible() || glideForced_ || (faults_ & FC_FAULT_MOTOR)) return false;
  const NavOutput& no = nav_.out();
  const float vs = tk_.speeds.vs, vg = maxf(sqrtf(no.vN * no.vN + no.vE * no.vE), 3.0f);
  const float c = cosf(landHdg_), s = sinf(landHdg_);
  float x, y, slope;
  if (phase_ == FC_PHASE_FLARE) followRunway();
  toRunway(&x, &y);
  const float d = landX() - x, vy = -no.vN * s + no.vE * c;
  const float h = !aglFromRange_ ? alt_.altitude() : gOk_ ? maxf(gH_, 0.0f) : agl_;  // (smoothed with the accelerometer)
  const float want = landHeight(d, &slope);
  // Height: the profile's own sink rate and a pull towards it, firmer near the
  // ground. Past the point (d < 0) just down at the touchdown sink rate.
  useHeading_ = false;
  powerForSink_ = false;
  useVz_ = true;
  precise_ = true;
  // (the pitch loop takes kLead to answer: use the slope it will need then)
  const float kLead = 0.35f;
  landHeight(d - kLead * vg, &slope);
  const float k = h < 1.0f ? 3.0f : h < 2.0f ? 2.0f : 0.6f;
  vzSp_ = want > altSp_ ? 0.0f : clampf(-slope * vg + k * (want - h), -p_.sink_max_mps, 0.0f);
  // Low and early (a gust pushed it down): hold the height to the edge rather
  // than land in front of it.
  const bool early = d > 0.5f * vg;
  if (h < 0.6f) vzSp_ = clampf(vzSp_, -p_.land_sink_mps - 0.15f - 0.5f * h, h < 0.25f && !early ? -0.6f * p_.land_sink_mps : 0.0f);
  // Never onto the grass: with the edge still ahead, sink no faster than
  // brings the wheels down 0.4 m behind it.
  const float toEdge = 0.4f - p_.tail_edge_m - x;
  if (h < 1.0f && toEdge > 0.0f) vzSp_ = maxf(vzSp_, -maxf(h - 0.02f, 0.0f) * vg / toEdge);
  if (early && want - h > 0.1f) vzSp_ = minf(vzSp_ + 0.8f * (want - h - 0.1f), 0.3f);
  // How rough the air is: what the sink rate misses by, over the last 4 s.
  gustLp_ += 0.005f / 4.0f * (absf(vzSp_ - climbRateForControl()) - gustLp_);
  landLow_ = early ? clampf(want - h - 0.1f, 0.0f, 0.5f) : 0.0f;
  // Speed: land_vapp until just before the round-out, then as slow as the
  // wing allows at the point itself (at kDecel, about what idle power gives).
  // Faster with an airspeed only worked out (no pitot, no camera) and in wind.
  const float kDecel = 0.35f, vtd = p_.land_vtd * vs;
  const float wind = sqrtf(no.wN * no.wN + no.wE * no.wE);
  const float vapp = p_.land_vapp * vs + minf(0.2f * wind, 0.8f) + (airspeedHealthy_ || no.mode == NAV_VIO ? 0.0f : 0.1f * vs);
  speedSp_ = minf(vapp, sqrtf(vtd * vtd + 2.0f * kDecel * maxf(d, 0.0f) * landAirspeed() / vg));
  thrTarget_ = p_.thr_approach;
  // Sideways: on the line by bank. Low down the rudder turns the nose onto the
  // runway and a little bank, wing low, holds the drift instead of a crab.
  // The later the nose is turned, the less the wind has carried the plane off by
  // the time the wheels are down: from 1 m in still air, 0.45 m across the wind.
  const float across = absf(-no.wN * s + no.wE * c), turnAt = clampf(1.0f - 0.4f * across, 0.45f, 1.0f);
  // The direction of travel is a degree or more off in wind (it hangs on the
  // compass), and steering by it alone settles beside the line. What it takes
  // to stay on the line is learned on the way.
  const float kLine = 25.0f, kLearn = 6.0f;                 // m, s
  // (Only by pictures of the runway: a position that creeps by itself teaches nothing.)
  if (lastFixMs_ == 0 || nowMs_ - lastFixMs_ > 3000) lineOff_ = 0.0f;
  else if (d > 0.0f && absf(y) < 5.0f) lineOff_ = clampf(lineOff_ + 0.005f * y / (kLine * kLearn), -0.25f, 0.25f);
  if (h > turnAt) {
    rollSp_ = lineRoll(y, landHdg_ - lineOff_, h > 3.0f ? 20.0f : h > 1.0f ? 14.0f : 8.0f);
    yawMode_ = YAW_DAMPER;
  } else {
    yawMode_ = YAW_FLARE;
    hdgSp_ = landHdg_;
    const float lim = (h > 0.4f ? 8.0f : 5.0f) * kDegToRad;
    rollSp_ = clampf(-0.05f * y - 0.12f * (vy + lineOff_ * vg), -lim, lim);
  }
  return true;
}

// Bank to fly a line in direction dir with the plane cross metres to its
// right: the ground track wanted turns toward the line, at most maxTurn rad.
float FlightController::lineRoll(float cross, float dir, float limDeg, float maxTurn) const {
  const NavOutput& no = nav_.out();
  const float vg = sqrtf(no.vN * no.vN + no.vE * no.vE);
  const float chi = vg > 3.0f ? atan2f(no.vE, no.vN) : att_.yaw();
  const float lead = maxf(25.0f, 2.5f * vg);
  const float want = dir - clampf(atan2f(cross, lead), -maxTurn, maxTurn);
  const float lim = minf(limDeg, p_.roll_max_deg) * kDegToRad;
  return clampf(p_.hdg_kp * wrapPi(want - chi), -lim, lim);
}

// The Pi has learned this runway: then it must have recognised it on this
// approach. Without a learned runway another round would not help.
bool FlightController::runwaySeen() const {
  if (!piAlive() || !(piHealth_.mode & pilink::HEALTH_MODE_RUNWAY)) return true;
  return lastFixMs_ != 0 && nowMs_ - lastFixMs_ < 6000;
}

// Another try at the landing: as long as the battery and the flight time last.
bool FlightController::mayGoAround() const {
  return !(faults_ & (FC_FAULT_BATTERY_LOW | FC_FAULT_BATTERY_CRIT | FC_FAULT_LOW_ENERGY | FC_FAULT_FLIGHT_TIME)) && gAround_ < 20;
}

void FlightController::landTimed() {
  guided_ = false;
  gSrc_ = 0;
  emit(EV_LAND_TIMED, nav_.out().posSd);
  leg_ = LEG_TURN_DOWNWIND;
  legStartMs_ = nowMs_;
}

// The camera or the ground station keeps improving the runway's place: the
// landing point goes with it.
void FlightController::followRunway() {
  if (gSrc_ != 0) {  // the camera or the ground station keeps improving the runway's place
    float n, e, h;
    uint8_t src;
    landTarget(&n, &e, &h, &src);
    if (src == gSrc_) {
      if (gSide_ < 0.0f) {
        const float far = (gSrc_ == 1 || rwyHere_ ? homeLength() : tk_.speeds.runwayLen) - 2.0f * p_.tail_edge_m;
        n += far * cosf(h);
        e += far * sinf(h);
        h = wrapPi(h + kPi);
      }
      const float dn = n - gN_, de = e - gE_;
      if (dn * dn + de * de < 25.0f * 25.0f && absf(wrapPi(h - landHdg_)) < 0.2f) {
        gN_ = n;
        gE_ = e;
        landHdg_ = h;
      }
    }
  }
}

void FlightController::runGuidedCircuit() {
  if (!guidedPossible()) {
    landTimed();
    return;
  }
  const NavOutput& no = nav_.out();
  useHeading_ = false;
  float x, y;
  followRunway();
  if (phase_ != FC_PHASE_APPROACH && phase_ != FC_PHASE_FLARE) planSlope();
  toRunway(&x, &y);
  const float vg = sqrtf(no.vN * no.vN + no.vE * no.vE);
  // Backwards from the touchdown point: down the profile of landHeight() from
  // the cruise height, kSlowS before it to slow down (still level), and 3 s
  // before that to settle on the line.
  const float xSlow = landX() - landDist(alt_.altitude()) - kSlowS * vg;
  const float xTurn = xSlow - 3.0f * vg;
  const float c = cosf(landHdg_), s = sinf(landHdg_), yd = 2.0f * gR_ * gSide_;
  const float legT = static_cast<float>(nowMs_ - legStartMs_) * 0.001f;
  if (legT > 90.0f) {  // going nowhere
    landTimed();
    return;
  }
  if (leg_ == LEG_G_JOIN) {
    // To the start of the downwind leg, abeam the landing point.
    const float dx = -x, dy = yd - y;
    const float d = sqrtf(dx * dx + dy * dy);
    rollSp_ = lineRoll(0.0f, landHdg_ + atan2f(dy, dx), 30.0f);
    if (d < maxf(45.0f, 0.9f * gR_)) {
      leg_ = LEG_G_DOWNWIND;
      legStartMs_ = nowMs_;
    }
  } else if (leg_ == LEG_G_DOWNWIND) {
    gearCmdDown_ = true;  // time to confirm it
    rollSp_ = lineRoll(-(y - yd), landHdg_ + kPi, 30.0f);
    if (x < xTurn) {
      leg_ = LEG_G_TURN;
      legStartMs_ = nowMs_;
    }
  } else if (leg_ == LEG_G_TURN) {
    const float cx = xTurn, cy = gR_ * gSide_;
    rollSp_ = circleRoll(gN_ + cx * c - cy * s, gE_ + cx * s + cy * c, gR_, gSide_);
    const float err = wrapPi(landHdg_ - atan2f(no.vE, no.vN));
    if (absf(err) < 35.0f * kDegToRad && absf(y) < gR_) {
      leg_ = LEG_G_FINAL;
      legStartMs_ = nowMs_;
    }
  } else {  // LEG_G_FINAL, level until the glide path
    rollSp_ = lineRoll(y, landHdg_, 25.0f);
    if (x > xSlow && finalGearCheck()) {
      landingStarted_ = true;
      resetControllers();
      setPhase(FC_PHASE_APPROACH);
    }
  }
}
#endif  // FC_NAV

FlightController::RunwayInfo FlightController::runwayInfo() const {
  RunwayInfo r;
  memset(&r, 0, sizeof(r));
#if FC_NAV
  landTarget(&r.n, &r.e, &r.hdg, &r.src);
  r.known = rwyKnown_;
  r.ok = rwyOk_;
  r.waiting = rwyWait_;
  const bool landing = phase_ == FC_PHASE_CRUISE || phase_ == FC_PHASE_APPROACH || phase_ == FC_PHASE_FLARE || phase_ == FC_PHASE_ROLLOUT;
  if (landing) {
    r.src = guided_ ? gSrc_ : 0;
    if (guided_) {
      float x;
      toRunway(&x, &r.off);
      r.togo = -x;
      r.n = gN_;
      r.e = gE_;
      r.hdg = landHdg_;
      r.stage = leg_ >= LEG_G_JOIN ? static_cast<uint8_t>(leg_ - LEG_G_JOIN + 1) : 0;
    }
  }
#endif
  return r;
}

// The gear before final: false = not confirmed down, going round again to
// cycle it (twice; then it is a belly landing with the motor off).
bool FlightController::finalGearCheck() {
  if (gearReady()) return true;
  if (gearRetries_ < 2) {
    ++gearRetries_;
    emit(EV_GEAR_UNSAFE, gearRetries_);
    gearCmdDown_ = false;
    leg_ = guided_ ? LEG_G_JOIN : LEG_TURN_DOWNWIND;
    legStartMs_ = nowMs_;
    return false;
  }
  emit(EV_GEAR_BELLY);
  glideForced_ = true;  // motor off: the folding prop survives
  return true;
}

void FlightController::startLandingCircuit() {
#if FC_NAV
  if (startGuided()) return;
#endif
  guided_ = false;
  // From cruise/orbit: turn to the reciprocal of the landing heading
  // (downwind), fly back, then turn onto final.
  chooseLandingHeading();
  leg_ = LEG_TURN_DOWNWIND;
  legStartMs_ = nowMs_;
  setPhase(FC_PHASE_CRUISE);
}

void FlightController::disarm() {
#if FC_NAV
  // Cold start every flight: the reach is learned again.
  ftmReach_.reset(p_.ftm_reach_m);
  reachBack_ = reachOut_ = false;
  reachRange_ = 0.0f;
  searchMode_ = -1;
#endif
  glideForced_ = false;
  gearRetries_ = 0;
  gearCmdDown_ = gearPilotDown_ = true;
  lowEnergy_ = false;
  lowEnergySinceMs_ = lowEnergyOkSinceMs_ = 0;
  faults_ &= ~static_cast<uint32_t>(FC_FAULT_LOW_ENERGY);
  if (armed_) emit(EV_DISARMED);
  armed_ = false;
  airborne_ = false;
  manual_ = false;
  needArmRelease_ = true;
  thrCur_ = thrTarget_ = 0.0f;
  ready_ = ReadyStatus{0, ready_.unmet, 0, 0.0f};
  resetControllers();
  setPhase(FC_PHASE_DISARMED);
}

// ---------------------------------------------------------------------------
// Crash detection: a phase that should be flying, but the aircraft lies
// motionless at ground level for 3 s -> disarm so the propeller stops.
// (Steady cruise is also "quiet", hence the height and airspeed conditions;
// take-off and landing phases have their own logic.)
// ---------------------------------------------------------------------------
void FlightController::checkCrash(const FcSensorFrame& s) {
  const bool flyingPhase = phase_ == FC_PHASE_CLIMB || phase_ == FC_PHASE_CRUISE ||
                           phase_ == FC_PHASE_ORBIT || phase_ == FC_PHASE_TUNE ||
                           phase_ == FC_PHASE_LINK_RECOVER || phase_ == FC_PHASE_SEARCH || phase_ == FC_PHASE_PLAN ||
                           phase_ == FC_PHASE_APPROACH || phase_ == FC_PHASE_RECOVERY ||
                           phase_ == FC_PHASE_EMERGENCY_LAND || phase_ == FC_PHASE_GLIDE_FAILSAFE ||
                           phase_ == FC_PHASE_MANUAL;
  if (!armed_ || !flyingPhase || !imuHealthy_) {
    stillSinceMs_ = 0;
    return;
  }
  const float rate = sqrtf(gyro_[0] * gyro_[0] + gyro_[1] * gyro_[1] + gyro_[2] * gyro_[2]);
  const float acc = sqrtf(s.accel[0] * s.accel[0] + s.accel[1] * s.accel[1] + s.accel[2] * s.accel[2]);
  const bool low = agl_ < 2.0f && absf(alt_.climbRate()) < 0.3f;
  const bool slow = !(airspeedHealthy_ && airspeed_ > 5.0f);
  const bool still = rate < 0.08f && absf(acc - kGravity) < 0.8f;
  if (low && slow && still) {
    if (stillSinceMs_ == 0) stillSinceMs_ = nowMs_;
    if (nowMs_ - stillSinceMs_ > 3000) {
      emit(EV_CRASH_DISARM);
      disarm();
      stillSinceMs_ = 0;
    }
  } else {
    stillSinceMs_ = 0;
  }
}

// ---------------------------------------------------------------------------
// In-flight calibration (trims, cruise throttle, gain scaling)
// ---------------------------------------------------------------------------
void FlightController::runInflightCal(float dt, Efforts& e) {
  if (!armed_ || !airborne_ || manual_ || !controlsActive_ || !imuHealthy_)
    return;
  const float legT = static_cast<float>(nowMs_ - legStartMs_) * 0.001f;
  const float tuneT = static_cast<float>(nowMs_ - tuneLegMs_) * 0.001f;
  CalInput in;
  in.straight = (phase_ == FC_PHASE_CRUISE && leg_ == LEG_DOWNWIND &&
                 legT > 2.0f) ||
                (phase_ == FC_PHASE_TUNE && !tuneTurning_ && tuneT > 2.0f);
  in.agl = agl_;
  in.roll = att_.roll();
  in.pitch = att_.pitch();
  in.p = gyro_[0];
  in.q = gyro_[1];
  in.r = gyro_[2];
  in.vz = climbRateForControl();
  in.vzSp = vzSp_;
  in.altErr = altSp_ - alt_.altitude();
  in.speedLoop = airspeedHealthy_;
  in.sweepOk = phase_ == FC_PHASE_TUNE && !tuneTurning_ && tuneT > 2.0f;
  in.airspeed = airspeed_;
  in.powerMeasured = batteryA_ >= 0.0f && batteryV_ > 0.0f;
  // Without a current sensor: electrical power grows roughly with
  // throttle^1.5 for a fixed propeller (relative units, 100 = full).
  in.power = in.powerMeasured ? batteryV_ * batteryA_
                              : 100.0f * thrCur_ * sqrtf(maxf(thrCur_, 0.0f));
  in.dt = dt;
  in.speedEst = in.speedEstOk = false;
  in.speedFloor = in.speedBest = 0.0f;
#if FC_NAV
  if (!airspeedHealthy_ && p_.eco > 0.5f) {
    in.speedEst = true;
    in.speedEstOk = eco_.ok();
    in.airspeed = eco_.speed();
    in.speedFloor = eco_.floorSpeed();
    in.speedBest = eco_.best();
  }
#endif
  const bool wasDone = cal_.allDone();
  const uint8_t fin = cal_.update(in, p_, e, rollPid_, pitchPid_);
  const CalStatus& cs = cal_.status();
  if (fin & CAL_TRIM) emit(EV_CAL_TRIM_DONE, cs.trim_roll);
  if (fin & CAL_THROTTLE) emit(EV_CAL_THR_DONE, cs.thr_cruise);
  if (fin & CAL_ROLL_GAIN) emit(EV_CAL_ROLL_DONE, cs.roll_ratio);
  if (fin & CAL_PITCH_GAIN) emit(EV_CAL_PITCH_DONE, cs.pitch_ratio);
  if (fin & CAL_SPEED) {
    if (cs.speed_best > 0.0f) emit(EV_CAL_SPEED_DONE, cs.speed_best);
    else emit(EV_CAL_SPEED_NA);
  }
  if (!wasDone && cal_.allDone()) emit(EV_CAL_COMPLETE);
}

// Everything that must be right before any flight. deferPi: the Pi is still
// being waited for, so what depends on it is left for the final check.
// report: emit the explaining events.
uint32_t FlightController::armProblems(const FcSensorFrame& s, bool deferPi, bool report) {
  uint32_t reasons = 0;
  if (!paramsOk_) reasons |= FC_FAULT_CONFIG;
  if (!imuHealthy_) reasons |= FC_FAULT_IMU;
  if (!calibrated_ || (faults_ & FC_FAULT_NOT_LEVEL))
    reasons |= FC_FAULT_NOT_LEVEL;
  if (!s.battery_ok || batteryV_ < p_.batt_warn_v)
    reasons |= FC_FAULT_BATTERY_LOW;
  const bool manualStart = rcModeSwitchManual(s);
  const bool flightMission = (s.mission_select == FC_MISSION_CIRCUIT ||
                              s.mission_select == FC_MISSION_ORBIT ||
#if FC_NAV
                              s.mission_select == FC_MISSION_PLAN ||
#endif
                              s.mission_select == FC_MISSION_TUNE);
  if (flightMission && !manualStart && p_.gear_type > 0.5f) {
    tk_.speeds = computeTakeoffSpeeds(p_, airDensity());
    if (!tk_.speeds.runwayOk) {
      reasons |= FC_FAULT_CONFIG;
      if (report) emit(EV_RUNWAY_SHORT, tk_.speeds.runwayMin);
    }
  }
#if FC_NAV
  if (!manualStart && s.mission_select == FC_MISSION_PLAN && !planFlyable(report)) reasons |= FC_FAULT_CONFIG;
#endif
  if (!manualStart && !flightMission && s.mission_select != FC_MISSION_TAXI) {
    reasons |= FC_FAULT_CONFIG;  // no flyable mission selected
  }
  // Autonomous flight needs a height: the barometer, or VIO when it is
  // required (vio_enable 2) and the Pi is up (VIO starts at arming and
  // must be tracking by rotation, checked on the roll).
  const bool vioRequired = p_.vio_enable > 1.5f;
  if (flightMission && !baroHealthy_ && !manualStart &&
      !(vioRequired && p_.vio_use_alt > 0.5f && (piAlive() || deferPi)))
    reasons |= FC_FAULT_BARO;
  if (flightMission && vioRequired && !manualStart && !piAlive() && !deferPi) {
    reasons |= FC_FAULT_CONFIG;
    if (report) emit(EV_VIO_NOT_READY);
  }
  // Being carried / handled? (A parked aircraft rocking in gusty wind is
  // fine, so the threshold is generous.)
  const float gyroMag = sqrtf(sqf(gyro_[0]) + sqf(gyro_[1]) + sqf(gyro_[2]));
  if (gyroMag > 0.35f) reasons |= FC_FAULT_UPSET;  // moving
#if FC_REDUNDANCY
  // Redundancy must be intact before take-off: never start on the backup,
  // with a dead backup that was fitted, or with sensors that disagree.
  {
    const RedundancyStatus& r = smgr_.status();
    if (r.imu_active == 2 || (r.imu2_present && !r.imu2_ok)) reasons |= FC_FAULT_IMU_BACKUP;
    if (r.baro_src == 2 || (r.baro2_present && !r.baro2_ok)) reasons |= FC_FAULT_BARO_BACKUP;
    if (r.imu_disagree || r.mag_disagree) reasons |= FC_FAULT_DISAGREE;
    if (smgr_.magCalRunning() || smgr_.magMotRunning()) reasons |= FC_FAULT_CONFIG;
  }
#endif

  return reasons;
}

bool FlightController::tryArm(const FcSensorFrame& s) {
  const uint32_t reasons = armProblems(s, false, true);
  if (reasons) {
    emit(EV_ARM_REFUSED, static_cast<float>(reasons));
    return false;
  }
  armed_ = true;
  airborne_ = false;
  mission_ = s.mission_select;
#if FC_NAV
  pf_ = PlanFlight();
#endif
  headingRef_ = att_.yaw();
  hdgSp_ = headingRef_;
  armPitch_ = att_.pitch();
  landHdg_ = headingRef_;
  landChosen_ = false;
  gl_ = GlideInfo{0, 0, 0.0f, 0.0f, p_.glide_ld, 0.0f, glide::Path()};
  guided_ = rwyKnown_ = rwyHere_ = rwyOk_ = rwyWait_ = false;  // cold start: the ground station names it again
  gAround_ = bounces_ = 0;
  lastFixMs_ = 0;
  memset(&seen_, 0, sizeof(seen_));
  seenPlain_ = false;
  gustLp_ = lineOff_ = 0.0f;
  bounceSinceMs_ = 0;
  missionTimeUp_ = returnReq_ = false;
#if FC_NAV
  nfPlaced_ = nfTold_ = false;
  nfSide_ = 0;
  nfSeenMs_ = 0;
#endif
  landingStarted_ = false;
  manualWasActive_ = false;
  cal_.reset(static_cast<uint8_t>(p_.cal_mask + 0.5f), p_);
  rotated_ = false;
  fullPowerMs_ = 0;
  liftoffCandidateMs_ = touchdownCandidateMs_ = quietSinceMs_ = 0;
  flightStartMs_ = 0;
  thrCur_ = thrTarget_ = 0.0f;
  faults_ &= ~static_cast<uint32_t>(FC_FAULT_TAKEOFF_ABORT | FC_FAULT_UPSET |
                                    FC_FAULT_FLIGHT_TIME | FC_FAULT_RC_LOST |
                                    FC_FAULT_BARO | FC_FAULT_RANGE |
                                    FC_FAULT_AIRSPEED | FC_FAULT_MOTOR);
  if (readyUnmet(s) & READY_RANGE) faults_ |= FC_FAULT_RANGE;  // overridden, still broken
  readyRoll_ = att_.roll();
  readyPitch_ = att_.pitch();
  readyMoveMs_ = 0;
  resetControllers();
  emit(EV_ARMED, static_cast<float>(mission_));
  setPhase(FC_PHASE_ARMING);
  return true;
}

// ---------------------------------------------------------------------------
// Waiting until everything is ready (readiness.h). The plane stays disarmed
// here: the motor cannot run until tryArm() at the end of the countdown.
// ---------------------------------------------------------------------------
uint8_t FlightController::readyUnmet(const FcSensorFrame& s) const {
  uint8_t u = 0;
  const bool taxi = s.mission_select == FC_MISSION_TAXI && !rcModeSwitchManual(s);
  if (!taxi) {
    const bool piReady = piAlive() && (piHealth_.mode & pilink::HEALTH_MODE_READY) &&
                         !(piHealth_.mode & pilink::HEALTH_MODE_POWEROFF);
    if (readyIn_.pi && p_.vio_enable > 0.5f && !piReady) u |= READY_PI;
    // On its wheels the sensor must read the ground, within 0.3 m.
    if (readyIn_.range && !(rangeHealthy_ && aglFromRange_ && absf(agl_) < 0.3f)) u |= READY_RANGE;
  }
  if (p_.gear_type > 1.5f && tk_.gear != 4) u |= READY_GEAR;
  if (readyIn_.link == 1 || readyIn_.link == 2) u |= READY_LINK;
  if (readyIn_.log == 1) u |= READY_LOG;
  return u;
}

// Reasons to call it off at any moment before the motor starts: the link
// went away (nobody could stop the plane any more) or the plane is being
// moved. A link that was already missing when the pilot chose to override
// does not count.
uint8_t FlightController::waitCancelled() {
  if (readyIn_.link >= 2) readyLinkSeen_ = true;
  if (readyLinkSeen_ && readyIn_.link == 1) return CANCEL_LINK;
  const float g = sqrtf(sqf(gyro_[0]) + sqf(gyro_[1]) + sqf(gyro_[2]));
  const float tilt = maxf(absf(att_.roll() - readyRoll_), absf(att_.pitch() - readyPitch_));
  if (g > 0.35f || tilt > 10.0f * kDegToRad) {
    if (readyMoveMs_ == 0) readyMoveMs_ = nowMs_ ? nowMs_ : 1;
    if (nowMs_ - readyMoveMs_ >= 100) return CANCEL_MOVED;
  } else {
    readyMoveMs_ = 0;
  }
  return 0;
}

void FlightController::endWait() {
  ready_.stage = READY_IDLE;
  ready_.skipped = 0;
  ready_.left_s = 0.0f;
  setPhase(FC_PHASE_DISARMED);
}

bool FlightController::requestArmOverride() {
  if (phase_ != FC_PHASE_WAIT_READY || ready_.skipped) return false;
  ready_.skipped = 1;
  emit(EV_READY_OVERRIDE, static_cast<float>(ready_.unmet));
  return true;
}

void FlightController::runWaitReady(const FcSensorFrame& s) {
  if (!s.arm_request) {
    emit(EV_CANCEL_RELEASED);
    needArmRelease_ = false;
    endWait();
    return;
  }
  if (const uint8_t why = waitCancelled()) {
    emit(static_cast<EventId>(EV_CANCEL_RELEASED + why - CANCEL_RELEASED));
    endWait();
    return;
  }
  // The normal arming checks go on all the time (0.2 s: one odd sample is
  // not a reason to give up).
  if (armProblems(s, true, false)) {
    if (readyBadMs_ == 0) readyBadMs_ = nowMs_ ? nowMs_ : 1;
    if (nowMs_ - readyBadMs_ >= 200) {
      emit(EV_ARM_REFUSED, static_cast<float>(armProblems(s, true, true)));
      endWait();
      return;
    }
  } else {
    readyBadMs_ = 0;
  }
  const uint8_t missing = ready_.skipped ? 0 : (ready_.unmet & ~READY_LOG);
  if (missing) {
    if (ready_.stage == READY_COUNTDOWN) emit(EV_READY_WAIT, static_cast<float>(missing));
    ready_.stage = READY_WAITING;
    const float waited = static_cast<float>(nowMs_ - readyStartMs_) * 0.001f;
    ready_.left_s = maxf(p_.ready_wait_s - waited, 0.0f);
    if (waited >= p_.ready_wait_s) {
      if (missing & READY_PI) emit(EV_NR_PI, static_cast<float>(piAlive() ? piHealth_.mode : 0));
      if (missing & READY_RANGE) emit(EV_NR_RANGE);
      if (missing & READY_GEAR) emit(EV_NR_GEAR);
      if (missing & READY_LINK) emit(EV_NR_LINK, static_cast<float>(readyIn_.link));
      emit(EV_READY_TIMEOUT, static_cast<float>(missing));
      endWait();
    }
    return;
  }
  if (ready_.stage != READY_COUNTDOWN) {
    ready_.stage = READY_COUNTDOWN;
    readyCountMs_ = nowMs_;
    if (ready_.unmet & READY_LOG) emit(EV_LOG_WARN);
    emit(EV_READY_COUNTDOWN, p_.arm_countdown_s);
  }
  const float gone = static_cast<float>(nowMs_ - readyCountMs_) * 0.001f;
  ready_.left_s = maxf(p_.arm_countdown_s - gone, 0.0f);
  // The last kArmingDelayMs of the countdown are the ARMING phase.
  if (gone * 1000.0f + static_cast<float>(kArmingDelayMs) >= p_.arm_countdown_s * 1000.0f) {
    if (!tryArm(s)) endWait();
  }
}

void FlightController::handleDisarmed(const FcSensorFrame& s, float dt) {
  (void)dt;
  if (calibRequested_ || !calibrated_) {
    ready_.stage = READY_IDLE;
    runCalibration(s);
    return;
  }
  followGyroZero(s);
  ready_.unmet = readyUnmet(s);
  if (phase_ == FC_PHASE_WAIT_READY) {
    runWaitReady(s);
    return;
  }
  if (phase_ != FC_PHASE_DISARMED) setPhase(FC_PHASE_DISARMED);

  if (!s.arm_request) {
    needArmRelease_ = false;
    armHolding_ = false;
    return;
  }
  if (needArmRelease_) return;
  if (!armHolding_) {
    armHolding_ = true;
    armHoldStartMs_ = nowMs_;
  }
  if (static_cast<float>(nowMs_ - armHoldStartMs_) * 0.001f >= p_.arm_hold_s) {
    armHolding_ = false;
    needArmRelease_ = true;  // one attempt per press
    if (s.mission_select == FC_MISSION_CALIBRATE) {
      requestCalibration();
      return;
    }
    if (const uint32_t reasons = armProblems(s, readyIn_.pi != 0, true)) {
      emit(EV_ARM_REFUSED, static_cast<float>(reasons));
      return;
    }
    ready_.skipped = 0;
    readyRoll_ = att_.roll();
    readyPitch_ = att_.pitch();
    readyStartMs_ = nowMs_;
    readyMoveMs_ = readyBadMs_ = 0;
    readyLinkSeen_ = false;
    const uint8_t missing = ready_.unmet & ~READY_LOG;
    // Nothing to wait for and no longer countdown asked for: arm now.
    if (!missing && p_.arm_countdown_s * 1000.0f <= static_cast<float>(kArmingDelayMs) + 0.5f) {
      tryArm(s);
      return;
    }
    ready_.stage = READY_WAITING;
    setPhase(FC_PHASE_WAIT_READY);
    if (missing) emit(EV_READY_WAIT, static_cast<float>(missing));
  }
}

void FlightController::runStateMachine(const FcSensorFrame& s, float dt) {
  // Defaults for this cycle; each phase overrides what it needs.
  controlsActive_ = false;
  useHeading_ = useAlt_ = useVz_ = useSpeed_ = false;
#if FC_NAV
  ecoWant_ = ecoSlow_ = false;
#endif
  powerForSink_ = precise_ = false;
  yawMode_ = YAW_NONE;
  rollSp_ = 0.0f;
  pitchSp_ = p_.pitch_trim_deg * kDegToRad;
  pitchMinLim_ = p_.pitch_min_deg * kDegToRad;
  pitchMaxLim_ = p_.pitch_max_deg * kDegToRad;
  speedSp_ = p_.cruise_speed_mps;
  const float tp = phaseTime();
  const float alt = alt_.altitude();
  const float vz = climbRateForControl();

  if (phase_ == FC_PHASE_BOOT) {
    if (!paramsOk_) {
      setPhase(FC_PHASE_DISARMED);
      return;
    }
    runCalibration(s);
    return;
  }

  if (!armed_) {
    if (paramsOk_) handleDisarmed(s, dt);
    thrTarget_ = 0.0f;
    return;
  }

  // Ground request to disarm (arm switch released) - ignored in the air.
  if (!airborne_ && !s.arm_request &&
      (phase_ == FC_PHASE_MANUAL || phase_ == FC_PHASE_ARMING || phase_ == FC_PHASE_ROLLOUT ||
       phase_ == FC_PHASE_TAXI || phase_ == FC_PHASE_TAKEOFF_ROLL ||
       phase_ == FC_PHASE_LANDED)) {
    disarm();
    return;
  }

  // Airborne detection that works in every phase (also hand-flown).
  if (!airborne_) {
    const bool high = aglFromRange_ ? (agl_ > p_.liftoff_agl_m)
                                    : (alt > p_.liftoff_agl_m + 0.7f);
    if (high && (phase_ == FC_PHASE_TAKEOFF_ROLL || phase_ == FC_PHASE_MANUAL)) {
      if (liftoffCandidateMs_ == 0) liftoffCandidateMs_ = nowMs_;
      if (nowMs_ - liftoffCandidateMs_ > 300) {
        airborne_ = true;
        flightStartMs_ = nowMs_;
        emit(EV_LIFTOFF, airspeed_ > 0.0f ? airspeed_ : agl_);
        if (phase_ == FC_PHASE_TAKEOFF_ROLL) {
          vzPid_.reset();
          // Pre-load the climb-rate integrator with the take-off pitch so
          // the hand-over from attitude to climb-rate control is smooth.
          vzPid_.setIntegrator(p_.takeoff_pitch_deg * kDegToRad -
                               p_.pitch_trim_deg * kDegToRad);
          setPhase(FC_PHASE_CLIMB);
        }
      }
    } else {
      liftoffCandidateMs_ = 0;
    }
  }

  // Ground contact detection while airborne.
  if (airborne_ && phase_ != FC_PHASE_MANUAL) {
    // With the rangefinder: wheels down when the height is (nearly) zero, or
    // low and no longer sinking - not at touchdown_agl while still coming
    // down, which would end the flare a few centimetres early.
    const bool low = aglFromRange_
                         ? (agl_ <= 0.03f || (agl_ <= p_.touchdown_agl_m && vz > -0.1f))
                         : (alt < 0.5f && vz > -0.08f);  // barometer: stopped sinking
    const bool landingPhase = phase_ == FC_PHASE_FLARE ||
                              phase_ == FC_PHASE_APPROACH ||
                              phase_ == FC_PHASE_EMERGENCY_LAND ||
                              phase_ == FC_PHASE_GLIDE_FAILSAFE;
    // Backup for when no height source is trustworthy near the ground
    // (no rangefinder + barometer offset): rolling on the wheels is calm,
    // with no climb rate, for a while.
    const float gm = sqrtf(sqf(gyro_[0]) + sqf(gyro_[1]) + sqf(gyro_[2]));
    const bool calm = gm < kStillGyro * 1.5f && absf(vz) < 0.3f &&
                      phase_ == FC_PHASE_FLARE && phaseTime() > 2.0f;
    if (calm) {
      if (quietSinceMs_ == 0) quietSinceMs_ = nowMs_;
    } else if (phase_ == FC_PHASE_FLARE) {
      quietSinceMs_ = 0;
    }
    const bool calmLong = calm && nowMs_ - quietSinceMs_ > 1500;
    if ((low && landingPhase) || calmLong) {
      if (touchdownCandidateMs_ == 0) touchdownCandidateMs_ = nowMs_;
      // On the runway the wheels arrive firmly: down is down, and what keeps
      // them there starts at once.
      if (nowMs_ - touchdownCandidateMs_ > (onSpot_ && low && agl_ <= 0.03f ? 20u : 150u)) {
        airborne_ = false;
        emit(EV_TOUCHDOWN, vz);
        tk_.touchdownVz = vz;
        touchdownPitch_ = att_.pitch();
        // Landed away from the runway's heading (glide-down or emergency
        // landing in a field): never steer round towards the runway's
        // heading at speed (a ground loop drops a wingtip).
        rolloutOwnHeading_ = absf(wrapPi(landHdg_ - att_.yaw())) > 20.0f * kDegToRad;
        quietSinceMs_ = 0;
        setPhase(FC_PHASE_ROLLOUT);
      }
    } else {
      touchdownCandidateMs_ = 0;
    }
  } else if (airborne_ && phase_ == FC_PHASE_MANUAL) {
    // Hand-flown landing: consider landed when low and slow for 3 s.
    const bool low = aglFromRange_ ? (agl_ <= p_.touchdown_agl_m)
                                   : (alt < 0.4f);
    if (low && absf(vz) < 0.3f) {
      if (touchdownCandidateMs_ == 0) touchdownCandidateMs_ = nowMs_;
      if (nowMs_ - touchdownCandidateMs_ > 3000) {
        airborne_ = false;
        emit(EV_TOUCHDOWN, vz);
      }
    } else {
      touchdownCandidateMs_ = 0;
    }
  }

  switch (phase_) {
    case FC_PHASE_ARMING:
      // Motor armed but idle: warning period before anything moves. The
      // rudder (and the tail wheel linked to it) already holds the heading
      // it was armed on, so a crosswind cannot swing the plane round.
      thrTarget_ = 0.0f;
      controlsActive_ = true;
      yawMode_ = YAW_STEER;
      rollSp_ = 0.0f;
      // Still the countdown: the same things call it off, up to the roll.
      ready_.unmet = readyUnmet(s);
      ready_.stage = READY_COUNTDOWN;
      ready_.left_s = maxf(static_cast<float>(kArmingDelayMs) * 0.001f - tp, 0.0f);
      {
        uint8_t why = waitCancelled();
        if (!why && !ready_.skipped && (ready_.unmet & ~READY_LOG)) why = CANCEL_NOT_READY;
        if (why) {
          emit(static_cast<EventId>(EV_CANCEL_RELEASED + why - CANCEL_RELEASED),
               static_cast<float>(why == CANCEL_NOT_READY ? ready_.unmet : 0));
          disarm();
          break;
        }
      }
#if FC_REDUNDANCY
      // Two-barometer airspeed: re-zero over the warning period (the two
      // sensors drift apart as they warm up). Kept only if the readings
      // were steady and close to the last zero - a gust on the pitot is
      // not taken as the new zero (sensor_manager.cpp).
      if (tp < dt * 1.5f && p_.as_src > 0.5f)
        smgr_.startAirspeedZero(nowMs_, kArmingDelayMs - 300, true);
#endif
      if (nowMs_ - phaseStartMs_ >= kArmingDelayMs) {
        if (mission_ == FC_MISSION_TAXI) setPhase(FC_PHASE_TAXI);
        else setPhase(FC_PHASE_TAKEOFF_ROLL);
        ready_.stage = READY_IDLE;
        ready_.skipped = 0;
        ready_.left_s = 0.0f;
      }
      break;

    case FC_PHASE_TAXI:
      controlsActive_ = true;
      yawMode_ = YAW_STEER;
      pitchSp_ = 0.0f;
      thrTarget_ = p_.thr_taxi;
      if (tp >= p_.taxi_time_s) {
        thrTarget_ = 0.0f;
        setPhase(FC_PHASE_ROLLOUT);
      }
      break;

    case FC_PHASE_TAKEOFF_ROLL: {
      controlsActive_ = true;
      yawMode_ = YAW_STEER;
      thrTarget_ = p_.thr_climb;
      if (tp < dt * 1.5f) {  // first cycle of the roll
        // Along the runway as it stood when it was armed, not the way the wind
        // has turned it since: the runway may be narrow. Steering brings it back.
        tk_.rollSpeed = tk_.rollDist = 0.0f;
        rollAccelSum_ = rollPredSum_ = 0.0f;
        rollAccelN_ = 0;
        v1Passed_ = v2Reached_ = accelChecked_ = runwayEndWarned_ = false;
        tk_.speeds = computeTakeoffSpeeds(p_, airDensity());
        emit(EV_TO_SPEEDS, tk_.speeds.vr);
      }
      if (fullPowerMs_ == 0 && thrCur_ >= p_.thr_climb - 0.02f)
        fullPowerMs_ = nowMs_;
      // Ground speed integrated from the accelerometer alone (the IMU's
      // forward specific force minus the gravity component of the pitch
      // attitude). Kept separate from the airspeed: it measures distance
      // along the runway, the pitot measures what the wing feels. Sitting
      // still nose up (a tail dragger on its tail wheel) the accelerometer
      // reads +g*sin(pitch) forward: that must come off, not go on.
      {
        const float ax = runwayAccel();
        tk_.rollSpeed = maxf(0.0f, tk_.rollSpeed + ax * dt);
        tk_.rollDist += tk_.rollSpeed * dt;
        if (!accelChecked_ && thrCur_ > 0.05f) {
          // measured vs predicted for the throttle reached so far
          rollAccelSum_ += ax;
          // thrust grows roughly with the square of the throttle
          const float tf = thrCur_ / maxf(p_.thr_climb, 0.1f);
          rollPredSum_ += groundAccel(p_, tk_.speeds.rho, tk_.rollSpeed, tf * tf);
          ++rollAccelN_;
        }
      }
      const float v = tk_.rollSpeed;
      const TakeoffSpeeds& ts = tk_.speeds;
      if (!v1Passed_ && v >= ts.v1 && ts.v1 > 0.0f) {
        v1Passed_ = true;
        emit(EV_V1, v);
      }
      // One motor: with no thrust there is nothing to continue on, so a
      // dead motor or weak thrust aborts and brakes at ANY speed before
      // lift-off. (Above V1 the plane may not stop on the runway, but it
      // rolls off the end slower than it would without braking.) Veering
      // still only aborts below V1 and before rotation.
      bool abortNow = false;
      {
        // Acceleration check: 1 s into the roll, or at 60 % of V1 if that
        // comes first.
        if (!accelChecked_ && rollAccelN_ > 10 && (tp > 1.0f || v > 0.6f * ts.v1)) {
          accelChecked_ = true;
          const float ratio = rollPredSum_ > 0.1f ? rollAccelSum_ / rollPredSum_ : 1.0f;
          if (ratio < 0.55f) {
            tk_.accelRatio = ratio;
            emit(EV_TO_WEAK_ACCEL, ratio);
            abortNow = true;
          } else {
            tk_.accelRatio = ratio;
            // Re-plan with the thrust actually measured.
            const float vr = ts.vr;
            const float len = tk_.speeds.runwayLen;  // the ground does not change with the thrust
            tk_.speeds = computeTakeoffSpeeds(p_, ts.rho, ratio);
            tk_.speeds.runwayLen = len;
            tk_.speeds.vr = vr;  // rotate speed is aerodynamic: unchanged
          }
        }
        if (batteryA_ >= 0.0f && p_.motor_fail_a > 0.0f && fullPowerMs_ != 0 &&
            nowMs_ - fullPowerMs_ > 500 && batteryA_ < p_.motor_fail_a) {
          emit(EV_TO_NO_CURRENT, batteryA_);
          abortNow = true;
        }
      }
      if (!v1Passed_ && !rotated_) {
        const float hdgErr = absf(wrapPi(headingRef_ - att_.yaw())) * kRadToDeg;
        if (hdgErr > 35.0f) {
          emit(EV_TO_VEER, hdgErr);
          abortNow = true;
        }
      }
#if FC_NAV
      // No barometer: VIO must be tracking (and giving a height) by the
      // time the plane would rotate.
      if (!baroHealthy_ && !rotated_ && v >= 0.95f * ts.vr && !vioHeightUsable()) {
        emit(EV_TO_NO_HEIGHT);
        abortNow = true;
      }
#endif
      if (abortNow) {  // (the reason was reported above)
        faults_ |= FC_FAULT_TAKEOFF_ABORT;
        thrTarget_ = 0.0f;
        thrCur_ = 0.0f;
        setPhase(FC_PHASE_ROLLOUT);
        break;
      }
      // (Off the ground already, though not yet counted as flying: no matter.)
      if (!runwayEndWarned_ && p_.gear_type > 0.5f && !(aglFromRange_ && agl_ > 0.1f) && tk_.rollDist > tk_.speeds.runwayLen) {
        runwayEndWarned_ = true;
        emit(EV_RUNWAY_END, tk_.rollDist);
      }
      if (!rotated_) {
        // Rotate on the airspeed only when both it and the integrated speed
        // are healthy (a blocked or iced pitot reads far below the integrated
        // speed); without a usable pitot, on the integrated speed alone.
        const bool intOk = imuHealthy_ && calibrated_;
        const bool pitotOk = airspeedHealthy_ && !(v > 0.5f * ts.vr && airspeed_ < 0.4f * v);
        const bool spd = p_.vspeeds_auto > 0.5f
                             ? ((pitotOk && intOk) ? airspeed_ >= ts.vr : v >= ts.vr)
                             : (airspeedHealthy_ && airspeed_ >= p_.rotate_speed_mps);
        const bool tim = p_.vspeeds_auto < 0.5f && !airspeedHealthy_ &&
                         fullPowerMs_ != 0 &&
                         static_cast<float>(nowMs_ - fullPowerMs_) * 0.001f >=
                             p_.rotate_time_s;
        if (spd || tim) {
          rotated_ = true;
          headKnown_ = airspeedHealthy_ && tk_.rollSpeed > 4.0f;
          headWind_ = airspeed_ - tk_.rollSpeed;
        }
      }
      // Before rotation hold the nose wheel down gently; then rotate.
      pitchSp_ = rotated_ ? p_.takeoff_pitch_deg * kDegToRad : 0.0f;
      if (tp > p_.takeoff_abort_s) {
        faults_ |= FC_FAULT_TAKEOFF_ABORT;
        emit(EV_TAKEOFF_ABORT);
        thrTarget_ = 0.0f;
        setPhase(FC_PHASE_ROLLOUT);
      }
      break;
    }

    case FC_PHASE_CLIMB:
      if (!v2Reached_ && airspeedHealthy_ && airspeed_ >= tk_.speeds.v2) {
        v2Reached_ = true;
        emit(EV_V2, airspeed_);
      }
      controlsActive_ = true;
      yawMode_ = YAW_DAMPER;
      useHeading_ = true;
      hdgSp_ = headingRef_;
      useAlt_ = true;
      altSp_ = p_.target_alt_m;
      pitchMinLim_ = 0.0f;  // never point the nose down in the climb-out
      thrTarget_ = p_.thr_climb;
#if FC_NAV
      // Past 80 % of FTM's reach already (a dongle far from the take-off
      // point, the climb carrying the plane away from it): from 5 m up the
      // search takes over early. It keeps climbing to its height and its
      // turn-back flies back into reach. Below 5 m the climb stays straight.
      if (alt >= kEarlySearchAltM && alt < p_.target_alt_m - 0.5f && reachBack_ && wantSearch()) {
        emit(EV_REACH_BACK, reachRange_ > 0.0f ? reachRange_ : ftmReach_.reach);
        searchMode_ = -1;
        searchBand_ = 0;
        setPhase(FC_PHASE_SEARCH);
        break;
      }
#endif
      if (alt >= p_.target_alt_m - 0.5f) {
#if FC_NAV
        // The ground dongle not located yet: search for it first.
        if (!returnReq_ && wantSearch()) {
          searchMode_ = -1;
          searchBand_ = 0;
          setPhase(FC_PHASE_SEARCH);
          break;
        }
#endif
        enterMission();
      }
      break;

#if FC_NAV
    case FC_PHASE_SEARCH: {
      // Fly where FTM ranges can locate the ground dongle: a circle round
      // the take-off point when VIO holds the position and the circle fits
      // the reach, else hold the measured range in a band. Ends on the lock
      // or after ftm_acquire_s; the mission follows either way.
      controlsActive_ = true;
      yawMode_ = YAW_DAMPER;
      useAlt_ = true;
      altSp_ = minf(maxf(p_.target_alt_m, p_.search_alt_m), p_.max_alt_m - 1.0f);
      // Before a flight plan: at the height of its first point, if that is higher.
      if (mission_ == FC_MISSION_PLAN) altSp_ = maxf(altSp_, minf(plan_.at(0).alt, p_.max_alt_m - 1.0f));
      useSpeed_ = airspeedHealthy_;
      thrTarget_ = p_.thr_cruise;   // (more in a bank: see runControllers)
      bankThr_ = true;
#if FC_NAV
      ecoWant_ = true;
#endif
      const NavOutput& no = nav_.out();
      float dN, dE;
      const bool located = no.dlState == DL_LOCKED || (mission_ == FC_MISSION_PLAN && dongleSpot(&dN, &dE));
      if (located || tp >= p_.ftm_acquire_s) {
        emit(EV_SEARCH_DONE, located ? 1.0f : 0.0f);
        enterMission();
        break;
      }
      float h, R;
      const int8_t mode = loiter(&h, &R, true);
      if (mode != searchMode_) {
        searchMode_ = mode;
        emit(EV_SEARCH, mode == 1 ? R : 0.0f);
      }
      int8_t k;
      if (reachBack_ && (k = reachSteer(&h)) != 0) {
        applySteer(k, h);
      } else if (mode == 1) {
        useHeading_ = false;
        rollSp_ = h;
      } else if (mode == 2) {
        useHeading_ = true;
        hdgSp_ = h;
      } else {
        rollSp_ = p_.orbit_bank_deg * kDegToRad;
      }
      break;
    }
#endif

#if FC_NAV
    case FC_PHASE_PLAN:
      runPlan();
      break;
#endif

    case FC_PHASE_ORBIT: {
      controlsActive_ = true;
      yawMode_ = YAW_DAMPER;
      useAlt_ = true;
      if (!manualWasActive_) altSp_ = p_.target_alt_m;
      // After a hand-flown stretch the plane may be far out: when the
      // navigation knows where it is, fly back and circle over the take-off
      // point instead of where the pilot let go.
      float home;
      // At most a minute: a position that is wrong must not lead it away.
#if FC_NAV
      // Home reached once (within link_home_r_m + 10 m): no more homing in
      // this orbit - flying "home" again after passing over it turned into
      // a U-turn out of the fence and back, over and over.
      if (manualWasActive_ && tp < 60.0f) {
        const NavOutput& no = nav_.out();
        const bool posOk = no.mode == NAV_VIO || no.mode == NAV_DEADRECKON;
        if (posOk && no.pN * no.pN + no.pE * no.pE < sqf(p_.link_home_r_m + 10.0f)) handoffHome_ = true;
      }
#endif
      const bool homing = manualWasActive_ && !handoffHome_ && tp < 60.0f && homeHeading(&home);
      checkHoming(homing);
      float back, R;
      int8_t lm = 0;
      (void)lm;
      // The mission's orbit, or the hand-off orbit once home (its homing
      // minute over or not needed) with the position trusted: circle the
      // located dongle and stay within FTM reach like any autonomous orbit.
      const bool autoOrbit = !manualWasActive_ || (!homeDoubt_ && (handoffHome_ || tp >= 60.0f));
      (void)autoOrbit;
      if (homing) {
        useHeading_ = true;
        hdgSp_ = home;
#if FC_NAV
      } else if (autoOrbit && reachBack_ && (lm = reachSteer(&back)) != 0) {
        // Near the edge of FTM ranging: fly back into reach first.
        applySteer(lm, back);
      } else if (autoOrbit && (lm = loiter(&back, &R, false)) >= 1) {
        // A circle round the located dongle (or the take-off point), or the
        // range band: stays where FTM keeps correcting the position. The
        // mission's orbit flies it at least search_alt_m up (it sweeps a
        // wider area than the old drifting orbit: clear of trees).
        useHeading_ = lm == 2;
        if (lm == 2) hdgSp_ = back;
        else rollSp_ = back;
        if (!manualWasActive_) altSp_ = minf(maxf(p_.target_alt_m, p_.search_alt_m), p_.max_alt_m - 1.0f);
#endif
      } else {
        rollSp_ = p_.orbit_bank_deg * kDegToRad;
      }
      (void)back;
      (void)R;
      useSpeed_ = airspeedHealthy_;
      thrTarget_ = p_.thr_cruise;   // (more in a bank: see runControllers)
      bankThr_ = true;
#if FC_NAV
      ecoWant_ = true;
#endif
      if (tp >= p_.orbit_time_s) missionTimeUp_ = true;
      if (missionTimeUp_) {
        if (manualWasActive_) {
          // After a hand-flown segment: spiral down - over the take-off
          // point if the plane is still on its way back (at most a minute
          // more), else where it is (position unknown).
          if (!homing) enterEmergencyLand();
#if FC_NAV
        } else if (!returnReq_ && waitForRunway()) {
          // land_at 2: stay beside it until it is known and confirmed.
          if (!rwyWait_) emit(EV_RWY_WAIT);
          rwyWait_ = true;
        } else if ((mission_ == FC_MISSION_PLAN || returnReq_) && alt > altSp_ + 3.0f && tp < 60.0f) {
          // A plan (or a "return") may end high up: down to the circling height first.
        } else if (p_.land_at > 0.5f && !reachBack_ && guidedPossible() && startGuided()) {
          rwyWait_ = false;
#endif
        } else {
          // Leave the orbit when pointing downwind (reciprocal heading) -
          // once back within FTM reach if it was turning back.
          chooseLandingHeading();
          const float err = wrapPi(landHdg_ + kPi - att_.yaw());
          bool backInReach = true;
#if FC_NAV
          backInReach = !reachBack_;
#endif
          if (absf(err) < 10.0f * kDegToRad && backInReach) {
            leg_ = LEG_DOWNWIND;
            legStartMs_ = nowMs_;
            setPhase(FC_PHASE_CRUISE);
          }
        }
      }
      break;
    }

    case FC_PHASE_LINK_RECOVER: {
      // Link lost while the ground station was flying. Higher is a clearer
      // line of sight to the ground station, and the take-off point is where
      // it usually is: climb, fly back (if the navigation knows where home
      // is), circle there, and wait. Battery, height and other safety checks
      // still apply.
      controlsActive_ = true;
      yawMode_ = YAW_DAMPER;
      useAlt_ = true;
      useSpeed_ = airspeedHealthy_;
      thrTarget_ = p_.thr_cruise + 0.05f;   // on the way home
#if FC_NAV
      ecoWant_ = true;
#endif
      float home;
      const bool homingNow = homeHeading(&home);
      checkHoming(homingNow);
      if (homingNow) {
        useHeading_ = true;
        hdgSp_ = home;
      } else {
        thrTarget_ = p_.thr_cruise;   // circling (more in a bank: see runControllers)
        bankThr_ = true;
        rollSp_ = p_.orbit_bank_deg * kDegToRad;
      }
      // A link that comes and goes at the edge of its range must not reset
      // the wait: keep flying home and climbing for the whole link_wait_s
      // (the pilot can take control again at any moment), then the usual
      // hand-off orbit if the link is there, the failsafe landing if not.
      if (rcHealthy_ && !linkBackSinceMs_ && !fenceReturn_) {
        linkBackSinceMs_ = nowMs_;
        emit(EV_LINK_BACK);
      }
      // (Flying back inside the geofence: no wait, checkFence ends it;
      // after 3 minutes without getting back, the hand-off orbit.)
      if (fenceReturn_) {
        if (nowMs_ - linkLostMs_ >= 180000u) {
          fenceReturn_ = false;
          setPhase(FC_PHASE_ORBIT);
        }
        break;
      }
      if (static_cast<float>(nowMs_ - linkLostMs_) * 0.001f >= p_.link_wait_s) {
        if (rcHealthy_) {
          // The hand-off orbit, then land (sooner if the flight time is up).
          missionTimeUp_ = (faults_ & FC_FAULT_FLIGHT_TIME) != 0;
          setPhase(FC_PHASE_ORBIT);
        } else {
          emit(EV_LINK_GIVE_UP);
          enterEmergencyLand();
        }
      }
      break;
    }

    case FC_PHASE_TUNE: {
      // Racetrack of straight legs (learning happens there) and 180 deg
      // right turns, around the take-off direction.
      controlsActive_ = true;
      yawMode_ = YAW_DAMPER;
      useAlt_ = true;
      altSp_ = p_.target_alt_m;
      useSpeed_ = airspeedHealthy_;
      thrTarget_ = p_.thr_cruise;
      useHeading_ = true;
      hdgSp_ = tuneHdg_;
      const float legT = static_cast<float>(nowMs_ - tuneLegMs_) * 0.001f;
      // The cruise-speed sweep flies faster and slower than cruise: keep the
      // racetrack the same size (legs as long in metres, turns as tight).
      const float vk = cal_.speedTarget() > 0.0f
                           ? clampf(cal_.speedTarget() / p_.cruise_speed_mps, 0.6f, 1.6f)
                           : 1.0f;
      const float legS = p_.tune_leg_s / vk;
      bool legOver = legT >= legS;
#if FC_NAV
      // Position known: two lanes over the ground, so that the wind does not
      // carry the racetrack away (4 m/s from the side: 900 m in four minutes).
      const NavOutput& no = nav_.out();
      if ((no.mode == NAV_VIO || no.mode == NAV_DEADRECKON) && no.posSd < 40.0f) {
        const float ca = cosf(headingRef_), sa = sinf(headingRef_);
        if (!tuneLane_) {
          tuneLane_ = true;
          tuneN0_ = no.pN;
          tuneE0_ = no.pE;
        }
        const bool back = absf(wrapPi(tuneHdg_ - headingRef_)) > 1.57f;
        const float dN = no.pN - tuneN0_, dE = no.pE - tuneE0_;
        const float along = ca * dN + sa * dE;
        // The way back is one turn's width to the right.
        const float width = 2.0f * sqf(p_.cruise_speed_mps) / (kGravity * tanf(p_.orbit_bank_deg * kDegToRad));
        const float off = (-sa * dN + ca * dE - (back ? width : 0.0f)) * (back ? -1.0f : 1.0f);
        const float ch = cosf(tuneHdg_), sh = sinf(tuneHdg_);
        const float va = maxf(no.va, 8.0f), side = -sh * no.wN + ch * no.wE;
        hdgSp_ = wrapPi(tuneHdg_ - asinf(clampf(side / va, -0.7f, 0.7f)) - clampf(0.008f * off, -0.45f, 0.45f));
        const float len = p_.tune_leg_s * p_.cruise_speed_mps;
        legOver = legT >= 4.0f && (back ? along <= 0.0f : along >= len);
        if (legT > 3.0f * legS) legOver = true;
      }
#endif
      const float err = wrapPi(hdgSp_ - att_.yaw());
      if (tuneTurning_) {
        if (absf(err) > 30.0f * kDegToRad) {
          useHeading_ = false;
          rollSp_ = minf(atan2f(tanf(p_.orbit_bank_deg * kDegToRad) * vk * vk, 1.0f),
                         p_.roll_max_deg * kDegToRad);
        }
        if (absf(err) < 10.0f * kDegToRad) {
          tuneTurning_ = false;
          tuneLegMs_ = nowMs_;
        }
      } else if (legOver && !cal_.testRunning()) {
        // (Not limited by FTM reach: the racetrack, like the circuit, stays
        // on the runway line - moved back into reach, the landing circuit
        // after it started elsewhere and clipped a tree.)
        tuneTurning_ = true;
        tuneHdg_ = wrapPi(tuneHdg_ + kPi);
        tuneLegMs_ = nowMs_;
      }
      if (cal_.speedTarget() > 0.0f) {
        speedSp_ = cal_.speedTarget();
#if FC_NAV
        ecoWant_ = !airspeedHealthy_;   // (a pitot has its own loop here)
#endif
      }
      {
        // The cruise-speed sweep needs about a minute more, and up to
        // three without a pitot: the wing's angle has to be learned first.
        // (max_flight_s ends it too: a flight with cal_mask 16 fits in 180 s.)
        const float limit = p_.tune_time_s +
            ((static_cast<int>(p_.cal_mask) & CAL_SPEED) ? (airspeedHealthy_ ? 60.0f : 200.0f) : 0.0f);
        if (tp >= limit || cal_.allDone() || p_.cal_mask < 0.5f) missionTimeUp_ = true;
        if (missionTimeUp_ && cal_.dropSpeed()) emit(EV_CAL_SPEED_NA);   // out of time
      }
      // Finished: join the landing circuit when heading downwind.
#if FC_NAV
      if (missionTimeUp_ && !tuneTurning_ && p_.land_at > 0.5f && !waitForRunway() && guidedPossible() && startGuided()) break;
#endif
      if (missionTimeUp_ && !tuneTurning_) chooseLandingHeading();
      if (missionTimeUp_ && !tuneTurning_ &&
          absf(wrapPi(landHdg_ + kPi - att_.yaw())) < 10.0f * kDegToRad) {
        leg_ = LEG_DOWNWIND;
        legStartMs_ = nowMs_;
        setPhase(FC_PHASE_CRUISE);
      }
      break;
    }

    case FC_PHASE_CRUISE: {
      controlsActive_ = true;
      yawMode_ = YAW_DAMPER;
      useAlt_ = true;
      altSp_ = p_.target_alt_m;
      useSpeed_ = airspeedHealthy_;
      thrTarget_ = p_.thr_cruise;
      useHeading_ = true;
      const float legT = static_cast<float>(nowMs_ - legStartMs_) * 0.001f;
#if FC_NAV
      if (leg_ >= LEG_G_JOIN) {
        runGuidedCircuit();
        if (leg_ >= LEG_G_JOIN) break;
        useHeading_ = true;
      }
#endif
      if (leg_ == LEG_TURN_DOWNWIND) {
        hdgSp_ = wrapPi(landHdg_ + kPi);
        // Always turn the same way (right) for a predictable circuit.
        const float err = wrapPi(hdgSp_ - att_.yaw());
        if (absf(err) > 30.0f * kDegToRad) {
          useHeading_ = false;
          rollSp_ = p_.orbit_bank_deg * kDegToRad;
        }
        if (absf(err) < 10.0f * kDegToRad) {
          leg_ = LEG_DOWNWIND;
          legStartMs_ = nowMs_;
        }
      } else if (leg_ == LEG_DOWNWIND) {
        gearCmdDown_ = true;  // lower the gear on downwind: time to confirm it
        hdgSp_ = wrapPi(landHdg_ + kPi);
        const float legLen = missionTimeUp_ ? minf(p_.cruise_time_s, 8.0f)
                                            : p_.cruise_time_s;
        // (The full leg even beyond FTM reach: the approach is flown from
        // where the final turn ends, and a shorter leg put the touchdown
        // 220-270 m down the runway line.)
        if (legT >= legLen) {
          leg_ = LEG_TURN_FINAL;
          legStartMs_ = nowMs_;
        }
      } else {  // LEG_TURN_FINAL
        hdgSp_ = landHdg_;
        const float err = wrapPi(hdgSp_ - att_.yaw());
        if (absf(err) > 30.0f * kDegToRad) {
          useHeading_ = false;
          rollSp_ = p_.orbit_bank_deg * kDegToRad;
        }
        if (absf(err) < 8.0f * kDegToRad) {
          if (finalGearCheck()) {
            landingStarted_ = true;
            resetControllers();
            setPhase(FC_PHASE_APPROACH);
          }
        }
      }
      break;
    }

    case FC_PHASE_APPROACH:
      controlsActive_ = true;
      yawMode_ = YAW_DAMPER;
      useHeading_ = true;
      hdgSp_ = landHdg_;
      useVz_ = true;
      vzSp_ = -p_.approach_sink_mps;
      // Glide slope: aim to arrive at flare height; above 3 m allow faster.
      if (alt > 3.0f) vzSp_ = -minf(p_.sink_max_mps,
                                    p_.approach_sink_mps * 1.5f);
      if (glideForced_ || (faults_ & FC_FAULT_MOTOR)) {
        // Motor off (gear-up landing, motor failure): glide - pitch holds
        // the glide speed, nothing may start the motor.
        useVz_ = false;
        thrTarget_ = 0.0f;
        thrCur_ = 0.0f;
        glidePitch();
      } else {
        // Pitch attitude fixed, throttle controls the sink rate: speed stays
        // up and the wing cannot be dragged into a stall.
        powerForSink_ = true;
        thrTarget_ = p_.thr_approach;
      }
#if FC_NAV
      if (flyFinal()) {
        const NavOutput& no = nav_.out();
        float x, y;
        toRunway(&x, &y);
        // Lined up between 4 and 1.5 m, or round again: until the battery or
        // the flight-time limit says land. Judged by where it will be at the
        // touchdown point, not by where it is.
        const float d = landX() - x, off = landHeight(d, nullptr) - agl_;
        // (From 45 m out: on a flat glide path the runway is not seen much earlier.)
        // (No stricter than the position is known.)
        const bool lined = !(absf(y) > 1.2f + 0.08f * maxf(d, 0.0f) + minf(landBlind(), 5.0f) || absf(-no.vN * sinf(landHdg_) + no.vE * cosf(landHdg_)) > 2.0f || absf(off) > 1.2f);
        if (agl_ < 4.0f && agl_ > 1.5f && d < 45.0f && mayGoAround() && !(lined && runwaySeen())) {
          if (landOffSinceMs_ == 0) landOffSinceMs_ = nowMs_ ? nowMs_ : 1;
          if (nowMs_ - landOffSinceMs_ > 500) {
            if (gAround_ < 250) ++gAround_;
            if (lined) emit(EV_LAND_UNSEEN);
            else emit(EV_LAND_AROUND, absf(y) > absf(off) ? y : off);
            landOffSinceMs_ = 0;
            landingStarted_ = false;
            resetControllers();
            leg_ = LEG_G_JOIN;
            legStartMs_ = nowMs_;
            setPhase(FC_PHASE_CRUISE);
            break;
          }
        } else {
          landOffSinceMs_ = 0;
        }
        if (landHeight(landX() - x, nullptr) < p_.flare_agl_m && agl_ < p_.flare_agl_m + 0.3f) setPhase(FC_PHASE_FLARE);
        break;
      }
#endif
      // Start the flare high enough to take the sink rate off smoothly:
      // at least flare_agl_m, more when coming down fast. On the barometer
      // alone (no rangefinder reading) start higher: it can be off by
      // half a metre or more by the end of a flight.
      if (agl_ <= maxf(p_.flare_agl_m + (aglFromRange_ ? 0.0f : 0.6f), -vz * p_.flare_tau_s)) {
        // Start the climb-rate loop from the attitude held now: no jolt.
        vzPid_.setIntegrator(maxf(0.0f, att_.pitch() - p_.pitch_trim_deg * kDegToRad));
        setPhase(FC_PHASE_FLARE);
      }
      break;

    case FC_PHASE_FLARE: {
      controlsActive_ = true;
      // Wings level; the rudder holds the landing heading so the plane
      // touches down lined up with where it will roll (a crab or a yaw
      // taken into the roll-out starts a ground loop).
      yawMode_ = YAW_FLARE;
      useHeading_ = false;
      rollSp_ = 0.0f;
      useVz_ = true;
      pitchMinLim_ = 0.0f;
      pitchMaxLim_ = p_.flare_pitch_deg * kDegToRad;
#if FC_NAV
      onSpot_ = flyFinal();
      if (onSpot_) {
        pitchMinLim_ = -4.0f * kDegToRad;
        break;
      }
#endif
      // Exponential flare: the sink rate is the height (rangefinder, or the
      // barometer without one) divided by flare_tau_s, so the descent eases
      // off smoothly to flare_sink_mps at the wheels.
      // On the barometer alone the height near the ground is rough, so
      // the flare only eases the sink to baro_flare_sink_mps and holds it
      // until the wheels touch, wherever the ground really is.
      {
        const float h = maxf(0.0f, (aglFromRange_ ? agl_ : alt) - p_.touchdown_agl_m);
        const float lo = aglFromRange_ ? p_.flare_sink_mps * 0.5f : p_.baro_flare_sink_mps;
        vzSp_ = -clampf(h / p_.flare_tau_s, lo, maxf(maxf(p_.approach_sink_mps, 1.0f), lo));
      }
      // A little power until the wheels touch keeps the speed from
      // bleeding off before they are down (no drop); cut at touchdown.
      // (Normal landings only: a glide-down keeps the motor off.)
      thrTarget_ = (landingStarted_ && !glideForced_ && !(faults_ & FC_FAULT_MOTOR))
                       ? 0.5f * p_.thr_approach : 0.0f;
      // With airspeed: add power if the speed falls below 1.2 x stall
      // speed, so the wing can still arrest the sink (a power-on landing).
      if (thrTarget_ > 0.0f && airspeedHealthy_)
        thrTarget_ = clampf(thrTarget_ + 0.4f * (1.2f * tk_.speeds.vs - airspeed_),
                            thrTarget_, 0.8f * p_.thr_climb);
      break;
    }

    case FC_PHASE_ROLLOUT:
      controlsActive_ = true;
      yawMode_ = YAW_STEER;
      // Bounced back into the air: it is flying again, so flare again (up to
      // three times) instead of holding the roll-out attitude until it stalls.
      if (aglFromRange_ && agl_ > 0.3f && tp < 6.0f && bounces_ < 3) {
        if (bounceSinceMs_ == 0) bounceSinceMs_ = nowMs_ ? nowMs_ : 1;
        if (nowMs_ - bounceSinceMs_ >= 150) {
          ++bounces_;
          bounceSinceMs_ = 0;
          emit(EV_BOUNCE, agl_);
          airborne_ = true;
          brakeActive_ = false;
          hdgSp_ = att_.yaw();
          vzPid_.setIntegrator(maxf(0.0f, att_.pitch() - p_.pitch_trim_deg * kDegToRad));
          setPhase(FC_PHASE_FLARE);
          break;
        }
      } else {
        bounceSinceMs_ = 0;
      }
      // Lower the nose wheel gently over 1.5 s instead of dropping it; a
      // tail dragger keeps the stick back so the tail stays down.
      // (Only a little past the touchdown attitude: full up elevator at
      // flying speed lifts the plane off again and drops a wing.)
      pitchSp_ = p_.tail_dragger > 0.5f
                     ? minf(maxf(touchdownPitch_, 0.0f) + 2.0f * kDegToRad, p_.pitch_max_deg * kDegToRad)
                     : maxf(0.0f, touchdownPitch_) * maxf(0.0f, 1.0f - tp / 1.5f);
      // The first moments after a firm arrival: the main wheels are ahead of
      // the centre of gravity, so the tail drops, the wing bites and the plane
      // hops. A little nose down keeps it on its wheels.
      if (onSpot_ && tp < 0.5f && !(airspeedHealthy_ && airspeed_ < 0.92f * tk_.speeds.vs))
        pitchSp_ = clampf(touchdownPitch_ - 2.0f * kDegToRad, 0.0f, 0.1f);
      thrTarget_ = 0.0f;
      thrCur_ = 0.0f;
      // Braking: reverse thrust (bidirectional ESC) and both ailerons up,
      // until the accelerometer says the plane is down to walking pace.
      // (the camera's ground speed keeps it honest)
      // Without the camera it only ever falls: the gravity part of the pitch
      // is not exact, and creeping up would keep the reverse thrust on.
      brakeV_ = maxf(0.0f, brakeV_ + (brakeActive_ ? minf(runwayAccel(), -0.5f) : runwayAccel()) * dt);
#if FC_NAV
      {
        const NavOutput& no = nav_.out();
        brakeVio_ = no.mode == NAV_VIO;
        if (brakeVio_) {
          const float yaw = att_.yaw(), along = no.vN * cosf(yaw) + no.vE * sinf(yaw);
          brakeV_ = maxf(0.0f, brakeV_ + clampf(4.0f * dt, 0.0f, 1.0f) * (along - brakeV_));
        }
      }
#endif
      brakeWay_ += brakeV_ * dt;
      {
        // Only as much reverse thrust as stopping in time takes, brought in over
        // some tenths of a second: no jerk on the propeller, motor and gear.
        const float a = brakeWanted();
        const bool firm = a > 50.0f;
        const float want = firm ? p_.brake_rev : minf(brakeK_ * reverseFor(p_, tk_.speeds.rho, brakeV_, a), p_.brake_rev);
        // The propeller's reverse thrust is only roughly known: by how the
        // plane slows down, more or less of it.
        if (!firm && absf(want - brakeRev_) < 0.05f && brakeV_ > brakeEnd() + 1.5f)
          brakeK_ = clampf(brakeK_ * (1.0f + 1.5f * dt * clampf((a + runwayAccel()) / a, -1.0f, 1.0f)), 0.4f, 2.0f);
        const float rate = (brakeWanted() > 50.0f ? 5.0f : 1.5f) * dt;
        brakeRev_ = clampf(want, brakeRev_ - 2.0f * rate, brakeRev_ + rate);
      }
      if (brakeActive_ && (brakeV_ < brakeEnd() || tp > 8.0f)) brakeActive_ = false;
      {
        // "Still": no rotation and no acceleration along the runway (the
        // gravity part of the pitch taken off: a tail dragger sitting on its
        // tail wheel reads g x sin(10 deg) forward while standing still).
        const float gyroMag = sqrtf(sqf(gyro_[0]) + sqf(gyro_[1]) + sqf(gyro_[2]));
        const float ax = absf(runwayAccel());
        // Coasting on a smooth surface feels still too: with the camera the
        // speed itself decides.
        const bool quiet = brakeVio_ ? brakeV_ < 0.4f && gyroMag < 4.0f * kStillGyro
                                     : gyroMag < kStillGyro && ax < (tp > 5.0f ? 0.7f : 0.3f) && (brakeV_ < 2.0f || tp > 10.0f);
        // Reverse thrust also stops once the plane has been still for
        // 0.5 s, whatever the speed estimate says, so it never backs up.
        if (brakeActive_ && quiet && tp > 0.5f) {
          if (brakeStillSinceMs_ == 0) brakeStillSinceMs_ = nowMs_;
          if (nowMs_ - brakeStillSinceMs_ > 500) {
            brakeActive_ = false;
            emit(EV_BRAKE_STOPPED, brakeV_);
          }
        } else {
          brakeStillSinceMs_ = 0;
        }
        if (quiet) {
          if (quietSinceMs_ == 0) quietSinceMs_ = nowMs_;
        } else {
          quietSinceMs_ = 0;
        }
        if ((quietSinceMs_ != 0 && nowMs_ - quietSinceMs_ > 1500 && tp > 2.0f) ||
            tp > 20.0f) {
          emit(EV_STOPPED);
          setPhase(FC_PHASE_LANDED);
        }
      }
      break;

    case FC_PHASE_LANDED:
      emit(EV_MISSION_DONE);
      disarm();
      break;

    case FC_PHASE_RECOVERY: {
      controlsActive_ = true;
      yawMode_ = YAW_DAMPER;
      rollSp_ = 0.0f;
      pitchSp_ = 2.0f * kDegToRad;
      const float pitchDeg = att_.pitch() * kRadToDeg;
      thrTarget_ = pitchDeg < -10.0f ? 0.0f : p_.thr_cruise;
      const bool ok = absf(att_.roll() * kRadToDeg) < 15.0f &&
                      absf(pitchDeg) < 15.0f;
      if (ok) {
        if (upsetClearSinceMs_ == 0) upsetClearSinceMs_ = nowMs_;
        if (nowMs_ - upsetClearSinceMs_ > 1000) {
          emit(EV_UPSET_CLEARED);
          resetControllers();
          uint8_t next = phaseBeforeUpset_;
          if (next == FC_PHASE_FLARE) next = FC_PHASE_APPROACH;
          if (next == FC_PHASE_CLIMB || next == FC_PHASE_CRUISE ||
              next == FC_PHASE_ORBIT || next == FC_PHASE_TUNE || next == FC_PHASE_SEARCH || next == FC_PHASE_PLAN ||
              next == FC_PHASE_LINK_RECOVER || next == FC_PHASE_APPROACH ||
              next == FC_PHASE_EMERGENCY_LAND) {
            if (next == FC_PHASE_CRUISE) legStartMs_ = nowMs_;
            setPhase(next);
          } else {
            enterEmergencyLand();
          }
        }
      } else {
        upsetClearSinceMs_ = 0;
      }
      break;
    }

    case FC_PHASE_EMERGENCY_LAND: {
      controlsActive_ = true;
      yawMode_ = YAW_DAMPER;
      rollSp_ = p_.efail_bank_deg * kDegToRad;
      thrTarget_ = p_.thr_approach + 0.05f;  // a little extra for the bank
#if FC_NAV
      // The last 14 m: turn into the wind when it is known, and touch down
      // facing it - slower over the ground and no crosswind to lift a wing.
      {
        const NavOutput& no = nav_.out();
        const float h = aglFromRange_ ? agl_ : alt;
        const float w2 = no.wN * no.wN + no.wE * no.wE;
        if (h < 14.0f && (aglFromRange_ || baroHealthy_) && (no.mode == NAV_VIO || no.mode == NAV_DEADRECKON) && w2 > 1.5f * 1.5f) {
          const float lim = p_.efail_bank_deg * kDegToRad;
          landHdg_ = atan2f(-no.wE, -no.wN);
          rollSp_ = clampf(p_.hdg_kp * wrapPi(landHdg_ - att_.yaw()), -lim, lim);
          hdgSp_ = att_.yaw();
        }
      }
#endif
      bool gliding = false;  // along a path to a landing spot
      if (p_.glide_failsafe > 0.5f || glideForced_) {
        // Glide down: motor off, wide circle, pitch holds the glide speed
        // (or a fixed glide attitude without a pitot). Needs no power, no
        // receiver and no ground station; the flare uses whatever height
        // source is left.
        thrTarget_ = 0.0f;
        thrCur_ = 0.0f;
        glidePitch();
#if FC_NAV
        gliding = flyGlide(dt);
#endif
      } else if (baroHealthy_ || aglFromRange_) {
        useVz_ = true;
        powerForSink_ = true;
        vzSp_ = -p_.approach_sink_mps;
      } else {
        // No height information at all: fixed gentle glide.
        pitchSp_ = p_.approach_pitch_deg * kDegToRad;
      }
      // Roll out of the circle before the flare: a tail dragger landing in a
      // 15 degree bank can put a wingtip down. Below 3 m the wings go level.
      // (A height worked out from the pitot barometer alone may be 2 m off.)
      const float level = (faults_ & FC_FAULT_BARO_BACKUP) && !airspeedHealthy_ ? 5.5f : 3.0f;
      if ((aglFromRange_ ? agl_ : (baroHealthy_ ? alt : 99.0f)) < level && !(gliding && gl_.active == 4)) rollSp_ = 0.0f;
      if (aglFromRange_ ? agl_ <= p_.flare_agl_m
                        : (baroHealthy_ && alt < p_.flare_agl_m + 0.6f)) {
        setPhase(FC_PHASE_FLARE);
      }
      {
        // Backup ground detection: still for 2 s. With a height only near the
        // ground: a calm straight glide is as quiet as standing still.
        const float gm = sqrtf(sqf(gyro_[0]) + sqf(gyro_[1]) + sqf(gyro_[2]));
        const bool nearGround = aglFromRange_ ? agl_ < 0.5f : !baroHealthy_ || alt < 1.5f;
        if (gm < kStillGyro && tp > 5.0f && nearGround) {
          if (quietSinceMs_ == 0) quietSinceMs_ = nowMs_;
          if (nowMs_ - quietSinceMs_ > 2000) {
            airborne_ = false;
            emit(EV_TOUCHDOWN, vz);
            quietSinceMs_ = 0;
            setPhase(FC_PHASE_ROLLOUT);
          }
        } else {
          quietSinceMs_ = 0;
        }
      }
      break;
    }

    case FC_PHASE_GLIDE_FAILSAFE:
      // No attitude information: motor off, surfaces neutral (trim).
      controlsActive_ = false;
      thrTarget_ = 0.0f;
      thrCur_ = 0.0f;
      break;

    case FC_PHASE_MANUAL: {
      controlsActive_ = true;
      // Every pilot input goes through the fly-by-wire layer.
      const PilotInput pin = {rcToEffort(s.rc_us[RC_ROLL]),
                              rcToEffort(s.rc_us[RC_PITCH]),
                              rcToEffort(s.rc_us[RC_YAW]),
                              rcToThrottle(s.rc_us[RC_THROTTLE])};
      fbwCmd_ = fbw_.update(pin, p_, airborne_, alt, vz, dt);
      manualRoll_ = fbwCmd_.roll;
      manualPitch_ = fbwCmd_.pitch;
      manualYaw_ = fbwCmd_.yaw;
      manualThr_ = fbwCmd_.throttle;
      thrTarget_ = manualThr_;
      if (fbwCmd_.stabilized) {
        yawMode_ = YAW_DAMPER;
        rollSp_ = fbwCmd_.bankSp;
        if (fbwCmd_.holdAlt) {
          useAlt_ = true;
          altSp_ = fbwCmd_.altSp;
        } else {
          useVz_ = true;
          vzSp_ = fbwCmd_.vzSp;
        }
        pitchMinLim_ = fbwCmd_.pitchMin;
        pitchMaxLim_ = fbwCmd_.pitchMax;
        // Close to the ground: no more nose-up than a landing flare (tail
        // clearance), whatever the stick says.
        if (agl_ < 1.5f) pitchMaxLim_ = minf(pitchMaxLim_, p_.flare_pitch_deg * kDegToRad);
      }
      break;
    }

    default:
      // Phases that only exist while disarmed: nothing to fly.
      break;
  }

  // Altitude ceiling.
  if (airborne_ && alt > p_.max_alt_m && !(faults_ & FC_FAULT_UPSET)) {
    if (useAlt_ && altSp_ > p_.max_alt_m - 1.0f) altSp_ = p_.max_alt_m - 1.0f;
  }
}

namespace {
const float kEaseRollRate = 1.05f;   // rad/s, 60 deg/s
const float kEasePitchRate = 0.35f;  // rad/s, 20 deg/s
const float kEaseVzRate = 2.0f;      // m/s2
const float kEaseAglM = 2.0f;        // m, lower down on the approach every setpoint counts at once
}  // namespace

// ---------------------------------------------------------------------------
// Control loops
// ---------------------------------------------------------------------------

// The way to go is right behind the plane: both ways round are as good, and
// noise alone would change the choice from cycle to cycle. Once chosen, the
// side is kept until the plane has come round to within 150 deg.
float FlightController::turnError(float err) {
  if (absf(err) < 2.6f) {
    turnSide_ = 0;
    return err;
  }
  if (turnSide_ == 0) turnSide_ = err < 0.0f ? -1 : 1;
  return err * static_cast<float>(turnSide_) < 0.0f ? err + 2.0f * kPi * static_cast<float>(turnSide_) : err;
}

// Flying by itself with nothing urgent: a new bank, climb rate or nose
// attitude asked for in one step (the next point of a plan, the start of the
// descent) is followed at a rate, not as a jerk. Not close to the ground, and
// not when quick is what counts.
bool FlightController::easeSetpoints() const {
  if (!airborne_ || manual_ || avoidKind_ || lowEnergy_ || glideForced_ || (faults_ & (FC_FAULT_UPSET | FC_FAULT_MOTOR))) return false;
  switch (phase_) {
    case FC_PHASE_CLIMB:
    case FC_PHASE_CRUISE:
    case FC_PHASE_ORBIT:
    case FC_PHASE_TUNE:
    case FC_PHASE_LINK_RECOVER:
    case FC_PHASE_SEARCH:
#if FC_NAV
    case FC_PHASE_PLAN:
#endif
#if FC_NAV
      if (nfSide_ != 0) return false;   // turning away from a no-fly area
#endif
      return true;
    case FC_PHASE_APPROACH:
      return (aglFromRange_ ? agl_ : alt_.altitude()) > kEaseAglM;
    default:
      return false;
  }
}

void FlightController::runControllers(const FcSensorFrame& s, float dt,
                                      Efforts& e) {
  (void)s;
  // Throttle: slew toward the target (cuts to zero are immediate).
  // Throttle that a loop below sets (sink rate, low energy, airspeed) is not
  // also slewed toward the phase's base value here: the two slews would
  // cancel each other and freeze the throttle.
  const bool loopThrottle = (powerForSink_ && useVz_) || lowEnergy_ || precise_ ||
                            ecoUsed_ || (useSpeed_ && airspeedHealthy_);
  // Circling at a fixed throttle: only as much more as the bank needs.
  if (bankThr_ && !ecoUsed_) thrTarget_ += EcoSpeed::bankThrottle(maxf(absf(att_.roll()), absf(rollSp_)));
  if (!armed_ || thrTarget_ <= 0.0f) {
    thrCur_ = 0.0f;
  } else if (!loopThrottle) {
    thrCur_ = slew(thrCur_, thrTarget_, p_.thr_slew_per_s * dt);
  }

  if (!armed_ || !controlsActive_ || !imuHealthy_) {
    e.roll = e.pitch = e.yaw = 0.0f;
    e.throttle = armed_ ? thrCur_ : 0.0f;
    return;
  }

  if (phase_ == FC_PHASE_MANUAL && !fbwCmd_.stabilized) {
    e.roll = manualRoll_;
    e.pitch = manualPitch_;
    e.yaw = manualYaw_;
    e.throttle = thrCur_;
    return;
  }

  const float roll = att_.roll();
  const float pitch = att_.pitch();
  const float p = gyro_[0], q = gyro_[1], r = gyro_[2];
  const float vForTurn = airspeed_ > 4.0f ? airspeed_ : p_.cruise_speed_mps;

  // ---- Lateral: heading -> bank -> aileron ----
  if (useHeading_) {
    const float err = turnError(wrapPi(hdgSp_ - att_.yaw()));
    rollSp_ = clampf(p_.hdg_kp * err, -p_.orbit_bank_deg * kDegToRad,
                     p_.orbit_bank_deg * kDegToRad);
  }
  // Low-energy (stall) protection: limit the bank so the wing has lift to
  // spare (state from the previous cycle, see below).
  // Close to the ground by a height that may be 2 m off (static port and
  // airspeed lost, no rangefinder): nearly level, the wheels may touch any time.
  const bool rough = (faults_ & FC_FAULT_BARO_BACKUP) && !airspeedHealthy_ && !aglFromRange_ && airborne_ &&
                     (phase_ == FC_PHASE_FLARE || phase_ == FC_PHASE_EMERGENCY_LAND) && alt_.altitude() < 3.0f;
  const float bankMax = phase_ == FC_PHASE_PLAN ? maxf(p_.roll_max_deg, p_.plan_bank_deg + 4.0f) : p_.roll_max_deg;
  float rollLim = (rough ? 5.0f : lowEnergy_ ? 10.0f : bankMax) * kDegToRad;
#if FC_NAV
  if (ecoUsed_ && eco_.low()) rollLim = minf(rollLim, 20.0f * kDegToRad);
#endif
  rollSp_ = clampf(rollSp_, -rollLim, rollLim);
  const bool ease = easeSetpoints();
  rollCmd_ = ease && easing_ ? slew(rollCmd_, rollSp_, kEaseRollRate * dt) : rollSp_;
  // More gain in the flare: at 8 m/s the ailerons have under half the
  // effect they have at cruise speed, and a gust near the ground let a wing
  // drop 14 deg with most of their travel unused.
  const float rollK = phase_ == FC_PHASE_FLARE || precise_ ? 1.8f : 1.0f;
  const PidGains rollG = {rollK * p_.roll_kp, p_.roll_ki, rollK * p_.roll_kd, 0.3f, -1.0f,
                          1.0f};
  const bool onGround = !airborne_;
  e.roll = rollPid_.update(rollG, rollCmd_ - roll, p, dt, 0.0f, !onGround);

  // ---- Longitudinal: altitude -> climb rate -> pitch -> elevator ----
  const float alt = alt_.altitude();
  const float vz = climbRateForControl();
  const float climbMax = avoidKind_ == 1 ? maxf(p_.climb_max_mps, p_.avoid_climb_mps)
                                         : p_.climb_max_mps;
  if (useAlt_) {
    useVz_ = true;
    vzSp_ = clampf(p_.alt_kp * (altSp_ - alt), -p_.sink_max_mps, climbMax);
  }
  float pitchSp = pitchSp_;
  vzCmd_ = ease && easing_ && useVz_ ? slew(vzCmd_, vzSp_, kEaseVzRate * dt) : vzSp_;
  if (useVz_ && powerForSink_) {
    // Small pitch trim on top of the fixed descent attitude, throttle does
    // the real work (see APPROACH).
    // Low on the approach the sink rate must be right before the flare, so
    // pitch gets more say there (twice the trim range below 3 m).
    const float sinkTrim = alt < 3.0f ? 0.07f : 0.035f;
    pitchSp = p_.approach_pitch_deg * kDegToRad +
              clampf((alt < 3.0f ? 0.6f : 0.3f) * p_.vz_kp * (vzSp_ - vz), -sinkTrim, sinkTrim);
    // With airspeed: hold VREF = 1.3 x stall speed on the approach (nose
    // down when slow), so the flare starts with energy to spare.
    if (airspeedHealthy_ && phase_ == FC_PHASE_APPROACH)
      pitchSp += clampf(0.08f * (airspeed_ - 1.3f * tk_.speeds.vs), -0.1f, 0.07f);
  } else if (useVz_) {
    // Bank needs extra lift: add a little nose-up in turns.
    const float cr = cosf(roll);
    const float turnPitch = (cr > 0.5f) ? (1.0f / cr - 1.0f) * 0.15f : 0.15f;
    // Four times the gain in the flare: the last metre needs a quick answer.
    // (On the glide path higher up that gain only made the nose nod at 2 Hz.)
    const float low = clampf((3.0f - (aglFromRange_ ? agl_ : alt)) / 1.5f, 0.0f, 1.0f);
    const float vzKp = phase_ == FC_PHASE_FLARE ? (precise_ ? 3.0f : 4.0f) * p_.vz_kp : precise_ ? (1.2f + 0.8f * low) * p_.vz_kp : p_.vz_kp;
    const PidGains vzG = {vzKp, p_.vz_ki, 0.0f, 0.2f, pitchMinLim_ - 0.1f,
                          pitchMaxLim_ + 0.1f};
    pitchSp = p_.pitch_trim_deg * kDegToRad + turnPitch +
              vzPid_.update(vzG, vzCmd_ - vz, 0.0f, dt);
    // Stall protection when airspeed is known: below V2 (1.2 x stall
    // speed) the nose is lowered in proportion to the speed missing.
    // In a hand-flown bank the wing stalls sooner (stall speed x
    // sqrt(1/cos bank)), so there the threshold rises with the bank.
    // (Not in the flare: bleeding the speed off there is the point.)
    const float v2Bank = phase_ == FC_PHASE_MANUAL
                             ? tk_.speeds.v2 * sqrtf(1.0f / maxf(cosf(roll), 0.5f))
                             : tk_.speeds.v2;
    if (airspeedHealthy_ && airborne_ && phase_ != FC_PHASE_FLARE && !precise_ && airspeed_ < v2Bank)
      pitchSp = minf(pitchSp, p_.pitch_trim_deg * kDegToRad +
                                  0.08f * (airspeed_ - v2Bank));
  }
  if (lowEnergy_) pitchSp = minf(pitchSp, (p_.pitch_trim_deg + 2.0f) * kDegToRad);
#if FC_NAV
  // Final approach by position: never more angle of attack than the landing
  // attitude itself. Pulling harder in a gust stalls the wing instead of
  // saving the height; power does that (below).
  if (precise_) {
    const float aoa = p_.flare_pitch_deg * kDegToRad;
    pitchSp = minf(pitchSp, aoa + clampf(vz / maxf(landAirspeed(), 5.0f), -0.2f, 0.0f));
  }
#endif
  pitchSp = clampf(pitchSp, pitchMinLim_, pitchMaxLim_);
  if (ease && easing_) pitchSp = slew(pitchCmd_, pitchSp, kEasePitchRate * dt);
  pitchCmd_ = pitchSp;
  easing_ = ease;
  pitchSp_ = pitchSp;
  // Pitch rate needed to stay level in a coordinated turn.
  const float qTurn = kGravity / vForTurn * sinf(roll) * tanf(clampf(
      roll, -1.2f, 1.2f));
  // At 8 m/s the elevator, too, has under half the effect it has at cruise
  // speed: with the cruise gains the nose stayed 1.5 deg under what was asked
  // all through the round-out.
#if FC_NAV
  const float pv = p_.cruise_speed_mps / maxf(landAirspeed(), 5.0f);
  const float pk = precise_ ? clampf(1.8f * pv * pv, 1.0f, 6.0f) : 1.0f, pki = precise_ ? 2.0f * pk : 1.0f;
#else
  const float pk = 1.0f, pki = 1.0f;   // (no landing by position there)
#endif
  const PidGains pitchG = {pk * p_.pitch_kp, pki * p_.pitch_ki, (precise_ ? 1.6f : 1.0f) * pk * p_.pitch_kd, 0.3f, -1.0f,
                           1.0f};
  const bool pitchIntegrate =
      airborne_ || (phase_ == FC_PHASE_TAKEOFF_ROLL && rotated_);
  if (phase_ == FC_PHASE_ROLLOUT || phase_ == FC_PHASE_TAXI)
    pitchPid_.reset();  // on the wheels: no integral wind-up
  e.pitch = pitchPid_.update(pitchG, pitchSp - pitch, q - qTurn, dt, 0.0f,
                             pitchIntegrate);

  // Detect low energy without a pitot: the elevator is (nearly) at full
  // nose-up but the aircraft is not climbing. A stall is close: roll wings
  // level, hold a modest attitude and add power until it recovers.
  const bool protPhase = airborne_ && useVz_ && !powerForSink_ &&
                         phase_ != FC_PHASE_FLARE && phase_ != FC_PHASE_ROLLOUT;
  if (protPhase && e.pitch >= 0.85f && vz < 0.3f) {
    if (lowEnergySinceMs_ == 0) lowEnergySinceMs_ = nowMs_;
    if (!lowEnergy_ && nowMs_ - lowEnergySinceMs_ > 400) {
      lowEnergy_ = true;
      faults_ |= FC_FAULT_LOW_ENERGY;
      emit(EV_LOW_ENERGY, att_.roll() * kRadToDeg);
    }
  } else {
    lowEnergySinceMs_ = 0;
  }
  if (lowEnergy_) {
    const bool ok = !protPhase || (e.pitch < 0.5f && vz > -0.5f);
    if (ok) {
      if (lowEnergyOkSinceMs_ == 0) lowEnergyOkSinceMs_ = nowMs_;
      if (nowMs_ - lowEnergyOkSinceMs_ > 1500) {
        lowEnergy_ = false;
        faults_ &= ~static_cast<uint32_t>(FC_FAULT_LOW_ENERGY);
        emit(EV_LOW_ENERGY_CLEARED);
      }
    } else {
      lowEnergyOkSinceMs_ = 0;
    }
  }

  // ---- Directional ----
  if (yawMode_ == YAW_STEER) {
    const bool rollout = phase_ == FC_PHASE_ROLLOUT;
    float want = rollout ? rolloutHdg_ : headingRef_;
#if FC_NAV
    // Rolling out on the runway: back to its middle, gently.
    if (rollout && onSpot_ && guided_ && nav_.out().mode == NAV_VIO && brakeV_ > 1.5f) {
      float x, y;
      toRunway(&x, &y);
      want -= clampf(0.10f * y, -0.14f, 0.14f);
    }
#endif
    float err = wrapPi(want - att_.yaw());
    // On the roll-out after landing well off the runway's heading (a
    // glide-down in a field), steer back towards it only gently: a full
    // rudder swerve at speed is a ground loop that drops a wingtip.
    if (rollout && rolloutOwnHeading_) err = clampf(err, -0.26f, 0.26f);
    // Twice the take-off's gain: the plane lands with a few degrees of crab,
    // and its tyres turn that into a swerve unless it is stopped early.
    const float u = (rollout ? 2.0f : 1.0f) * p_.steer_kp * err - p_.yaw_kd * r;
    e.yaw = clampf(u, -1.0f, 1.0f);
    // Weathervaning that full steering cannot hold: stop fighting it (a
    // full-rudder fight at speed ends in a ground loop). After 0.4 s at
    // full deflection with the error still growing, the roll-out heading
    // becomes where the plane points now.
    if (rollout) {
      const bool sat = absf(u) >= 1.0f && absf(err) > absf(prevSteerErr_) + 1e-4f;
      if (!sat) steerSatSinceMs_ = 0;
      else if (steerSatSinceMs_ == 0) steerSatSinceMs_ = nowMs_ ? nowMs_ : 1;
      else if (nowMs_ - steerSatSinceMs_ > 400) {
        rolloutHdg_ = att_.yaw();
        steerSatSinceMs_ = 0;
      }
      prevSteerErr_ = err;
    }
  } else if (yawMode_ == YAW_FLARE) {
    const float err = clampf(wrapPi(hdgSp_ - att_.yaw()), -0.26f, 0.26f);
    const float rSp = kGravity * sinf(roll) / vForTurn;
    e.yaw = clampf(2.5f * err + p_.yaw_kd * (rSp - r), -1.0f, 1.0f);
  } else if (yawMode_ == YAW_DAMPER) {
    // Coordinated-turn yaw rate: r = g * sin(phi) / V.
    const float rSp = kGravity * sinf(roll) / vForTurn;
    e.yaw = clampf(p_.yaw_kd * (rSp - r), -1.0f, 1.0f);
  } else {
    e.yaw = 0.0f;
  }
  if (phase_ == FC_PHASE_MANUAL && fbwCmd_.stabilized)
    e.yaw = clampf(e.yaw + fbwCmd_.yawAdd, -1.0f, 1.0f);

  // ---- Throttle ----
  // Motor deliberately off (glide-down, motor failure, gear-up landing):
  // no protection and no sink-rate loop may start it again.
  const bool motorOffLanding = glideForced_ || (faults_ & FC_FAULT_MOTOR) ||
                               phase_ == FC_PHASE_GLIDE_FAILSAFE ||
                               (phase_ == FC_PHASE_EMERGENCY_LAND && p_.glide_failsafe > 0.5f);
  if (motorOffLanding && airborne_) {
    thrCur_ = 0.0f;
    e.throttle = 0.0f;
    return;
  }
  // Speed floor ("alpha floor"): in powered flight below 1.1 x stall speed
  // the throttle goes to climb power whatever was asked, manual included.
  const bool poweredPhase = phase_ == FC_PHASE_CLIMB || phase_ == FC_PHASE_CRUISE ||
                            phase_ == FC_PHASE_ORBIT || phase_ == FC_PHASE_TUNE ||
                            phase_ == FC_PHASE_LINK_RECOVER || phase_ == FC_PHASE_SEARCH || phase_ == FC_PHASE_PLAN ||
                            (phase_ == FC_PHASE_MANUAL && fbwCmd_.stabilized);
  if (poweredPhase && airborne_ && airspeedHealthy_ && !motorOffLanding &&
      airspeed_ < 1.1f * tk_.speeds.vs * sqrtf(1.0f / maxf(cosf(att_.roll()), 0.5f))) {
    thrCur_ = slew(thrCur_, maxf(thrCur_, p_.thr_climb), 2.0f * p_.thr_slew_per_s * dt);
    e.throttle = thrCur_;
    return;
  }
  if (powerForSink_ && useVz_ && !motorOffLanding) {
    const PidGains tg = {p_.sink_thr_kp, p_.sink_thr_ki, 0.0f, 0.4f, -1.0f,
                         1.0f};
    const float t = thrTarget_ + sinkThrPid_.update(tg, vzSp_ - vz, 0.0f, dt);
    thrCur_ = slew(thrCur_, clampf(t, 0.0f, p_.thr_climb),
                   p_.thr_slew_per_s * dt);
  } else if (lowEnergy_ && !motorOffLanding) {
    thrCur_ = slew(thrCur_, maxf(thrTarget_, p_.thr_climb), 2.0f * p_.thr_slew_per_s * dt);
#if FC_NAV
  } else if (precise_) {
    const PidGains sg = {1.5f * p_.spd_kp, 1.5f * p_.spd_ki, 0.0f, 0.3f, -0.5f, 0.5f};
    // Sinking faster than asked by more than a little: power, at once.
    const float t = thrTarget_ + spdPid_.update(sg, speedSp_ - landAirspeed(), 0.0f, dt) +
                    0.5f * landLow_ + 0.4f * maxf(0.0f, vzSp_ - vz - (agl_ < 1.0f ? 0.3f : 0.4f));
    thrCur_ = slew(thrCur_, clampf(t, 0.0f, p_.thr_climb), p_.thr_slew_per_s * dt);
  } else if (ecoUsed_) {
    // The tuned speed: the throttle that drag, bank and climb need there.
    spdPid_.reset();
    thrCur_ = slew(thrCur_, eco_.throttle(), (eco_.low() ? 2.0f : 1.0f) * p_.thr_slew_per_s * dt);
#endif
  } else if (useSpeed_ && airspeedHealthy_) {
    const PidGains sg = {p_.spd_kp, p_.spd_ki, 0.0f, 0.3f, -0.5f, 0.5f};
    const float base = thrTarget_;
    const float t = base + spdPid_.update(sg, speedSp_ - airspeed_, 0.0f, dt);
    thrCur_ = slew(thrCur_, clampf(t, 0.0f, 1.0f), p_.thr_slew_per_s * dt);
  }
  e.throttle = thrCur_;
}

// ---------------------------------------------------------------------------
// LEDs and status
// ---------------------------------------------------------------------------
void FlightController::updateLeds(FcOutputs& out) {
  const uint32_t t = nowMs_;
  const uint32_t seriousFaults =
      FC_FAULT_IMU | FC_FAULT_CONFIG | FC_FAULT_BATTERY_CRIT |
      FC_FAULT_TAKEOFF_ABORT | FC_FAULT_UPSET | FC_FAULT_RC_LOST |
      FC_FAULT_NOT_LEVEL;
  out.error_led = (faults_ & seriousFaults) ? 1 : 0;
  if ((faults_ & FC_FAULT_BATTERY_LOW) && !out.error_led)
    out.error_led = ((t / 250) % 2) ? 1 : 0;  // blink = battery warning

  switch (phase_) {
    case FC_PHASE_CALIBRATING:
      out.status_led = ((t / 100) % 2) ? 1 : 0;  // very fast flicker
      break;
    case FC_PHASE_DISARMED:
      out.status_led = ((t % 1000) < 100) ? 1 : 0;  // short blip each second
      break;
    case FC_PHASE_WAIT_READY:
      // two blips a second while waiting, fast blink in the countdown
      out.status_led = ready_.stage == READY_COUNTDOWN ? (((t / 125) % 2) ? 1 : 0) : (((t % 500) < 100) ? 1 : 0);
      break;
    case FC_PHASE_ARMING:
      out.status_led = ((t / 125) % 2) ? 1 : 0;  // fast blink: motor soon!
      break;
    default:
      out.status_led = armed_ ? 1 : 0;
      break;
  }
}

void FlightController::fillStatus(const FcSensorFrame& s, float dtMs) {
  (void)s;
  st_.time_ms = nowMs_;
  st_.faults = faults_;
  st_.phase = phase_;
  st_.mission = armed_ ? mission_ : s.mission_select;
  st_.airborne = airborne_ ? 1 : 0;
  st_.calibrated = calibrated_ ? 1 : 0;
  st_.roll_deg = att_.roll() * kRadToDeg;
  st_.pitch_deg = att_.pitch() * kRadToDeg;
  st_.yaw_deg = att_.yaw() * kRadToDeg;
  st_.roll_sp_deg = rollCmd_ * kRadToDeg;
  st_.pitch_sp_deg = pitchSp_ * kRadToDeg;
  st_.altitude_m = alt_.altitude();
  st_.altitude_sp_m = altSp_;
  st_.agl_m = agl_;
  st_.climb_rate_mps = alt_.climbRate();
  st_.airspeed_mps = airspeed_;
  st_.battery_v = batteryV_;
  st_.throttle = thrCur_;
  st_.loop_dt_ms = dtMs;
}

}  // namespace fc

// ---------------------------------------------------------------------------
// Visual-inertial navigation (see nav_filter.h, pilink.h, pi/vio/)
// ---------------------------------------------------------------------------
namespace fc {

void FlightController::pushVio(const pilink::Vio& m) {
#if FC_NAV
  nav_.addVio(m);
#ifdef FC_WASM
  if (navTap.vio) navTap.vio(m);
#endif
#else
  (void)m;
#endif
}

void FlightController::pushFix(const pilink::Fix& m) {
#if FC_NAV
  nav_.addFix(m);
  lastFixMs_ = nowMs_ ? nowMs_ : 1;
#else
  (void)m;
#endif
}

void FlightController::pushRunway(const pilink::Runway& r) {
  if (armed_ && r.width_m == 0.0f && !seenPlain_) {
    seenPlain_ = true;
    emit(EV_RWY_PLAIN);
  }
  // It stood lined up on it: anything far from that is a mistake.
  if (!armed_ || !(absf(r.axis_rad) < 0.52f) || !(absf(r.centre_m) < 3.0f) || !(r.width_m > 0.3f && r.width_m < 60.0f) || !(r.length_m >= 0.0f && r.length_m < 3000.0f)) return;
  if (seen_.width_m <= 0.0f) emit(EV_RWY_SEEN, r.width_m);
  seen_ = r;
}

void FlightController::pushPiHealth(const pilink::Health& h) {
  piHealth_ = h;
  piHealthMs_ = nowMs_ ? nowMs_ : 1;
}

bool FlightController::piAlive() const {
  return piHealthMs_ != 0 && nowMs_ - piHealthMs_ < 3000;
}

void FlightController::piState(pilink::State* st) const {
  memset(st, 0, sizeof(*st));
  st->t_us = lastUs_;
  st->phase = phase_;
  st->armed = armed_ ? 1 : 0;
  st->airborne = airborne_ ? 1 : 0;
  st->reset_seq = vioResetSeq_;
  // Power: the camera and VIO run only from the arm request (so the clock
  // sync and the exposure settle during the wait) until disarm. On the
  // ground the Pi idles (STANDBY); with VIO disabled it is told OFF.
  if (p_.vio_enable < 0.5f) st->vio_req = pilink::VIO_OFF;
  else if (armed_ || phase_ == FC_PHASE_ARMING || phase_ == FC_PHASE_WAIT_READY) st->vio_req = pilink::VIO_RUN;
  else st->vio_req = pilink::VIO_STANDBY;
  st->quality = p_.vio_quality > 1.5f ? (vioMedium_ ? 1 : 0) : (p_.vio_quality > 0.5f ? 1 : 0);
  st->heading_ref_rad = headingRef_;
  st->altitude_m = st_.altitude_m;
  st->agl_m = aglFromRange_ ? agl_ : -1.0f;
  st->throttle = thrCur_;
  st->yaw_rad = att_.yaw();
  // The motion, for VIO to start again in the air.
  st->roll_rad = att_.roll();
  st->pitch_rad = att_.pitch();
  st->vel[2] = -climbRateForControl();
#if FC_NAV
  const NavOutput& no = nav_.out();
  if (airborne_ && (no.mode == NAV_VIO || no.mode == NAV_DEADRECKON)) {
    // Its airspeed and wind go on without VIO: good for this for a minute.
    st->vel[0] = no.vN;
    st->vel[1] = no.vE;
    st->vel_sd = no.mode == NAV_VIO && no.vioAgeMs < 1000 ? 1.0f : 2.0f;
  } else
#endif
  if (airborne_) {
    const float v = airspeedHealthy_ && airspeed_ > 0.0f ? airspeed_ : p_.cruise_speed_mps;
    st->vel[0] = v * cosf(att_.yaw());
    st->vel[1] = v * sinf(att_.yaw());
    st->vel_sd = 4.0f;  // the wind is not known
  }
  for (int i = 0; i < 3; ++i) st->gyro_bias[i] = gyroBias_[i] - att_.bias(i) + smgrGyroOffset(i);
#if FC_REDUNDANCY
  st->imu = smgr_.status().imu_active == 2 ? 1 : 0;
#endif
  st->moving = airborne_ || (armed_ && phase_ != FC_PHASE_ARMING) ? 1 : 0;
}

// What was taken off the active IMU's gyro before the estimator saw it.
float FlightController::smgrGyroOffset(int i) const {
#if FC_REDUNDANCY
  return smgr_.status().imu_active == 2 ? smgr_.gyroOffset(i) : 0.0f;
#else
  (void)i;
  return 0.0f;
#endif
}

#if FC_NAV
bool FlightController::vioHeightUsable() const {
  return p_.vio_use_alt > 0.5f && p_.vio_enable > 0.5f && nav_.out().heightOk;
}

// The speed that goes farthest on the battery: learns all flight long, flies
// it in the phases that ask for it (ecoWant_).
void FlightController::runEco(float dt) {
  const NavOutput& no = nav_.out();
  EcoInputs in;
  in.nowMs = nowMs_;
  in.dt = dt;
  in.airborne = airborne_ && armed_;
  in.active = ecoWant_ && p_.eco > 0.5f && !manual_ && !lowEnergy_ && !(faults_ & FC_FAULT_MOTOR) && !glideForced_ &&
              avoidKind_ == 0;
  in.pitotOk = airspeedHealthy_ && airspeed_ > 0.0f;
  in.pitot = airspeed_;
  in.navOk = no.mode == NAV_VIO || no.mode == NAV_DEADRECKON;
  in.navVio = no.mode == NAV_VIO;
  in.navVa = no.va;
  in.navSd = no.vaSd;
  // Wind along the way flown: on a heading only (round a circle it cancels).
  in.tail = 0.0f;
  if (useHeading_ && in.navOk && absf(wrapPi(hdgSp_ - att_.yaw())) < 0.35f)
    in.tail = no.wN * cosf(att_.yaw()) + no.wE * sinf(att_.yaw());
  in.pitch = att_.pitch();
  in.roll = att_.roll();
  in.rollSp = rollSp_;
  in.vz = climbRateForControl();
  in.vzSp = useAlt_ ? vzSp_ : 0.0f;
  in.nz = -accel_[2] / kGravity;
  in.power = batteryA_ >= 0.0f && batteryV_ > 0.0f ? batteryV_ * batteryA_ : -1.0f;
  in.rho = airDensity();
  in.mass = p_.mass_kg;
  in.wingArea = p_.wing_area_m2;
  in.wingSpan = p_.wing_span_m;
  in.thrust0 = p_.air_thrust_n > 0.0f ? p_.air_thrust_n : p_.static_thrust_n;
  in.propSpeed = p_.air_prop_speed_mps > 0.0f ? p_.air_prop_speed_mps : p_.prop_speed_mps;
  in.thrRef = p_.thr_climb;
  in.cd0 = no.cdAir > 0.0f ? no.cdAir : p_.cd0_air;
  in.vs = tk_.speeds.vs;
  in.margin = p_.eco_margin;
  in.thrMax = p_.thr_climb;
  in.endurance = p_.cruise_obj > 0.5f;
  in.slowest = ecoSlow_;
  in.force = phase_ == FC_PHASE_TUNE ? cal_.speedTarget() : 0.0f;
  eco_.step(in);
  const bool use = in.active && eco_.ok();
  if (use != ecoUsed_ && ecoWant_) emit(use ? EV_ECO_ON : EV_ECO_OFF, use ? maxf(eco_.best(), eco_.floorSpeed()) : 0.0f);
  ecoUsed_ = use;
  const bool low = use && eco_.low();
  if (low && !ecoLowPrev_) emit(EV_ECO_LOW, eco_.speed());
  ecoLowPrev_ = low;
}

void FlightController::runNav(float dt) {
  (void)dt;
  // Glide range, twice a second in the air (while gliding flyGlide does it).
  if (airborne_ && phase_ != FC_PHASE_EMERGENCY_LAND && phase_ != FC_PHASE_FLARE && nowMs_ - glPlanMs_ >= 500) {
    glPlanMs_ = nowMs_;
    gl_.active = 0;
    planGlide(1.12f);
  }
  // Pi health events.
  const bool alive = piAlive();
  if (alive != piWasAlive_) {
    piWasAlive_ = alive;
    if (alive) emit(EV_PI_READY, piHealth_.mode & 0x07);
    else emit(EV_PI_LOST);
  }
  // Under-voltage (Pi firmware flag bit 0) and thermal step-down (mode bit 4):
  // once each time they start.
  const bool uv = alive && (piHealth_.throttled & 0x01);
  const bool hot = alive && (piHealth_.mode & pilink::HEALTH_MODE_HOT);
  if (uv && !piWasUv_) emit(EV_PI_UNDERVOLT);
  if (hot && !piWasHot_) emit(EV_PI_HOT, piHealth_.temp_c);
  piWasUv_ = uv;
  piWasHot_ = hot;
  // 50 Hz is plenty for navigation and costs a quarter of the CPU time.
  if (navStepMs_ != 0 && nowMs_ - navStepMs_ < 20) return;
  navStepMs_ = nowMs_ ? nowMs_ : 1;
  NavInputs in;
  in.nowUs = lastUs_;
  in.heading = att_.yaw();
  in.pitch = att_.pitch();
  in.armed = armed_ && p_.vio_enable > 0.5f;
  in.airborne = airborne_;
  in.rollDist = tk_.rollDist;
  in.rollSpeed = airborne_ ? 0.0f : tk_.rollSpeed;
  in.runwayHeading = headingRef_;
  in.airspeedOk = airspeedHealthy_ && airspeed_ > 0.0f;
  in.airspeed = airspeed_;
  in.baroOk = baroHealthy_;
  in.climbRate = alt_.climbRate();
  in.magOk = p_.mag_use > 0.5f && p_.mag_field > 0.05f && !(faults_ & FC_FAULT_MAG);
  in.magBlendTauS = p_.mag_blend_tau_s;
  // Airspeed model (replaces the pitot when none is fitted)
  in.roll = att_.roll();
  in.throttle = maxf(thrCur_, 0.0f);
  in.thrRef = p_.thr_climb;
  in.rho = airDensity();
  in.massKg = p_.mass_kg;
  in.wingArea = p_.wing_area_m2;
  in.wingSpan = p_.wing_span_m;
  in.staticThrust = p_.air_thrust_n > 0.0f ? p_.air_thrust_n : p_.static_thrust_n;
  in.propSpeed = p_.air_prop_speed_mps > 0.0f ? p_.air_prop_speed_mps : p_.prop_speed_mps;
  in.cd0Air = p_.cd0_air;
  // Slant range -> horizontal: height above take-off and the dongle's place
  in.heightOk = baroHealthy_ || vioHeightUsable();
  in.height = alt_.altitude();
  in.anchorUp = p_.anchor_up_m;
  // Still (for the ground ring to the dongle): quiet for a second.
  {
    const float rate = sqrtf(gyro_[0] * gyro_[0] + gyro_[1] * gyro_[1] + gyro_[2] * gyro_[2]);
    const float acc = sqrtf(accel_[0] * accel_[0] + accel_[1] * accel_[1] + accel_[2] * accel_[2]);
    const bool quiet = !airborne_ && rate < kStillGyro && absf(acc - kGravity) < kStillAccel;
    if (!quiet) navQuietSinceMs_ = 0;
    else if (navQuietSinceMs_ == 0) navQuietSinceMs_ = nowMs_ ? nowMs_ : 1;
    in.still = navQuietSinceMs_ != 0 && nowMs_ - navQuietSinceMs_ >= 1000;
  }
  in.rssiP0 = p_.rssi_p0_dbm;
  in.rssiExp = p_.rssi_exp;
  in.rssiBank = static_cast<uint8_t>(p_.rssi_bank + 0.5f);
  in.dlFit = static_cast<uint8_t>(p_.dl_fit + 0.5f);
  in.dlFitSd = p_.dl_fit_sd_m;
  in.dlFitFrac = p_.dl_fit_frac;
  in.dlFitMirror = p_.dl_fit_mirror;
  in.navExp = static_cast<uint8_t>(p_.nav_exp + 0.5f);
  in.timeoutMs = p_.vio_timeout_ms;
  in.minFeatures = p_.vio_min_features;
  in.maxPosSd = p_.vio_max_pos_sd_m;
  nav_.step(in);
#ifdef FC_WASM
  if (navTap.step) navTap.step(in);
#endif
  const NavOutput& o = nav_.out();
  // Learning the link to VIO anew did not help (over 25 results in a row
  // rejected for the second time within 20 s): VIO itself is wrong and does not
  // notice. Ask for a new start, from this side's attitude and speed.
  const bool relearned = o.relearns > relearnsPrev_;  // (0 again with each flight)
  relearnsPrev_ = o.relearns;
  if (relearned) {
    if (relearnMs_ != 0 && nowMs_ - relearnMs_ < 20000 && (vioResetMs_ == 0 || nowMs_ - vioResetMs_ > 20000)) {
      ++vioResetSeq_;
      vioResetMs_ = nowMs_;
      relearnMs_ = 0;
    } else {
      relearnMs_ = nowMs_ ? nowMs_ : 1;
    }
  }
  // Auto quality: medium settings (more features, more power) only while
  // the light ones track too few features; back to light with margin.
  if (o.vioStatus == pilink::VIO_ST_OK || o.vioStatus == pilink::VIO_ST_DEGRADED) {
    if (!vioMedium_ && o.features < 2.0f * p_.vio_min_features) vioMedium_ = true;
    else if (vioMedium_ && o.features > 4.0f * p_.vio_min_features) vioMedium_ = false;
  }
  if (!armed_) vioMedium_ = false;
  // (Only once VIO has been used this flight: a plane flying without a Pi
  // is not "losing" anything.)
  if (o.mode != navModePrev_ && airborne_ && o.vioAgeMs != 0xFFFFFFFFu) {
    if (o.mode == NAV_VIO) emit(EV_NAV_VIO, o.features);
    else if (o.mode == NAV_DEADRECKON) emit(EV_NAV_DR, o.posSd);
    else if (o.mode == NAV_LOST) emit(EV_NAV_LOST, o.posSd);
  }
  navModePrev_ = o.mode;
  if (o.dlState == DL_LOCKED && dlStatePrev_ != DL_LOCKED) emit(EV_DONGLE_LOCK, sqrtf(o.dlN * o.dlN + o.dlE * o.dlE));
  if (o.fitReopens > fitReopensPrev_) emit(EV_DONGLE_FIT_DOUBT, fitApart_);
  else if (o.dlRechecks > dlRechecksPrev_) emit(EV_DONGLE_RECHECK, o.dlRechecks);
  fitReopensPrev_ = o.fitReopens;
  if (o.dlState == DL_LOCKED) fitApart_ = sqrtf(sqf(o.fitN - o.dlN) + sqf(o.fitE - o.dlE));
  dlStatePrev_ = o.dlState;
  // How the check ended.
  if (o.dlMoves > dlMovesPrev_) emit(EV_DONGLE_MOVED, o.dlMovedM);
  else if (dlCheckPrev_ && !o.dlCheck && armed_) emit(EV_DONGLE_KEPT, o.dlSd);
  dlMovesPrev_ = o.dlMoves;
  dlCheckPrev_ = o.dlCheck;
  dlRechecksPrev_ = o.dlRechecks;
}
#endif

}  // namespace fc
