// Prints one frame of every telemetry type, built from fixed values, then
// reads ground-station frames from stdin and prints how the firmware parsed
// them. tests/test_protocol.py uses this to check that ground/protocol.py and
// the firmware agree byte for byte.
#include <stdio.h>
#include <string.h>

#include "core/fc_types.h"
#include "link/telemetry.h"

int main() {
  FcStatus st;
  memset(&st, 0, sizeof(st));
  st.time_ms = 123456;
  st.phase = FC_PHASE_CRUISE;
  st.mission = FC_MISSION_CIRCUIT;
  st.airborne = 1;
  st.calibrated = 1;
  st.faults = 0x11;
  st.roll_deg = -12.3f; st.pitch_deg = 4.5f; st.yaw_deg = 271.0f;
  st.roll_sp_deg = -15.0f; st.pitch_sp_deg = 5.0f;
  st.altitude_m = 25.37f; st.altitude_sp_m = 30.0f; st.agl_m = 25.1f;
  st.climb_rate_mps = -0.42f; st.airspeed_mps = 13.6f;
  st.battery_v = 11.48f; st.throttle = 0.62f; st.loop_dt_ms = 5.01f;

  FcSensorFrame f;
  memset(&f, 0, sizeof(f));
  f.gyro[0] = 0.1f; f.gyro[1] = -0.02f; f.gyro[2] = 0.3f;
  f.accel[0] = 0.5f; f.accel[1] = -0.25f; f.accel[2] = -9.81f;
  f.imu_ok = 1;
  f.baro_pressure_pa = 101024.5f; f.baro_temp_c = 18.2f; f.baro_ok = 1;
  f.range_m = 7.5f; f.range_ok = 1; f.range_in_limits = 1;
  f.diff_pressure_pa = 113.4f; f.airspeed_ok = 1;
  f.battery_v = 11.5f; f.battery_ok = 1;
  const uint16_t rc[FC_RC_CHANNELS] = {1500, 1520, 1100, 1490, 1000, 1500};
  memcpy(f.rc_us, rc, sizeof(rc));
  f.rc_ok = 1;
  f.mission_select = 3;

  FcOutputs o;
  memset(&o, 0, sizeof(o));
  o.armed = 1; o.throttle = 0.62f;
  o.aileron_left_deg = 4.2f; o.aileron_right_deg = -4.2f;
  o.elevator_deg = -2.5f; o.rudder_deg = 1.0f;
  const uint16_t us[5] = {1580, 1420, 1450, 1520, 1620};
  memcpy(o.servo_us, us, sizeof(us));

  tlm::LinkInfo li = {10.5f, 9.9f, 0, 37.0f, 0};
  char buf[tlm::kMaxLine];
  tlm::encodeAtt(buf, sizeof(buf), st, f); fputs(buf, stdout);
  tlm::encodeImu(buf, sizeof(buf), st, f); fputs(buf, stdout);
  tlm::encodeAlt(buf, sizeof(buf), st, f); fputs(buf, stdout);
  tlm::encodeSen(buf, sizeof(buf), st, f); fputs(buf, stdout);
  tlm::encodeOut(buf, sizeof(buf), st, o); fputs(buf, stdout);
  tlm::encodeSys(buf, sizeof(buf), st, o, f, li); fputs(buf, stdout);
  tlm::encodeRc(buf, sizeof(buf), st, f); fputs(buf, stdout);
  fc::CalStatus cs;
  memset(&cs, 0, sizeof(cs));
  cs.mask = 15; cs.done = 3; cs.progress[0] = 100; cs.progress[1] = 100;
  cs.progress[2] = 66; cs.test = 1; cs.trim_roll = -0.042f; cs.trim_pitch = 0.11f;
  cs.thr_cruise = 0.53f; cs.roll_eff = 2.71f; cs.roll_ratio = 1.0f; cs.pitch_ratio = 1.0f;
  tlm::encodeCal(buf, sizeof(buf), st, cs); fputs(buf, stdout);
  tlm::encodeSpd(buf, sizeof(buf), st, cs, 1.0f, 12.5f); fputs(buf, stdout);
  fc::RedundancyStatus rs;
  memset(&rs, 0, sizeof(rs));
  rs.imu_active = 2; rs.imu1_ok = 0; rs.imu2_ok = 1; rs.imu2_present = 1; rs.gyro_diff_dps = 3.4f;
  rs.baro_src = 1; rs.baro1_ok = 1; rs.baro2_ok = 1; rs.baro2_present = 1;
  rs.mag_active = 1; rs.mag1_ok = 1; rs.mag2_ok = 1; rs.mag1_norm = 1.02f; rs.mag2_norm = 0.97f;
  rs.mag_hdg_deg = -123.4f; rs.mag_hdg_diff_deg = 4.5f; rs.magcal = 1; rs.magcal_pct = 75;
  tlm::encodeRed(buf, sizeof(buf), st, rs, 1.0f); fputs(buf, stdout);
  fc::FlightController::TakeoffInfo ti;
  memset(&ti, 0, sizeof(ti));
  ti.speeds.vs = 6.5f; ti.speeds.v1 = 2.9f; ti.speeds.vr = 7.2f; ti.speeds.v2 = 7.8f;
  ti.speeds.accel0 = 8.3f; ti.speeds.distRequired = 7.6f; ti.speeds.runwayOk = true;
  ti.rollSpeed = 5.5f; ti.rollDist = 3.1f; ti.gear = 4; ti.gearPos = 255; ti.touchdownVz = -0.12f; ti.fbwStab = 1; ti.accelRatio = 0.93f;
  tlm::encodeTko(buf, sizeof(buf), st, ti, 10.0f, 1.0f); fputs(buf, stdout);
  fc::NavOutput nv;
  memset(&nv, 0, sizeof(nv));
  nv.mode = fc::NAV_VIO; nv.pN = -123.4f; nv.pE = 56.7f; nv.vN = 11.2f; nv.vE = -3.4f;
  nv.wN = 2.5f; nv.wE = -1.5f; nv.va = 12.1f; nv.a = 0.5f; nv.s = 1.023f; nv.posSd = 7.8f;
  nv.height = 8.4f; nv.heightOk = true; nv.features = 64; nv.vioStatus = 2; nv.vioAgeMs = 40; nv.rejects = 3;
  tlm::encodeNav(buf, sizeof(buf), st, nv); fputs(buf, stdout);
  pilink::Health ph = {47, 61, 700, 52, 1, 9, 1, 0x05, 0, 90, 125, 41};
  tlm::encodePi(buf, sizeof(buf), st, ph, true, 2); fputs(buf, stdout);
  tlm::LnkInfo lk;
  memset(&lk, 0, sizeof(lk));
  lk.tier = 1; lk.rssi = -78; lk.lossPct = 4.0f; lk.ftmRun = 1; lk.ftmFrames = 16; lk.ftmPeriodMs = 200;
  lk.ftmReason = 12; lk.ftmValidPct = 88.0f; lk.ftmScatter = 1.25f; lk.range = 84.5f; lk.rangeSrc = 1;
  lk.rangeAgeMs = 700; lk.bw = 40; lk.bwReason = 2; lk.bwSwitching = 0; lk.dlState = 2; lk.dlN = -35.2f;
  lk.dlE = 30.4f; lk.dlSd = 6.3f; lk.dlR0 = 46.1f; lk.dlCands = 9; lk.dlClusters = 2; lk.dlLeadPct = 64.0f;
  lk.dlRechecks = 1; lk.reach = 132.0f; lk.reachRange = 108.4f; lk.reachState = 1;
  tlm::encodeLnk(buf, sizeof(buf), st, lk); fputs(buf, stdout);
  tlm::DlcInfo dc;
  memset(&dc, 0, sizeof(dc));
  dc.n = 2; dc.cN[0] = -35.0f; dc.cE[0] = 30.0f; dc.wPct[0] = 64; dc.cN[1] = 12.0f; dc.cE[1] = -44.0f; dc.wPct[1] = 33;
  tlm::encodeDlc(buf, sizeof(buf), st, dc); fputs(buf, stdout);
  tlm::DftInfo df;
  memset(&df, 0, sizeof(df));
  df.ok = 1; df.n = -33.4f; df.e = 28.1f; df.major = 6.2f; df.minor = 2.1f; df.angDeg = 35.0f; df.mirror = 42.0f;
  df.bias = 0.4f; df.used = 12; df.check = 2;
  tlm::encodeDft(buf, sizeof(buf), st, df); fputs(buf, stdout);
  const tlm::RdyInfo rd = {1, 9, 0, 41.5f, 1, 540};
  tlm::encodeRdy(buf, sizeof(buf), st, rd); fputs(buf, stdout);
  fc::FlightController::RunwayInfo rw;
  memset(&rw, 0, sizeof(rw));
  rw.src = 2; rw.known = 1; rw.ok = 1; rw.stage = 4; rw.n = -41.6f; rw.e = 12.3f; rw.hdg = -0.5f; rw.off = 1.4f; rw.togo = 88.0f;
  tlm::encodeRwy(buf, sizeof(buf), st, rw); fputs(buf, stdout);
  fc::FlightController::PlanInfo pi;
  memset(&pi, 0, sizeof(pi));
  pi.state = 3; pi.n = 4; pi.laps = 2; pi.crc = 51234; pi.cur = 2; pi.lap = 1; pi.stage = 1; pi.togo = 12.0f; pi.tN = -30.0f; pi.tE = 77.0f; pi.alt = 15.0f; pi.left = 1.5f;
  tlm::encodeFpl(buf, sizeof(buf), st, pi); fputs(buf, stdout);
  const fc::FlightController::NoFlyInfo nz = {2, 3, 2, 1, 24220, -4.0f};
  tlm::encodeNfz(buf, sizeof(buf), st, nz); fputs(buf, stdout);
  fc::FlightController gfc;
  gfc.begin();
  tlm::encodeGld(buf, sizeof(buf), st, gfc); fputs(buf, stdout);
  const fc::EcoLearned el = {-0.0593f, 0.197f, {6.7f, 16.4f, 4.56f}, 1, 1, 0, 1.1f};
  gfc.loadEco(el);
  tlm::encodeEco(buf, sizeof(buf), st, gfc); fputs(buf, stdout);
  tlm::RngInfo rg;
  memset(&rg, 0, sizeof(rg));
  rg.n = 2; rg.seq[0] = 65535; rg.code[0] = 10; rg.cN[0] = -120.4f; rg.cE[0] = 230.6f; rg.r[0] = 148.25f; rg.lo[0] = 146.6f; rg.hi[0] = 149.9f;
  rg.seq[1] = 65534; rg.code[1] = 22; rg.cN[1] = -118.0f; rg.cE[1] = 228.0f; rg.r[1] = 180.0f; rg.lo[1] = 110.0f; rg.hi[1] = 290.0f;
  size_t rn = tlm::encodeRng(buf, sizeof(buf), st, rg); fputs(buf, stdout);
  if (rn == 0) { fputs("RNG too long\n", stderr); return 1; }
  tlm::encodeEvt(buf, sizeof(buf), st.time_ms, 1, "BATTERY LOW 10.4"); fputs(buf, stdout);
  tlm::encodeAck(buf, sizeof(buf), "mission 3", true, "mission 3"); fputs(buf, stdout);
  fputs("END\n", stdout);

  // Ground-station frames from stdin -> parsed result.
  char line[256];
  while (fgets(line, sizeof(line), stdin)) {
    line[strcspn(line, "\r\n")] = '\0';
    tlm::GcsMessage m;
    if (!tlm::parseGcsLine(line, m)) { puts("INVALID"); continue; }
    switch (m.kind) {
      case tlm::GCS_HEARTBEAT: printf("HB %u\n", (unsigned)m.seq); break;
      case tlm::GCS_MANUAL:
        printf("MAN %u %.3f %.3f %.3f %.3f\n", m.manual_enable, (double)m.roll,
               (double)m.pitch, (double)m.yaw, (double)m.throttle);
        break;
      case tlm::GCS_COMMAND: printf("CMD %s\n", m.command); break;
      default: puts("NONE");
    }
  }
  return 0;
}
