// Unit tests for the Pi program parts that do not need the camera or Basalt,
// plus an end-to-end link test through a pseudo-terminal.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <algorithm>
#include <cstring>
#include <fcntl.h>
#include <termios.h>
#include <fstream>
#include <string>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <vector>

#include "app.h"
#include "blade_mask.h"
#include "clock_sync.h"
#include "config.h"
#include "core/pilink.h"
#include "exposure.h"
#include "frames.h"
#include "live.h"
#include "core/fc_types.h"
#include "recorder.h"
#include "runway_task.h"
#include "session.h"
#include "pool.h"
#include "system.h"

static int gChecks = 0, gFails = 0;
#define CHECK(c)                                                    \
  do {                                                              \
    ++gChecks;                                                      \
    if (!(c)) {                                                     \
      ++gFails;                                                     \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);      \
    }                                                               \
  } while (0)
#define NEAR(a, b, tol) CHECK(std::fabs((a) - (b)) <= (tol))

using namespace vio;

static void testClockSync() {
  // Flight-computer clock runs from 4294000000 us (wraps soon); Pi = flight computer + 5 s.
  ClockSync c;
  const int64_t offset = 5000000000LL;
  uint32_t fcUs = 4294000000u;
  int64_t fcExt = fcUs;
  unsigned seed = 1;
  for (int i = 0; i < 2000; ++i) {
    const int64_t wire = 500000;  // 0.5 ms on the wire
    seed = seed * 1103515245u + 12345u;
    const int64_t jitter = (seed >> 8) % 3000000;  // up to 3 ms extra (scheduling)
    c.add(fcUs, fcExt * 1000 + offset + wire + jitter, wire);
    fcUs += 5000;  // 200 Hz, crosses the 32-bit wrap
    fcExt += 5000;
  }
  CHECK(c.valid());
  // The minimum filter keeps the offset within the smallest jitter seen.
  NEAR(static_cast<double>(c.offsetNs() - offset), 0.0, 100000.0);
  const int64_t t = c.fcToPi(fcUs);
  NEAR(static_cast<double>(t - (fcExt * 1000 + offset)), 0.0, 100000.0);
  CHECK(c.piToFc(t) - fcUs + 100 < 200);  // round trip within 0.1 ms
}

static void testBladeMask() {
  const int w = 64, h = 40;
  std::vector<uint8_t> img(w * h, 150);
  BladeMask m;
  BladeMaskConfig cfg;
  m.configure(cfg);
  // Learn the background.
  for (int k = 0; k < 5; ++k) {
    std::vector<uint8_t> f(img);
    m.apply(f.data(), w, h, w);
  }
  // A dark blade 4 px wide crosses the image.
  std::vector<uint8_t> f(img);
  for (int y = 0; y < h; ++y)
    for (int x = 30; x < 34; ++x) f[y * w + x] = 20;
  const float share = m.apply(f.data(), w, h, w);
  CHECK(share > 0.05f && share < 0.2f);
  int dark = 0;
  for (uint8_t v : f) dark += v < 100;
  CHECK(dark == 0);  // filled with the background
  // A dark area that stays (a tree line) becomes background, not blade.
  std::vector<uint8_t> scene(img);
  for (int y = 30; y < h; ++y)
    for (int x = 0; x < w; ++x) scene[y * w + x] = 40;
  float last = 1;
  for (int k = 0; k < 60; ++k) {
    std::vector<uint8_t> g(scene);
    last = m.apply(g.data(), w, h, w);
  }
  CHECK(last < 0.02f);
  // Camera buffer -> separate output (padded stride), same result as in place.
  {
    BladeMask a, b2;
    a.configure(BladeMaskConfig());
    b2.configure(BladeMaskConfig());
    const int stride = w + 16;
    std::vector<uint8_t> cam(stride * h, 150), out(w * h, 0), inplace(w * h, 150);
    for (int k = 0; k < 3; ++k) {
      std::vector<uint8_t> c1(cam), c2(inplace);
      a.apply(c1.data(), stride, out.data(), w, w, h);
      b2.apply(c2.data(), w, h, w);
    }
    for (int y = 0; y < h; ++y)
      for (int x = 40; x < 43; ++x) cam[y * stride + x] = 15, inplace[y * w + x] = 15;
    const float s1 = a.apply(cam.data(), stride, out.data(), w, w, h);
    const float s2 = b2.apply(inplace.data(), w, h, w);
    CHECK(s1 == s2 && s1 > 0.0f && out == inplace);
    CHECK(cam[5 * stride + 41] == 15);  // the camera buffer is not touched
  }
  // Disabled: no change.
  cfg.enabled = false;
  m.configure(cfg);
  std::vector<uint8_t> g(f);
  for (int y = 0; y < h; ++y) g[y * w + 10] = 10;
  CHECK(m.apply(g.data(), w, h, w) == 0.0f && g[10] == 10);
}

static void testExposure() {
  ExposureControl ae;
  ExposureConfig c;
  ae.configure(c);
  // Scene brightness proportional to exposure x gain: converge to target.
  const float scene = 0.03f;  // mean per (us x gain)
  const int w = 32, h = 20;
  std::vector<uint8_t> img(w * h);
  for (int k = 0; k < 40; ++k) {
    const float mean = std::min(255.0f, scene * ae.exposureUs() * ae.gain());
    std::fill(img.begin(), img.end(), static_cast<uint8_t>(mean));
    ae.update(img.data(), w, h, w);
  }
  NEAR(scene * ae.exposureUs() * ae.gain(), c.targetMean, 6.0);
  CHECK(ae.exposureUs() <= c.maxExposureUs);
  // Dark scene: exposure capped at the blur limit, gain takes over.
  for (int k = 0; k < 60; ++k) {
    const float mean = std::min(255.0f, 0.004f * ae.exposureUs() * ae.gain());
    std::fill(img.begin(), img.end(), static_cast<uint8_t>(mean));
    ae.update(img.data(), w, h, w);
  }
  CHECK(ae.exposureUs() == c.maxExposureUs);
  CHECK(ae.gain() > 4.0f && ae.gain() <= c.maxGain);
  // Bright sky in the upper part does not matter: metering is on the lower part.
  ExposureControl ae2;
  ae2.configure(c);
  for (int k = 0; k < 40; ++k) {
    const float ground = std::min(255.0f, 0.03f * ae2.exposureUs() * ae2.gain());
    for (int y = 0; y < h; ++y)
      for (int x = 0; x < w; ++x) img[y * w + x] = y < h * 0.4 ? 255 : static_cast<uint8_t>(ground);
    ae2.update(img.data(), w, h, w);
  }
  NEAR(0.03f * ae2.exposureUs() * ae2.gain(), c.targetMean, 6.0);
}

static void testFrames() {
  // Basalt world: x forward, y left, z up. Plane flying along world +y
  // (90 deg left) means yaw -90 deg in V (z down, y right).
  const double R[9] = {0, -1, 0, 1, 0, 0, 0, 0, 1};  // body x -> world +y
  NEAR(yawInV(R), -M_PI / 2, 1e-6);
  const double w[3] = {1, 2, 3};
  float v[3];
  worldToV(w, v);
  CHECK(v[0] == 1 && v[1] == -2 && v[2] == -3);
}

static void testConfig() {
  const char* path = "/tmp/test_pi.conf";
  {
    std::ofstream f(path);
    f << "# comment\nuart = /dev/ttyAMA0\nbaud=921600\nfps = 15  # inline\nhdr = 1\n"
         "blade_mask = 0\nae_max_gain = 4\nrun_max_mhz = 800\nwifi_off_in_flight = 1\n";
  }
  Config c;
  std::string err;
  CHECK(c.load(path, &err));
  CHECK(c.uart == "/dev/ttyAMA0" && c.baud == 921600 && c.fps == 15 && c.hdr);
  CHECK(!c.blade.enabled && c.exposure.maxGain == 4.0f && c.runMaxMhz == 800 && c.wifiOffInFlight);
  {
    std::ofstream f(path);
    f << "nonsense\n";
  }
  Config d;
  CHECK(!d.load(path, &err) && !err.empty());
  Config e;
  CHECK(!e.load("/nonexistent/x.conf", &err));
  // The shipped config file parses and matches the defaults.
  Config shipped;
  CHECK(shipped.load(SOURCE_DIR "/config/aircraft-vio.conf", &err));
  Config def;
  CHECK(shipped.width == def.width && shipped.fps == def.fps && shipped.runMaxMhz == def.runMaxMhz &&
        shipped.lightGrid == def.lightGrid && shipped.blade.darkLevel == def.blade.darkLevel &&
        shipped.exposure.maxExposureUs == def.exposure.maxExposureUs && shipped.baud == def.baud);
  CHECK(shipped.live == def.live && shipped.liveCodec == def.liveCodec && shipped.liveTransport == def.liveTransport &&
        shipped.livePort == def.livePort && shipped.liveHost == def.liveHost);
  {
    std::ofstream f(path);
    f << "live = 1\nlive_codec = mjpeg\nlive_transport = tcp\nlive_host = 10.0.0.5\nlive_port = 6000\n"
         "live_fps = 10\nlive_jpeg_quality = 40\nlive_key_s = 0.5\n";
  }
  Config l;
  CHECK(l.load(path, &err) && l.live && l.liveCodec == "mjpeg" && l.liveTransport == "tcp" &&
        l.liveHost == "10.0.0.5" && l.livePort == 6000 && l.liveFps == 10 && l.liveJpegQuality == 40 &&
        l.liveKeyS == 0.5f);
  {
    std::ofstream f(path);
    f << "live_codec = vp9\n";
  }
  Config bad;
  CHECK(!bad.load(path, &err) && err.find("live_codec") != std::string::npos);
}

static void testRecorder() {
  const std::string base = "/tmp/test_pi_rec";
  if (std::system(("rm -rf " + base).c_str()) != 0) {}
  Recorder r;
  std::string err;
  CHECK(r.start(base, true, &err));
  const float g[3] = {0.1f, 0.2f, 0.3f}, a[3] = {0, 0, -9.81f};
  for (int i = 0; i < 100; ++i) { r.imu(1000000LL * i, 0, g, a); r.imu(1000000LL * i, 1, a, g); }
  std::vector<uint8_t> img(16 * 8, 77);
  r.frame(123456789, img.data(), 16, 8, 16);
  r.line("vio.csv", "1,2,3\n");
  const std::string dir = r.dir();
  r.stop();
  std::ifstream imu(dir + "/mav0/imu0/data.csv");
  int lines = 0;
  std::string l;
  while (std::getline(imu, l)) ++lines;
  CHECK(lines == 101);
  std::ifstream pgm(dir + "/mav0/cam0/data/123456789.pgm", std::ios::binary);
  std::string magic;
  int w = 0, h = 0, mx = 0;
  pgm >> magic >> w >> h >> mx;
  CHECK(magic == "P5" && w == 16 && h == 8 && mx == 255);
  std::ifstream cam(dir + "/mav0/cam0/data.csv");
  std::getline(cam, l);
  std::getline(cam, l);
  CHECK(l == "123456789,123456789.pgm");
}

// A flight past a made-up runway: 3 m wide, 20 m long, paler than the grass,
// seen by a 90 degree camera. The odometry has drifted by the time it returns.
static float groundShade(float x, float y) {
  const float g = 100.0f + 8.0f * std::sin(0.31f * x + 1.0f) * std::sin(0.23f * y) + 5.0f * std::sin(1.3f * x) * std::sin(1.1f * y + 0.4f);
  return x > -0.65f && x < 19.35f && std::fabs(y) < 1.5f ? 150.0f + 0.3f * (g - 100.0f) : g;
}

static void testRunwayTask() {
  const int w = 376, h = 240;
  std::vector<float> rays(3 * w * h);
  const float f = w / 2.0f;
  for (int v = 0; v < h; ++v)
    for (int u = 0; u < w; ++u) {
      const float y = (u + 0.5f - w / 2.0f) / f, z = (v + 0.5f - h / 2.0f) / f, n = std::sqrt(1 + y * y + z * z);
      float* d = &rays[3 * (v * w + u)];
      d[0] = 1 / n; d[1] = y / n; d[2] = z / n;
    }
  Config cfg;
  cfg.pinThreads = false;
  RunwayTask task(cfg);
  const float arm[3] = {0.2f, 0, 0};
  CHECK(!RunwayTask(cfg).start(rays, w + 1, h, arm));
  CHECK(task.start(rays, w, h, arm));
  // The V frame is turned 40 degrees from the compass, whose runway is at 70.
  const float hdg = 1.22f, turn = 0.70f;
  float driftX = 0, driftY = 0;                             // m, in T
  int64_t t = 1000000000LL;
  std::vector<uint8_t> img(w * h);
  unsigned seed = 3;
  auto see = [&](float x, float y, float alt, float pitch, float yaw, uint8_t phase, bool wait) {
    const float cp = std::cos(pitch), sp = std::sin(pitch), cy = std::cos(yaw), sy = std::sin(yaw);
    const float H = alt + 0.25f, cx = x + arm[0] * cp * cy, cyy = y + arm[0] * cp * sy;
    for (int i = 0; i < w * h; ++i) {
      const float* d = &rays[3 * i];
      const float fx = cp * d[0] + sp * d[2], fz = -sp * d[0] + cp * d[2];
      float g = 200;
      if (fz > 0.004f) { const float k = H / fz; g = groundShade(cx + k * (fx * cy - d[1] * sy), cyy + k * (fx * sy + d[1] * cy)); }
      seed = seed * 1103515245u + 12345u;
      img[i] = static_cast<uint8_t>(g + static_cast<float>((seed >> 16) % 7) - 3.0f);
    }
    // The pose, as Basalt gives it: world z up, turned.
    VioResult r;
    r.tNs = t;
    const float a = hdg + turn, ox = x + driftX, oy = y + driftY, yv = yaw + a;
    const double vx = std::cos(a) * ox - std::sin(a) * oy + 5, vy = std::sin(a) * ox + std::cos(a) * oy - 3;
    r.pos[0] = vx; r.pos[1] = -vy; r.pos[2] = alt + 1;
    const double RV[9] = {cp * std::cos(yv), -std::sin(yv), sp * std::cos(yv), cp * std::sin(yv), std::cos(yv), sp * std::sin(yv), -sp, 0, cp};
    for (int i = 0; i < 9; ++i) r.R[i] = i < 3 ? RV[i] : -RV[i];
    pilink::State s;
    std::memset(&s, 0, sizeof(s));
    s.armed = 1;
    s.phase = phase;
    s.heading_ref_rad = hdg;
    s.yaw_rad = hdg + yaw;
    s.altitude_m = alt;
    s.agl_m = -1;
    task.state(s, t - 80000000LL);
    task.frame(t, img.data());
    task.result(r);
    if (wait) usleep(15000);
    t += 100000000LL;
  };
  for (int i = 0; i < 5; ++i) see(0, 0, 0, 0.1f, 0, FC_PHASE_ARMING, false);
  for (float x = 0; x < 125; x += 1.0f) see(x, 0, std::max(0.0f, 0.12f * (x - 9)), x < 4 ? 0.1f : 0.05f, 0, x < 9 ? FC_PHASE_TAKEOFF_ROLL : FC_PHASE_CLIMB, true);
  usleep(200000);
  CHECK(task.learned());
  pilink::Runway rw;
  CHECK(task.runway(&rw));
  NEAR(rw.width_m, 3.0f, 0.4f);
  NEAR(rw.length_m, 20.0f, 2.0f);
  NEAR(rw.axis_rad, 0.0f, 0.03f);
  NEAR(rw.centre_m, 0.0f, 0.25f);
  driftX = 2.0f;
  driftY = -1.2f;
  int64_t ft;
  RunwayFix fx;
  int fixes = 0;
  float ex = 9, ey = 9;
  for (float x = -90; x < -9; x += 1.0f) {
    see(x, 0.4f, 0.08f * -x + 0.3f, 0.02f, 0.0f, FC_PHASE_APPROACH, true);
    usleep(20000);
    if (task.fix(&ft, &fx)) {
      ++fixes;
      ex = fx.x - (x - 1e-8f * static_cast<float>(t - 100000000LL - ft));
      ey = fx.y - 0.4f;
    }
  }
  CHECK(fixes >= 5);
  NEAR(ex, 0.0f, 1.2f);  // most of the drift is gone, 10 m out
  NEAR(ey, 0.0f, 0.4f);
  // Pictures come faster than they are worked on: the ones between are
  // skipped, none waits.
  int due;
  int looks, sent, skipped, ms;
  task.times(&ms, &due);
  CHECK(ms >= 1 && (due == 500 || due == 250 || due == 125 || due == 50));  // time taken and time there was
  task.times(&ms, &due);
  CHECK(ms == 0 && due == 0);                  // reported once
  task.counts(&looks, &sent, &skipped, &ms);
  const int before = skipped;
  for (int i = 0; i < 40; ++i) see(-8 + 0.05f * i, 0.4f, 0.9f, 0.02f, 0.0f, FC_PHASE_APPROACH, false);
  task.counts(&looks, &sent, &skipped, &ms);
  std::printf("runway task: %d looks, %d fixes, last off by %.2f %.2f m, %d ms at most, %d skipped\n", looks, sent, ex, ey, ms, skipped - before);
  // The odometry starts again in a new frame: it carries on.
  task.lost();
  task.stop();
  CHECK(!task.running());
}

// End to end: run the program on a pseudo-terminal, act as the flight computer.
static void testLink() {
  const int master = posix_openpt(O_RDWR | O_NOCTTY);
  CHECK(master >= 0);
  if (master < 0) return;
  grantpt(master);
  unlockpt(master);
  const std::string slave = ptsname(master);
  {
    // raw mode on the master side too
    struct termios t;
    tcgetattr(master, &t);
    cfmakeraw(&t);
    tcsetattr(master, TCSANOW, &t);
  }
  Config cfg;
  cfg.uart = slave;
  cfg.record = false;
  cfg.video = false;
  const std::string haltMark = "/tmp/test_pi_halt";
  unlink(haltMark.c_str());
  cfg.poweroffCmd = "touch " + haltMark;
  cfg.calibDir = "/tmp/test_pi_calib";
  if (std::system("rm -rf /tmp/test_pi_calib") != 0) {}
  App app(cfg);
  std::string err;
  CHECK(app.open(&err));
  std::thread th([&] { app.loop(); });

  pilink::Parser parser;
  int health = 0, vioInit = 0, vioOff = 0, lastMode = -1;
  auto pump = [&](int ms) {
    const int64_t end = monotonicNs() + ms * 1000000LL;
    uint8_t buf[512];
    while (monotonicNs() < end) {
      const long n = read(master, buf, sizeof(buf));
      if (n <= 0) {
        usleep(2000);
        continue;
      }
      for (long i = 0; i < n; ++i) {
        if (!parser.feed(buf[i])) continue;
        if (parser.type() == pilink::MSG_HEALTH) {
          ++health;
          pilink::Health hh;
          if (pilink::decodeHealth(parser.payload(), parser.length(), &hh)) lastMode = hh.mode;
        }
        if (parser.type() == pilink::MSG_VIO) {
          pilink::Vio v;
          if (pilink::decodeVio(parser.payload(), parser.length(), &v)) {
            if (v.status == pilink::VIO_ST_INIT) ++vioInit;
            if (v.status == pilink::VIO_ST_OFF) ++vioOff;
          }
        }
      }
    }
  };
  fcntl(master, F_SETFL, O_NONBLOCK);
  pump(1200);
  CHECK(health >= 1);  // HEALTH even before any STATE
  CHECK(!app.running());

  // Arm: STATE RUN at 5 Hz, IMU at 200 Hz.
  pilink::State st;
  std::memset(&st, 0, sizeof(st));
  st.vio_req = pilink::VIO_RUN;
  st.armed = 1;
  uint8_t frame[pilink::kMaxFrame];
  const uint32_t fcStart = 4294960000u;  // wraps during the test
  const int64_t t0 = monotonicNs();
  for (int i = 0; i < 300; ++i) {
    const uint32_t fcUs = fcStart + static_cast<uint32_t>((monotonicNs() - t0) / 1000);
    if (i % 40 == 0) {
      st.t_us = fcUs;
      if (write(master, frame, pilink::encodeState(st, frame, sizeof(frame))) < 0) {}
    }
    pilink::ImuSample im;
    std::memset(&im, 0, sizeof(im));
    im.t_us = fcUs;
    im.accel[2] = -9.81f;
    if (write(master, frame, pilink::encodeImu(im, frame, sizeof(frame))) < 0) {}
    pump(5);
  }
  CHECK(app.running());
  CHECK(app.clock().valid());
  CHECK(vioInit >= 1);  // the camera is missing here, so VIO never leaves INIT
  // Heat: at 76 C the Pi reports the step-down; back to normal below 70 C.
  app.testTemperature(76);
  for (int k = 0; k < 30 && !(lastMode >= 0 && (lastMode & pilink::HEALTH_MODE_HOT)); ++k) pump(100);
  CHECK(lastMode >= 0 && (lastMode & pilink::HEALTH_MODE_HOT));
  app.testTemperature(65);
  for (int k = 0; k < 30 && (lastMode & pilink::HEALTH_MODE_HOT); ++k) pump(100);
  CHECK(!(lastMode & pilink::HEALTH_MODE_HOT));
  // Disarm.
  st.vio_req = pilink::VIO_STANDBY;
  st.armed = 0;
  if (write(master, frame, pilink::encodeState(st, frame, sizeof(frame))) < 0) {}
  // A slow machine may still be busy starting the run: allow up to 5 s.
  for (int k = 0; k < 50 && (app.running() || vioOff == 0); ++k) pump(100);
  CHECK(!app.running());
  CHECK(vioOff >= 1);

  // Readiness: without frames it is a fault, not "ready"; with frames fed
  // and the clock synchronised it turns ready (not armed: the wait).
  st.vio_req = pilink::VIO_RUN;
  uint8_t imuId = 0;
  bool bothImus = false;
  auto imuFor = [&](int n) {
    for (int i = 0; i < n; ++i) {
      const uint32_t fcUs = fcStart + static_cast<uint32_t>((monotonicNs() - t0) / 1000);
      if (i % 40 == 0) {
        st.t_us = fcUs;
        if (write(master, frame, pilink::encodeState(st, frame, sizeof(frame))) < 0) {}
      }
      pilink::ImuSample im;
      std::memset(&im, 0, sizeof(im));
      im.t_us = fcUs;
      im.imu_id = imuId;
      im.accel[2] = -9.81f;
      if (write(master, frame, pilink::encodeImu(im, frame, sizeof(frame))) < 0) {}
      im.imu_id = 1;
      if (bothImus && write(master, frame, pilink::encodeImu(im, frame, sizeof(frame))) < 0) {}
      pump(5);
    }
  };
  imuFor(300);
  CHECK(app.running());
  CHECK(!(lastMode & pilink::HEALTH_MODE_READY));
  CHECK(lastMode & pilink::HEALTH_MODE_FAULT);
  app.testFrames(100);
  imuFor(160);
#ifndef WITH_BASALT  // (with Basalt a calibration is missing here: rightly a fault)
  CHECK(lastMode & pilink::HEALTH_MODE_READY);
  CHECK(!(lastMode & pilink::HEALTH_MODE_FAULT));
#endif
  // The flight computer goes over to its backup IMU: a new VIO session.
  const uint8_t seq = app.sessionSeq();
  imuId = 1;
  imuFor(20);
  CHECK(app.imuId() == 1 && app.sessionSeq() == static_cast<uint8_t>(seq + 1));
  imuFor(20);
  CHECK(app.sessionSeq() == static_cast<uint8_t>(seq + 1));  // once
  imuId = 0;
  // Recording for the calibration: pictures and both IMUs, never while armed.
  st.vio_req = pilink::VIO_CALIB;
  st.armed = 1;
  imuFor(80);
  CHECK(!app.running());
  st.armed = 0;
  bothImus = true;
  imuFor(60);
  CHECK(app.running());
  app.testFrames(10);
  imuFor(60);
  CHECK(!(lastMode & (pilink::HEALTH_MODE_FAULT | pilink::HEALTH_MODE_READY)));
  st.vio_req = pilink::VIO_STANDBY;
  bothImus = false;
  imuFor(80);
  CHECK(!app.running());
  {
    std::string dir;
    if (FILE* p = popen(("ls -d " + cfg.calibDir + "/*/mav0").c_str(), "r")) {
      char b[256] = {0};
      if (std::fgets(b, sizeof(b), p)) dir = std::string(b, std::strcspn(b, "\n"));
      pclose(p);
    }
    auto lines = [](const std::string& f) {
      std::ifstream is(f);
      std::string l;
      int n = 0;
      while (std::getline(is, l)) ++n;
      return n;
    };
    CHECK(lines(dir + "/imu0/data.csv") > 40);
    CHECK(lines(dir + "/imu1/data.csv") > 40);
    CHECK(lines(dir + "/cam0/data.csv") >= 8);
    CHECK(lines(dir + "/../camera.txt") == 1);
  }
  // Shutdown: ignored while armed, done when asked twice on the ground.
  st.vio_req = pilink::VIO_SHUTDOWN;
  st.armed = 1;
  for (int i = 0; i < 3; ++i) { if (write(master, frame, pilink::encodeState(st, frame, sizeof(frame))) < 0) {} pump(50); }
  CHECK(!app.powerOffSent());
  st.armed = 0;
  if (write(master, frame, pilink::encodeState(st, frame, sizeof(frame))) < 0) {}
  pump(100);
  CHECK(!app.powerOffSent());
  if (write(master, frame, pilink::encodeState(st, frame, sizeof(frame))) < 0) {}
  pump(500);
  CHECK(app.powerOffSent());
  CHECK(lastMode & pilink::HEALTH_MODE_POWEROFF);
  CHECK(!app.running());
  CHECK(access(haltMark.c_str(), F_OK) == 0);  // the command ran
  app.stop();
  th.join();
  close(master);
}

static void testPool() {
  Pool<int> p;
  int made = 0;
  auto make = [&] { ++made; return new int(0); };
  std::shared_ptr<int> a = p.get(make, 4);
  std::shared_ptr<int> b = p.get(make, 4);  // a still held: a second object
  CHECK(made == 2 && a != b);
  b.reset();                                 // released: reused, nothing new
  std::shared_ptr<int> c = p.get(make, 4);
  CHECK(made == 2 && p.size() == 2);
  c.reset();
  // A thousand get/release cycles allocate nothing more.
  for (int i = 0; i < 1000; ++i) {
    std::shared_ptr<int> d = p.get(make, 4);
    (void)d;
  }
  CHECK(made == 2);
  // Past maxSize, with everything held: one-offs, not kept.
  std::shared_ptr<int> e = p.get(make, 4), f = p.get(make, 4), g = p.get(make, 4), h = p.get(make, 4);
  CHECK(p.size() == 4 && made == 5);  // e reused the free one; h is a one-off
}

static void testRecorderFrames() {
  // 60 frames through the slot ring: every one written, none dropped.
  const std::string base = "/tmp/test_pi_rec2";
  if (std::system(("rm -rf " + base).c_str()) != 0) {}
  Recorder r;
  std::string err;
  CHECK(r.start(base, true, &err));
  std::vector<uint8_t> img(376 * 240);
  for (int i = 0; i < 60; ++i) {
    std::fill(img.begin(), img.end(), static_cast<uint8_t>(i));
    r.frame(1000 + i, img.data(), 376, 240, 376);
    usleep(2000);
  }
  const std::string dir = r.dir();
  const uint32_t dropped = r.framesDropped();
  r.stop();
  int files = 0;
  for (int i = 0; i < 60; ++i) {
    std::ifstream f(dir + "/mav0/cam0/data/" + std::to_string(1000 + i) + ".pgm", std::ios::binary);
    if (!f) continue;
    std::string magic;
    int w, h, mx;
    f >> magic >> w >> h >> mx;
    f.get();
    const int v = f.get();
    if (v == i) ++files;  // the right image in the right file
  }
  CHECK(files + static_cast<int>(dropped) == 60);
  CHECK(files >= 50);
}

// Live video: packets as the ground station (ground/gcs.py) expects them,
// and a real UDP round trip on the loopback.
static void testLive() {
  std::vector<uint8_t> frame(3000);
  for (size_t i = 0; i < frame.size(); ++i) frame[i] = static_cast<uint8_t>(i * 7);
  auto pk = vio::live::packetize(vio::LiveCodec::JPEG, 42, 1234, frame.data(), frame.size());
  CHECK(pk.size() == 3);
  CHECK(pk[0][0] == 'A' && pk[0][1] == 'V' && pk[0][2] == 1 && pk[0][3] == 2);
  CHECK(pk[2][8] == 2 && pk[2][10] == 3 && pk[0][4] == 42);
  CHECK(pk[0].size() == vio::live::kHeader + vio::live::kChunk && pk[2].size() == vio::live::kHeader + 200);
  std::vector<uint8_t> back;
  for (auto& p : pk) back.insert(back.end(), p.begin() + vio::live::kHeader, p.end());
  CHECK(back == frame);
  CHECK(vio::live::packetize(vio::LiveCodec::H264, 0, 0, nullptr, 0).size() == 1);  // empty frame: header only

  int rx = socket(AF_INET, SOCK_DGRAM, 0);
  sockaddr_in a{};
  a.sin_family = AF_INET;
  a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  bind(rx, reinterpret_cast<sockaddr*>(&a), sizeof(a));
  socklen_t al = sizeof(a);
  getsockname(rx, reinterpret_cast<sockaddr*>(&a), &al);
  vio::LiveSender tx;
  std::string err;
  CHECK(tx.open("udp", "127.0.0.1", ntohs(a.sin_port), &err));
  tx.send(vio::LiveCodec::H264, frame.data(), frame.size(), 5000000000LL);
  size_t got = 0;
  uint8_t buf[2000];
  for (int i = 0; i < 3; ++i) {
    const ssize_t n = recv(rx, buf, sizeof(buf), MSG_DONTWAIT);
    if (n > 0) got += static_cast<size_t>(n) - vio::live::kHeader;
  }
  CHECK(got == frame.size() && tx.stats().frames == 1 && tx.stats().bytes == frame.size());
  close(rx);
  CHECK(!tx.open("carrier pigeon", "127.0.0.1", 1, &err));

  // TCP: header + length + the whole frame, after the connection is made.
  int ls = socket(AF_INET, SOCK_STREAM, 0);
  sockaddr_in la{};
  la.sin_family = AF_INET;
  la.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  bind(ls, reinterpret_cast<sockaddr*>(&la), sizeof(la));
  listen(ls, 1);
  socklen_t ll = sizeof(la);
  getsockname(ls, reinterpret_cast<sockaddr*>(&la), &ll);
  vio::LiveSender tt;
  CHECK(tt.open("tcp", "127.0.0.1", ntohs(la.sin_port), &err));
  for (int i = 0; i < 5 && tt.stats().frames == 0; ++i) {
    tt.send(vio::LiveCodec::JPEG, frame.data(), frame.size(), 1000000LL);
    usleep(20000);
  }
  int cs = accept(ls, nullptr, nullptr);
  std::vector<uint8_t> in;
  for (int i = 0; i < 50 && in.size() < vio::live::kHeader + 4 + frame.size(); ++i) {
    uint8_t b[4096];
    const ssize_t n = recv(cs, b, sizeof(b), MSG_DONTWAIT);
    if (n > 0) in.insert(in.end(), b, b + n);
    else usleep(5000);
  }
  CHECK(tt.stats().frames == 1 && in.size() == vio::live::kHeader + 4 + frame.size());
  CHECK(in.size() >= 20 && in[3] == 2 && in[16] == (frame.size() & 0xff) && in[17] == (frame.size() >> 8));
  CHECK(in.size() >= 20 && std::equal(frame.begin(), frame.end(), in.begin() + 20));
  close(cs);
  close(ls);
}

// How VIO starts (session.h): a stand-in for Basalt that notes what it is
// started with, and a flight worked out on paper: standing, a take-off run,
// climbing, a steady turn.
class FakeBackend : public VioBackend {
 public:
  const char* name() const override { return "fake"; }
  bool start(int, int imuId, std::string*) override { run_ = true; begun_ = false; imu_ = imuId; ++starts; out_.clear(); return true; }
  void begin(const VioStart& s) override { begun_ = true; last = s; }
  bool begun() const override { return begun_; }
  void stop() override { run_ = begun_ = false; }
  bool running() const override { return run_; }
  void imu(int64_t, const float*, const float*) override {}
  void frame(int64_t, const uint8_t*, int, int, int) override {}
  void height(double h, double sd) override { h_ = h; hsd_ = sd; }
  bool poll(VioResult* r) override {
    if (out_.empty()) return false;
    *r = out_.front();
    out_.erase(out_.begin());
    return true;
  }
  int lastFeatures() const override { return 40; }
  VioStart last;
  std::vector<VioResult> out_;
  int starts = 0, imu_ = 0;
  double h_ = 0, hsd_ = 0;

 private:
  bool run_ = false, begun_ = false;
};

struct PaperFlight {
  // World with z up. Speed and heading rate over time; the wings bank as the turn needs.
  static double speed(double t) { return t < 5 ? 0 : t < 9 ? 3.0 * (t - 5) : 12.0; }
  static double turn(double t) { return t < 14 ? 0 : 0.5; }
  static double yaw(double t) { return t < 14 ? 0.7 : 0.7 + 0.5 * (t - 14); }  // z-down heading
  static double bank(double t) { return t < 14 ? 0 : std::atan(12.0 * 0.5 / 9.80665); }
  static double climb(double t) { return t < 9 ? 0 : t < 10 ? 2.0 * (t - 9) : 2.0; }
  // body axes: what the IMU reads, and the attitude (level nose, banked)
  static void imu(double t, float g[3], float a[3]) {
    const double b = bank(t), w = turn(t), f = t >= 5 && t < 9 ? 3.0 : 0.0, up = 9.80665 + (t >= 9 && t < 10 ? 2.0 : 0.0), c = speed(t) * w;
    g[0] = 0;
    g[1] = static_cast<float>(w * std::sin(b));
    g[2] = static_cast<float>(w * std::cos(b));
    a[0] = static_cast<float>(f);
    a[1] = static_cast<float>(c * std::cos(b) - up * std::sin(b));
    a[2] = static_cast<float>(-c * std::sin(b) - up * std::cos(b));
  }
  static void vel(double t, double v[3]) { v[0] = speed(t) * std::cos(yaw(t)); v[1] = -speed(t) * std::sin(yaw(t)); v[2] = climb(t); }
  static pilink::State state(double t, float bg) {
    pilink::State s;
    std::memset(&s, 0, sizeof(s));
    double v[3];
    vel(t, v);
    s.moving = t > 5;
    s.armed = 1;
    s.airborne = t > 9;
    s.yaw_rad = static_cast<float>(std::remainder(yaw(t), 2 * M_PI));
    s.roll_rad = static_cast<float>(bank(t));
    s.vel[0] = static_cast<float>(v[0]);
    s.vel[1] = static_cast<float>(-v[1]);
    s.vel[2] = static_cast<float>(-v[2]);
    s.vel_sd = s.airborne ? 1.0f : 0.0f;
    s.altitude_m = t > 9 ? static_cast<float>(2.0 * (t - 9)) : 0.0f;
    s.agl_m = -1;
    for (float& b : s.gyro_bias) b = bg;
    s.imu = bg < 0;
    return s;
  }
};

static int64_t ns(double t) { return static_cast<int64_t>(t * 1e9) + 1000000000000LL; }

// Runs the paper flight from t0 to t1; the samples come from the backup IMU
// after failAt (0.2 s of a frozen main one before it).
static bool runPaper(VioSession& s, FakeBackend& b, double t0, double t1, double failAt = 1e9, bool results = true, double scale = 1.0, bool states = true) {
  static const uint8_t img[4] = {0};
  bool switched = false, told = false;
  float fg[3] = {0}, fa[3] = {0};
  for (int i = static_cast<int>(t0 * 200 + 0.5); i < static_cast<int>(t1 * 200 + 0.5); ++i) {
    const double t = i / 200.0;
    float g[3], a[3];
    PaperFlight::imu(t, g, a);
    const int id = t > failAt ? 1 : 0;
    for (float& x : g) x += id ? -0.02f : 0.01f;  // each IMU its own gyro bias
    if (t > failAt - 0.2 && !id) { std::memcpy(g, fg, sizeof(g)); std::memcpy(a, fa, sizeof(a)); }
    else { std::memcpy(fg, g, sizeof(g)); std::memcpy(fa, a, sizeof(a)); }
    // 5 a second, and one at once when the IMU changes (app.cpp, piService)
    if (states && (i % 40 == 0 || (id && !told))) s.state(PaperFlight::state(t, id ? -0.02f : 0.01f), ns(t));
    told = id;
    if (!s.imu(ns(t), id, g, a)) {
      switched = true;
      std::string err;
      s.restart(0, &err);
    }
    if (i % 10 == 0) {
      s.frame(ns(t), img, 2, 2, 2);
      if (b.begun() && results) {
        VioResult r;
        r.tNs = ns(t);
        PaperFlight::vel(t, r.vel);
        for (double& v : r.vel) v *= scale;
        const double y = PaperFlight::yaw(t), k = PaperFlight::bank(t), cr = std::cos(k), sr = std::sin(k), cy = std::cos(y), sy = std::sin(y);
        const double R[9] = {cy, -cr * sy, sr * sy, -sy, -cr * cy, sr * cy, 0, -sr, -cr};
        std::memcpy(r.R, R, sizeof(R));
        r.features = 40;
        for (int q = 0; q < 3; ++q) r.bg[q] = 0.01;
        b.out_.push_back(r);
      }
      VioResult r;
      while (s.poll(&r)) {
      }
    }
  }
  return switched;
}

static void testSession() {
  std::string err;
  double v[3];
  {  // Standing still nothing starts; at the first movement it does, at rest.
    FakeBackend b;
    VioSession s(&b);
    CHECK(s.start(0, &err));
    runPaper(s, b, 0, 4.9);
    CHECK(!b.begun());
    runPaper(s, b, 4.9, 6);
    CHECK(b.begun() && b.last.warm && std::string(s.how()) == "at the first movement");
    CHECK(std::hypot(b.last.vel[0], b.last.vel[1]) < 0.6);
    for (int i = 0; i < 3; ++i) NEAR(b.last.bg[i], 0.01, 0.001);
    CHECK(b.last.velSd < 0.1);
    CHECK(b.hsd_ == 0);  // no height on the ground
    runPaper(s, b, 6, 12);
    CHECK(b.hsd_ > 0.5);
    NEAR(b.h_, 6.0 + 0.25, 0.2);
    // The main IMU freezes in the climb: started again on the backup, at speed.
    CHECK(runPaper(s, b, 12, 13.055, 13.0));
    CHECK(b.begun() && b.last.warm && b.imu_ == 1 && b.starts == 2);
    PaperFlight::vel(13.05, v);
    for (int i = 0; i < 3; ++i) NEAR(b.last.vel[i], v[i], 0.4);
    for (int i = 0; i < 3; ++i) NEAR(b.last.bg[i], -0.02, 0.001);  // the backup's own
    CHECK(std::string(s.how()) == "from the last estimate");
    CHECK(!s.wrong());
  }
  {  // The same in a turn: 0.2 s of frozen readings bridged.
    FakeBackend b;
    VioSession s(&b);
    s.start(0, &err);
    runPaper(s, b, 0, 16);
    CHECK(runPaper(s, b, 16, 18.055, 18.0));
    PaperFlight::vel(18.05, v);
    for (int i = 0; i < 3; ++i) NEAR(b.last.vel[i], v[i], 0.6);
    // The start leans as the plane does (its down axis against the world's).
    NEAR(b.last.R[8], -std::cos(PaperFlight::bank(18)), 0.03);
    NEAR(b.last.R[7], -std::sin(PaperFlight::bank(18)), 0.03);
  }
  {  // The program starts in the air (it crashed): only the flight computer knows.
    FakeBackend b;
    VioSession s(&b);
    s.start(0, &err);
    runPaper(s, b, 15, 15.5);
    CHECK(b.begun() && std::string(s.how()) == "from the flight computer");
    PaperFlight::vel(15.0, v);
    for (int i = 0; i < 3; ++i) NEAR(b.last.vel[i], v[i], 0.5);
    CHECK(b.last.velSd >= 0.5);
  }
  {  // Tracking lost and the last estimate was nonsense: not carried on.
    FakeBackend b;
    VioSession s(&b);
    s.start(0, &err);
    runPaper(s, b, 0, 11);
    runPaper(s, b, 11, 13, 1e9, true, 2.5);
    CHECK(s.wrong());
    s.restart(0, &err);
    runPaper(s, b, 13, 13.1, 1e9, false);
    CHECK(std::string(s.how()) == "from the flight computer");
    NEAR(std::hypot(b.last.vel[0], b.last.vel[1]), 12.0, 0.5);
    CHECK(!s.wrong());
  }
  {  // Without any state from the flight computer it still finds a start.
    FakeBackend b;
    VioSession s(&b);
    s.start(0, &err);
    runPaper(s, b, 0, 11, 1e9, true, 1.0, false);
    CHECK(b.begun());
    s.restart(0, &err);
    runPaper(s, b, 11, 11.1, 1e9, false, 1.0, false);
    CHECK(b.begun() && std::string(s.how()) == "from the last estimate");
    NEAR(std::hypot(b.last.vel[0], b.last.vel[1]), 12.0, 0.3);
  }
}

int main() {
  testClockSync();
  testSession();
  testBladeMask();
  testExposure();
  testFrames();
  testConfig();
  testRecorder();
  testRecorderFrames();
  testPool();
  testRunwayTask();
  testLink();
  testLive();
  std::printf("%d checks, %d failures\n", gChecks, gFails);
  return gFails ? 1 : 0;
}
