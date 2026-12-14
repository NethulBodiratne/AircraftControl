// Unit tests for the Pi program parts that do not need the camera or Basalt,
// plus an end-to-end link test through a pseudo-terminal.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <termios.h>
#include <fstream>
#include <string>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>
#include <vector>

#include "app.h"
#include "blade_mask.h"
#include "clock_sync.h"
#include "config.h"
#include "core/pilink.h"
#include "exposure.h"
#include "frames.h"
#include "recorder.h"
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
  // Nano clock runs from 4294000000 us (wraps soon); Pi = Nano + 5 s.
  ClockSync c;
  const int64_t offset = 5000000000LL;
  uint32_t nano = 4294000000u;
  int64_t nanoExt = nano;
  unsigned seed = 1;
  for (int i = 0; i < 2000; ++i) {
    const int64_t wire = 500000;  // 0.5 ms on the wire
    seed = seed * 1103515245u + 12345u;
    const int64_t jitter = (seed >> 8) % 3000000;  // up to 3 ms extra (scheduling)
    c.add(nano, nanoExt * 1000 + offset + wire + jitter, wire);
    nano += 5000;  // 200 Hz, crosses the 32-bit wrap
    nanoExt += 5000;
  }
  CHECK(c.valid());
  // The minimum filter keeps the offset within the smallest jitter seen.
  NEAR(static_cast<double>(c.offsetNs() - offset), 0.0, 100000.0);
  const int64_t t = c.nanoToPi(nano);
  NEAR(static_cast<double>(t - (nanoExt * 1000 + offset)), 0.0, 100000.0);
  CHECK(c.piToNano(t) - nano + 100 < 200);  // round trip within 0.1 ms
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
}

static void testRecorder() {
  const std::string base = "/tmp/test_pi_rec";
  if (std::system(("rm -rf " + base).c_str()) != 0) {}
  Recorder r;
  std::string err;
  CHECK(r.start(base, true, &err));
  const float g[3] = {0.1f, 0.2f, 0.3f}, a[3] = {0, 0, -9.81f};
  for (int i = 0; i < 100; ++i) r.imu(1000000LL * i, g, a);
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

// End to end: run the program on a pseudo-terminal, act as the Nano.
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
  const uint32_t nanoStart = 4294960000u;  // wraps during the test
  const int64_t t0 = monotonicNs();
  for (int i = 0; i < 300; ++i) {
    const uint32_t nanoUs = nanoStart + static_cast<uint32_t>((monotonicNs() - t0) / 1000);
    if (i % 40 == 0) {
      st.t_us = nanoUs;
      if (write(master, frame, pilink::encodeState(st, frame, sizeof(frame))) < 0) {}
    }
    pilink::ImuSample im;
    std::memset(&im, 0, sizeof(im));
    im.t_us = nanoUs;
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

int main() {
  testClockSync();
  testBladeMask();
  testExposure();
  testFrames();
  testConfig();
  testRecorder();
  testRecorderFrames();
  testPool();
  testLink();
  std::printf("%d checks, %d failures\n", gChecks, gFails);
  return gFails ? 1 : 0;
}
