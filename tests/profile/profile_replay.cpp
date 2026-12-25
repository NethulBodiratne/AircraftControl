// Replays a recorded flight (tests/profile/record_flight.py) through the
// flight core and times every control step. Run it plain for timings, or
// under valgrind --tool=callgrind for instruction counts per function:
//
//   cmake --build build --target profile_replay
//   python3 tests/profile/record_flight.py
//   build/profile_replay build/flight.bin
//   valgrind --tool=callgrind build/profile_replay build/flight.bin
//
// The PC numbers are not the ESP32's, but the ratios between versions of the
// code are what the comparison needs; the board's own `loop max` is the
// final word.
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#include "core/fc_types.h"

extern "C" {
void* fc_create();
void fc_destroy(void*);
int fc_set_param(void*, const char*, float);
void fc_step(void*, const FcSensorFrame*, uint32_t, FcOutputs*, FcStatus*);
void fc_push_vio(void*, uint32_t, const float*, const float*, float, float, float, int, int, int);
void fc_push_pi_health(void*, int, int, int, int, int);
int fc_poll_event(void*, char*, int);
}

int main(int argc, char** argv) {
  const char* path = argc > 1 ? argv[1] : "build/flight.bin";
  FILE* f = std::fopen(path, "rb");
  if (!f) {
    std::fprintf(stderr, "no recording at %s (run tests/profile/record_flight.py)\n", path);
    return 1;
  }
  void* h = fc_create();
  FcOutputs out;
  FcStatus st;
  char ev[256];
  uint32_t hd[2];
  std::vector<double> ns;
  std::vector<uint8_t> fr;
  bool ok = true;
  while (ok && std::fread(hd, 4, 2, f) == 2) {
    if (hd[0] == 0xFFFFFFFFu) {
      uint8_t b[44];
      ok = std::fread(b, 1, sizeof(b), f) == sizeof(b);
      uint32_t t;
      float p[3], v[3], y, ps, vs;
      uint16_t ft;
      std::memcpy(&t, b, 4);
      std::memcpy(p, b + 4, 12);
      std::memcpy(v, b + 16, 12);
      std::memcpy(&y, b + 28, 4);
      std::memcpy(&ps, b + 32, 4);
      std::memcpy(&vs, b + 36, 4);
      std::memcpy(&ft, b + 40, 2);
      fc_push_vio(h, t, p, v, y, ps, vs, ft, b[42], b[43]);
    } else if (hd[0] == 0xFFFFFFFEu) {
      int a[5];
      ok = std::fread(a, 4, 5, f) == 5;
      fc_push_pi_health(h, a[0], a[1], a[2], a[3], a[4]);
    } else if (hd[0] == 0xFFFFFFFDu) {
      char nm[96] = {0};
      float v = 0;
      ok = hd[1] < sizeof(nm) && std::fread(nm, 1, hd[1], f) == hd[1] && std::fread(&v, 4, 1, f) == 1;
      if (ok) fc_set_param(h, nm, v);
    } else {
      if (hd[1] != sizeof(FcSensorFrame)) {
        std::fprintf(stderr, "recording does not match this build (frame %u bytes, expected %u)\n", hd[1],
                     static_cast<unsigned>(sizeof(FcSensorFrame)));
        return 1;
      }
      fr.resize(hd[1]);
      ok = std::fread(fr.data(), 1, hd[1], f) == hd[1];
      if (!ok) break;
      const auto t0 = std::chrono::steady_clock::now();
      fc_step(h, reinterpret_cast<const FcSensorFrame*>(fr.data()), hd[0], &out, &st);
      ns.push_back(std::chrono::duration<double, std::nano>(std::chrono::steady_clock::now() - t0).count());
      while (fc_poll_event(h, ev, sizeof(ev))) {
      }
    }
  }
  std::fclose(f);
  fc_destroy(h);
  if (ns.empty()) return 1;
  std::vector<double> s(ns);
  std::sort(s.begin(), s.end());
  double sum = 0;
  for (double x : s) sum += x;
  std::printf("steps %zu  mean %.0f ns  p99 %.0f ns  max %.0f ns  (PC timings)\n", s.size(), sum / s.size(),
              s[s.size() * 99 / 100], s.back());
  return 0;
}
