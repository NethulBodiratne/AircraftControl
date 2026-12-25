// runway_api.cpp - The Pi's runway recognition (pi/vio/src/runway_map.cpp)
// for the browser simulator, as a module of its own.
#include "../../pi/vio/src/runway_watch.h"
#define API extern "C" __attribute__((visibility("default")))
static vio::RunwayMap gMap;
static float gDir[vio::RunwayMap::kW * vio::RunwayMap::kH * 3];
static uint8_t gImg[vio::RunwayMap::kW * vio::RunwayMap::kH];
static float gOut[8];
static int gW = 0;
API float* rm_dir() { return gDir; }
API uint8_t* rm_img() { return gImg; }
API float* rm_out() { return gOut; }
API int rm_camera(int w, int h, float maxDown) { gW = w; return gMap.setCamera(gDir, w, h, maxDown) ? 1 : 0; }
API void rm_clear() { gMap.clear(); }
API float rm_extend(float edge) { gMap.outline(edge); return gMap.width(); }
API int rm_learn(float x, float y, float h, float r, float p, float yaw) { return gMap.learn(gImg, gW, vio::RunwayPose{x, y, h, r, p, yaw}); }
API int rm_match(float x, float y, float h, float r, float p, float yaw, float search) {
  vio::RunwayFix f = {0, 0, 0, 0, 0, 0};
  vio::RunwayBelief b;
  b.reset();
  b.P[0][0] = b.P[1][1] = 0.2f * search * search;
  const bool ok = gMap.match(gImg, gW, vio::RunwayPose{x, y, h, r, p, yaw}, &b, search, &f);
  gOut[0] = f.x; gOut[1] = f.y; gOut[2] = f.sdx; gOut[3] = f.sdy; gOut[4] = f.dyaw;
  return ok ? 1 : 0;
}
API float rm_dbg(int i) { return gMap.dbg[i]; }

// The logic round it, as the Pi runs it
static vio::RunwayWatch gWatch(gMap);
API void rw_start(float tail, float far, float mid, float near) {
  vio::RunwayWatch::Rates r;
  r.far = far; r.mid = mid; r.near = near;
  gWatch.setRates(r);
  gWatch.start(tail);
}
API int rw_wants(double t, float x, float y, float h, float r, float p, float yaw) { return gWatch.wants(t, vio::RunwayPose{x, y, h, r, p, yaw}) ? 1 : 0; }
API int rw_frame(double t, float x, float y, float h, float r, float p, float yaw) {
  vio::RunwayFix f = {0, 0, 0, 0, 0, 0};
  if (!gWatch.frame(t, gImg, gW, vio::RunwayPose{x, y, h, r, p, yaw}, &f)) return 0;
  gOut[0] = f.x; gOut[1] = f.y; gOut[2] = f.sdx; gOut[3] = f.sdy;
  return 1;
}
API float rw_due() { return gWatch.due(); }
API int rw_ready() { return gWatch.ready() ? 1 : 0; }
API int rw_count(int k) { return k == 0 ? gWatch.looks : k == 1 ? gWatch.found : gWatch.sent; }
API float rw_width() { return gMap.width(); }
API float rm_length() { return gMap.length(); }
API float rw_length() { return gWatch.length(); }
API float rm_at(float x, float y) { return gMap.at(x, y); }
API float rm_slope() { return gMap.slope(); }
API float rm_centre() { return gMap.centre(); }
API int rw_plain() { return gWatch.plain() ? 1 : 0; }
// What it knows of the odometry's errors, and how sure (RunwayBelief)
API float rw_belief(int i) { return gWatch.belief().s[i]; }
API float rw_belief_sd(int i) { return gWatch.belief().sd(i); }
API int rw_following() { return gWatch.following() ? 1 : 0; }
