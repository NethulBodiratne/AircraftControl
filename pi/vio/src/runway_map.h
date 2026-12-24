// runway_map.h - Recognises the runway of this flight in the camera picture
// (docs/vio.md, "Runway recognition").
//
// On the take-off roll, in the climb and on every pass close to the runway the
// ground seen by the camera is laid out as seen from above, in the runway
// frame T (origin: the plane at arming, x along the runway heading, y to its
// right), at the place the visual odometry gives. On the way back a picture is
// compared with what that map would look like from where the plane believes it
// is: the shifts between the two say where it really is. The odometry's drift
// since the take-off drops out.
//
// Nothing is assumed about the runway: size, surface and paint do not matter,
// and the ground round it counts as much. No allocation, no dependencies: the
// same code runs on the Pi and, as WebAssembly, in the browser simulator.
#pragma once
#include <stdint.h>

namespace vio {

struct RunwayPose {
  float x, y;              // m in T
  float h;                 // camera height above the take-off ground, m
  float roll, pitch, yaw;  // rad, yaw from the runway heading
};

struct RunwayFix {
  float x, y;    // m in T, where the plane was in the picture
  float sdx, sdy;  // m, 1 sigma, along the runway and across it
  int blocks;    // pieces of the picture that agree
  int tried;     // pieces compared
  float dyaw, sdyaw;  // rad, heading correction found, 1 sigma
};

class RunwayMap {
 public:
  static const int kW = 376, kH = 240;  // picture size at most
  RunwayMap();
  // dir: w*h unit vectors (forward, right, down) in body axes, the direction
  // each pixel looks in. maxDown: ignore rays further below the nose, rad.
  bool setCamera(const float* dir, int w, int h, float maxDown = 0.5f);
  void clear();  // a new flight
  bool hasCamera() const { return w_ > 0; }

  // Lays a picture on the map (grey, w x h as the camera set). foot: what a
  // pixel may cover at most. Returns the number of pixels used.
  int learn(const uint8_t* img, int stride, const RunwayPose& p);
  // The camera looks ahead: the first metres of the runway and the ground
  // before it are never seen at take-off. With the runway's edge known (the
  // tail wheel stood on it, at x = edge) its cross-section is carried back to
  // there. false: the runway does not stand out from its surroundings.
  bool extend(float edge);
  // The runway as a whole: sides, near edge, far end (runway_outline.cpp).
  // false as above.
  bool outline(float edge);
  float width() const { return out_.known ? 2.0f * out_.half : 0.0f; }   // m, 0 = not found
  float slope() const { return out_.slope; }     // rad, against the take-off heading
  float centre() const { return out_.centre; }   // m, of its middle at x = 0
  float length() const { return out_.known && !out_.open ? out_.end - out_.edge : 0.0f; }  // m, 0 = its end was not seen
  // How much of the ground round the runway is known: cells of 1 m.
  int known() const { return known_; }
  bool ready() const { return known_ > 1500; }

  // Where was the plane really? p: where it believes it is. search: how far
  // off that may be, m. false: not recognised.
  // yawSd: how well its heading is known, rad.
  bool match(const uint8_t* img, int stride, const RunwayPose& p, float search, RunwayFix* out, float yawSd = 0.02f);

  const float* predicted() const { return pred_; }
  float at(float x, float y) const { float q; return sample(x, y, 0.3f, &q) ? q : -1.0f; }   // brightness there, for tests
  const float* scores() const { return score_; }
  float dbg[8];  // of the last match: best score, contrast, shift found x, y, spread x, y, pieces, outcome

 private:
  // Two layers: fine (0.25 m) round the runway, coarse (1 m) further out.
  struct Cell { float v, foot, made; };  // brightness; size of the pixel it came from (0 = unseen); 1 = extended, not seen
  static const int kFX = 720, kFY = 240, kCX = 520, kCY = 320;
  static const int kBu = 17, kBv = 7;             // block, px (odd): wide and flat, as ground seen from low down is
  static const int kMaxBlocks = 400;
  bool ground(int u, int v, const float R[9], const RunwayPose& p, float* x, float* y, float* d) const;
  bool sample(float x, float y, float foot, float* out) const;
  static void rot(const RunwayPose& p, float R[9]);
  void pixels(int u, int v, const float f[3], float* du, float* dv) const;
  void predict(const RunwayPose& p, const float R[9]);
  float piece(int cu, int cv, float* t) const;
  float fits(const uint8_t* img, int stride, int cu, int cv, const float* t, float tt) const;
  // Outline: |y - centre - slope x| < half, edge < x < end (open: goes on
  // beyond, not seen); brightness inside and outside
  struct Outline { bool known, open; float edge, end, centre, slope, half, in, out; };
  bool fitOutline(const RunwayPose& p0, float search, float yawSd, RunwayFix* out);
  int window(const RunwayPose& p, const float R[9], int most);
  void draw(const RunwayPose& p, float end, float half, int n, float* m) const;
  bool matchPieces(const RunwayPose& p0, float search, RunwayFix* out);
  // A piece of the predicted picture and how well it fits (x 100) at every
  // shift up to kRu, kRv pixels.
  static const int kVote = 90, kRu = 48, kRv = 18;
  struct Vote { float x, y, d, w; int16_t u, v, ru, rv; int8_t sc[(2 * kRu + 1) * (2 * kRv + 1)]; };

  static const int kPix = 1500;
  struct Px { int16_t u, v; };
  Px px_[kPix];
  float m_[kPix], dm_[8][kPix];
  Outline out_;
  static constexpr float kFineCell = 0.25f, kFineLeft = -40.0f, kFineTop = -30.0f;

  Cell fine_[kFX * kFY];
  Cell coarse_[kCX * kCY];
  float dir_[kW * kH * 3];
  float pred_[kW * kH];    // the map as it would look; < 0 = not known
  uint8_t smooth_[kW * kH];
  Vote vote_[kVote];
  float shift_[kVote][2], score_[25 * 25];
  float J_[kMaxBlocks][2][6], z_[kMaxBlocks][2], wt_[kMaxBlocks];
  int w_, h_, known_;
  float maxDown_, pix_;    // pix_: angle of one pixel, rad
};

}  // namespace vio
