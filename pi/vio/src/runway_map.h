// runway_map.h - Recognises the runway of this flight in the camera picture
// (docs/vio.md, "Runway recognition").
//
// On the take-off roll, in the climb and on every pass close to the runway the
// ground seen by the camera is laid out as seen from above, in the runway
// frame T (origin: the plane at the start of the roll, x along the flight
// computer's runway heading, y to its right), at the place the visual odometry
// gives. From that map comes the runway's outline: its two sides, its
// direction, the edge the tail stood on and, if it shows, the far end. On the
// way back the outline is drawn as it would look from where the plane believes
// it is and moved until it covers the runway in the picture: the shift says
// where the plane really is. The odometry's drift since take-off drops out.
//
// Nothing is assumed about the runway: any size and surface, light or dark,
// painted or not, as long as it differs in brightness from what lies beside
// it. No allocation, no dependencies: the same code runs on the Pi and, as
// WebAssembly, in the browser simulator.
#pragma once
#include <stdint.h>

namespace vio {

struct RunwayPose {
  float x, y;              // m in T
  float h;                 // camera height above the take-off ground, m
  float roll, pitch, yaw;  // rad, yaw from the runway heading
};

struct RunwayFix {
  float x, y;         // m in T, where the plane was in the picture
  float sdx, sdy;     // m, 1 sigma, along the runway and across it
  float dyaw, sdyaw;  // rad, heading correction found, 1 sigma
};

// What is known of how the odometry's pose and the learned outline are off, and
// how sure that is, errors that go together included. It goes from one picture
// to the next: a tilt of the camera or a wrong scale is the same in all of
// them, and tells itself from a wrong position as the distance shrinks.
struct RunwayBelief {
  // m, m, 1 (scale of the odometry), m (height), rad (roll, pitch, yaw), m
  // (far end), m (half width)
  enum { X, Y, SCALE, HEIGHT, ROLL, PITCH, YAW, END, HALF, N };
  float s[N];
  float P[N][N];
  void reset();
  RunwayPose at(const RunwayPose& odo) const;  // the odometry's pose, corrected
  float sd(int i) const;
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

  // Lays a picture on the map (grey, w x h as the camera set). Returns the
  // number of pixels used.
  int learn(const uint8_t* img, int stride, const RunwayPose& p);
  // The runway's shape from what has been seen so far. edge: x where it
  // begins (the tail wheel stood on it). false: it does not stand out from its
  // surroundings and cannot be recognised.
  bool outline(float edge);
  void findEnd();  // look again for a far end not seen so far
  float width() const { return out_.known ? 2.0f * out_.half : 0.0f; }   // m, 0 = not found
  float slope() const { return out_.slope; }     // rad, against the runway heading
  float centre() const { return out_.centre; }   // m, y of its middle at x = 0
  float length() const { return out_.known && !out_.open ? out_.end - out_.edge : 0.0f; }  // m, 0 = its end was not seen

  // Where was the plane really? odo: its pose by the odometry; b: what is known
  // of its errors, improved by this picture. search: look for the runway this
  // far round where it should be, m; 0: it is followed, only the last bit is
  // fitted. false: not recognised, b unchanged.
  bool match(const uint8_t* img, int stride, const RunwayPose& odo, RunwayBelief* b, float search, RunwayFix* out);
  // How much one picture says, 0..1: pictures close together make the same
  // mistakes.
  void setWeight(float w) { weight_ = w; }
  bool open() const { return out_.open; }

  float at(float x, float y) const { float q; return sample(x, y, 0.3f, &q) ? q : -1.0f; }   // brightness there, for tests
  // For tests. After match: best score, second best elsewhere, shift found
  // x, y, final score, that of the second, pixels, sdx. After
  // outline: how clear it was in each part (5), lines used, slope.
  float dbg[8];

 private:
  // Two layers: fine (0.25 m) round the runway, coarse (1 m) further out.
  struct Cell { float v, foot; };  // brightness; size of the pixel it came from (0 = unseen)
  static const int kFX = 720, kFY = 240, kCX = 520, kCY = 320;
  static constexpr float kFineCell = 0.25f, kFineLeft = -40.0f, kFineTop = -30.0f;
  // Outline: |y - centre - slope x| < half, edge < x < end (open: goes on
  // beyond, not seen); brightness inside and outside
  struct Outline { bool known, open; float edge, end, centre, slope, half, in, out; };
  static const int kPix = 1000;   // pixels compared at most
  struct Px { int16_t u, v; };

  bool ground(int u, int v, const float R[9], const RunwayPose& p, float* x, float* y, float* d) const;
  bool sample(float x, float y, float foot, float* out) const;
  struct Start { RunwayPose p; float near; };  // a rough answer; m to the runway's nearest part in view
  float refine(const RunwayPose& odo, const RunwayBelief& b, const float* start, RunwayBelief* post);
  static void rot(const RunwayPose& p, float R[9]);
  void follow(Outline* o, float from) const;
  int window(const RunwayPose& p, const float R[9], int most);
  void draw(const RunwayPose& p, float end, float half, int n, float* m) const;

  Cell fine_[kFX * kFY];
  Cell coarse_[kCX * kCY];
  float dir_[kW * kH * 3];
  uint8_t smooth_[kW * kH];
  Px px_[kPix];
  float m_[kPix], jm_[kPix], dm_[RunwayBelief::N][kPix];
  Outline out_;
  int stepCoarse_ = 1, stepFine_ = 1;
  float weight_ = 1.0f;
  int w_, h_;
  float sinDown_, pix_;    // pix_: angle of one pixel, rad
};

}  // namespace vio
