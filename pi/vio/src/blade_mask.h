// blade_mask.h - Hides propeller blades from the VIO.
//
// The camera sits in the canopy behind the propeller disc, so a blade
// crosses every frame. At 1-2 ms exposure each blade is frozen as a dark
// band (bent by the rolling shutter) in a different place every frame:
// nothing on it tracks, but it covers the scene behind it. A pixel counts
// as blade when it is
//   * dark in absolute terms (blades are black), and
//   * much darker than the scene was there (the background estimate).
// Blade pixels (grown by one pixel) are replaced by the background, so the
// optical flow sees the scene, slightly older, instead of the blade. The
// background follows every pixel that is not blade.
//
// Plain C++ on 8-bit greyscale; the cost is one pass over a 376 x 240
// image (about 0.3 ms on the Pi Zero 2 W).
#pragma once
#include <cstdint>
#include <vector>

namespace vio {

struct BladeMaskConfig {
  int darkLevel = 60;     // blade pixels are below this (0..255)
  int darkerBy = 45;      // ... and this much darker than the background
  int rowTop = 0;         // rows where blades can appear (the prop disc)
  int rowBottom = 1 << 30;
  bool enabled = true;
};

class BladeMask {
 public:
  void configure(const BladeMaskConfig& c) { c_ = c; }
  // Cleans img in place (w x h, given stride). Returns the share of the
  // image masked, 0..1.
  float apply(uint8_t* img, int w, int h, int stride) { return apply(img, stride, img, stride, w, h); }
  // Same, reading the camera buffer and writing the cleaned image to dst in
  // one pass (no separate copy). src may equal dst.
  float apply(const uint8_t* src, int srcStride, uint8_t* dst, int dstStride, int w, int h);
  void reset() { bg_.clear(); }

 private:
  BladeMaskConfig c_;
  std::vector<uint8_t> bg_, mask_, rowHit_, zeroRow_;
  int w_ = 0, h_ = 0;
};

}  // namespace vio
