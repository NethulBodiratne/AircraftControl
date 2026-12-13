#include "blade_mask.h"

#include <algorithm>
#include <cstring>

namespace vio {

float BladeMask::apply(uint8_t* img, int w, int h, int stride) {
  if (!c_.enabled || w <= 0 || h <= 0) return 0.0f;
  if (w != w_ || h != h_ || bg_.empty()) {
    w_ = w;
    h_ = h;
    bg_.assign(static_cast<size_t>(w) * h, 0);
    mask_.assign(static_cast<size_t>(w) * h, 0);
    for (int y = 0; y < h; ++y) std::memcpy(&bg_[static_cast<size_t>(y) * w], img + y * stride, w);
    return 0.0f;
  }
  const int r0 = std::max(0, c_.rowTop), r1 = std::min(h, c_.rowBottom);
  std::fill(mask_.begin(), mask_.end(), 0);
  // 1. Candidate blade pixels.
  for (int y = r0; y < r1; ++y) {
    const uint8_t* p = img + y * stride;
    const uint8_t* b = &bg_[static_cast<size_t>(y) * w];
    uint8_t* m = &mask_[static_cast<size_t>(y) * w];
    for (int x = 0; x < w; ++x)
      if (p[x] < c_.darkLevel && b[x] - p[x] > c_.darkerBy) m[x] = 1;
  }
  // 2. Grow by one pixel (the blade's soft edge), fill from the background,
  //    and let the background follow everything else.
  long masked = 0;
  for (int y = 0; y < h; ++y) {
    uint8_t* p = img + y * stride;
    uint8_t* b = &bg_[static_cast<size_t>(y) * w];
    const uint8_t* mc = &mask_[static_cast<size_t>(y) * w];
    const uint8_t* mu = y > 0 ? mc - w : mc;
    const uint8_t* md = y + 1 < h ? mc + w : mc;
    for (int x = 0; x < w; ++x) {
      const int xl = x > 0 ? x - 1 : x, xr = x + 1 < w ? x + 1 : x;
      const bool blade = mc[x] | mc[xl] | mc[xr] | mu[x] | md[x];
      if (blade) {
        // A blade sits on a given pixel only now and then, so the background
        // creeps towards a pixel that stays dark: a dark tree line or a
        // shadow becomes background in about a second instead of staying
        // masked for the rest of the flight.
        const uint8_t keep = b[x];
        b[x] = static_cast<uint8_t>(b[x] + ((p[x] - b[x]) >> 3));
        p[x] = keep;
        ++masked;
      } else {
        b[x] = p[x];
      }
    }
  }
  const float share = static_cast<float>(masked) / (static_cast<float>(w) * h);
  // Far more than two blades can cover: the whole scene changed (a turn into
  // the sun, an exposure jump). Start the background again from this frame.
  if (share > 0.4f) bg_.clear();
  return share;
}

}  // namespace vio
