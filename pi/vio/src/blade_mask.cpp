#include "blade_mask.h"

#include <algorithm>
#include <cstring>

namespace vio {

namespace {
inline void copyRow(const uint8_t* s, uint8_t* d, int w) {
  if (s != d) std::memcpy(d, s, w);
}
}  // namespace

float BladeMask::apply(const uint8_t* src, int ss, uint8_t* dst, int ds, int w, int h) {
  if (w <= 0 || h <= 0) return 0.0f;
  if (!c_.enabled) {
    for (int y = 0; y < h; ++y) copyRow(src + y * ss, dst + y * ds, w);
    return 0.0f;
  }
  const size_t row = static_cast<size_t>(w);
  if (w != w_ || h != h_ || bg_.empty()) {
    w_ = w;
    h_ = h;
    bg_.resize(row * h);
    mask_.assign(row * h, 0);
    rowHit_.assign(h, 0);
    zeroRow_.assign(row, 0);
    for (int y = 0; y < h; ++y) {
      copyRow(src + y * ss, dst + y * ds, w);
      std::memcpy(&bg_[row * y], src + y * ss, w);
    }
    return 0.0f;
  }
  const int r0 = std::max(0, c_.rowTop), r1 = std::min(h, c_.rowBottom);
  // 1. Candidate blade pixels, and which rows have any. Most rows have none:
  //    those are a plain copy below.
  std::fill(rowHit_.begin(), rowHit_.end(), 0);
  const int dark = c_.darkLevel, by = c_.darkerBy;
  for (int y = r0; y < r1; ++y) {
    const uint8_t* p = src + y * ss;
    const uint8_t* b = &bg_[row * y];
    uint8_t* m = &mask_[row * y];
    int any = 0;
    for (int x = 0; x < w; ++x) {
      const int hit = (p[x] < dark) & (b[x] - p[x] > by);
      m[x] = static_cast<uint8_t>(hit);
      any |= hit;
    }
    rowHit_[y] = static_cast<uint8_t>(any);
  }
  // 2. Grow by one pixel (the blade's soft edge), fill from the background,
  //    and let the background follow everything else.
  long masked = 0;
  for (int y = 0; y < h; ++y) {
    const uint8_t* p = src + y * ss;
    uint8_t* d = dst + y * ds;
    uint8_t* b = &bg_[row * y];
    const bool near = rowHit_[y] || (y > 0 && rowHit_[y - 1]) || (y + 1 < h && rowHit_[y + 1]);
    if (!near) {
      copyRow(p, d, w);
      std::memcpy(b, p, w);
      continue;
    }
    // Rows outside [r0, r1) were never written in step 1: treat as clear.
    const uint8_t* zero = zeroRow_.data();
    const uint8_t* mc = (y >= r0 && y < r1) ? &mask_[row * y] : zero;
    const uint8_t* mu = (y - 1 >= r0 && y - 1 < r1) ? &mask_[row * (y - 1)] : zero;
    const uint8_t* md = (y + 1 >= r0 && y + 1 < r1) ? &mask_[row * (y + 1)] : zero;
    for (int x = 0; x < w; ++x) {
      const int xl = x > 0 ? x - 1 : x, xr = x + 1 < w ? x + 1 : x;
      // One test per pixel (bitwise OR, no short-circuit branches): blades
      // lie in runs, so it predicts well. A fully branch-free select was
      // measured too: 74 % fewer branches but 14 % more instructions, a
      // net loss on the in-order Cortex-A53.
      const int blade = mc[x] | mc[xl] | mc[xr] | mu[x] | md[x];
      const uint8_t v = p[x];
      if (blade) {
        // A blade sits on a given pixel only now and then, so the background
        // creeps towards a pixel that stays dark: a dark tree line or a
        // shadow becomes background in about a second instead of staying
        // masked for the rest of the flight.
        const uint8_t keep = b[x];
        b[x] = static_cast<uint8_t>(b[x] + ((v - b[x]) >> 3));
        d[x] = keep;
        ++masked;
      } else {
        b[x] = v;
        d[x] = v;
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
