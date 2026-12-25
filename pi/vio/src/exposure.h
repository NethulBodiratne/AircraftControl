// exposure.h - Short-exposure auto-exposure for VIO.
//
// The camera's own AE meters the whole frame, so a bright sky darkens the
// ground where the features are. This controller meters the lower part of
// the VIO image and keeps the exposure short (motion blur), raising the
// analogue gain instead once the exposure reaches its cap. It runs once
// per frame on the 376 x 240 greyscale image the VIO already gets.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace vio {

struct ExposureConfig {
  float targetMean = 105.0f;   // 0..255, mean of the metered area
  float meterFromRow = 0.45f;  // meter from this share of the height down
  int maxExposureUs = 2000;    // motion blur limit
  int minExposureUs = 50;
  float maxGain = 8.0f;
  float speed = 0.35f;         // share of the error corrected per frame
};

class ExposureControl {
 public:
  void configure(const ExposureConfig& c) { c_ = c; }
  // Returns true when the exposure or gain changed.
  bool update(const uint8_t* img, int w, int h, int stride) {
    const int y0 = static_cast<int>(h * c_.meterFromRow);
    long sum = 0, n = 0;
    for (int y = y0; y < h; y += 2)
      for (int x = 0; x < w; x += 2) { sum += img[y * stride + x]; ++n; }
    if (!n) return false;
    const float mean = static_cast<float>(sum) / n;
    mean_ = mean;
    // Total exposure (us x gain) in the log domain.
    float total = exposureUs_ * gain_;
    const float ratio = c_.targetMean / std::max(mean, 2.0f);
    total *= std::pow(ratio, c_.speed);
    const float maxTotal = c_.maxExposureUs * c_.maxGain;
    total = std::min(std::max(total, static_cast<float>(c_.minExposureUs)), maxTotal);
    int e = static_cast<int>(std::min(total, static_cast<float>(c_.maxExposureUs)));
    float g = total / e;
    g = std::min(std::max(g, 1.0f), c_.maxGain);
    const bool changed = std::abs(e - exposureUs_) > 10 || std::fabs(g - gain_) > 0.05f;
    exposureUs_ = e;
    gain_ = g;
    return changed;
  }
  int exposureUs() const { return exposureUs_; }
  float gain() const { return gain_; }
  float lastMean() const { return mean_; }

 private:
  ExposureConfig c_;
  int exposureUs_ = 1000;
  float gain_ = 1.0f;
  float mean_ = 0.0f;
};

}  // namespace vio
