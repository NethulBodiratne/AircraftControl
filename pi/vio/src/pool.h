// pool.h - Reuses shared objects once every other user has let go of them
// (use count back to 1). Basalt's input images and IMU samples come from
// here: no 180 KB allocation per frame, none per IMU sample.
#pragma once
#include <cstddef>
#include <memory>
#include <vector>

namespace vio {

template <typename T>
class Pool {
 public:
  // An object nobody else holds, or a new one from make(). Up to maxSize
  // objects are kept for reuse; past that, new ones are one-offs.
  template <typename Make>
  std::shared_ptr<T> get(Make make, size_t maxSize) {
    for (size_t k = 0; k < items_.size(); ++k) {
      next_ = (next_ + 1) % items_.size();
      if (items_[next_].use_count() == 1) return items_[next_];
    }
    std::shared_ptr<T> p(make());
    if (items_.size() < maxSize) items_.push_back(p);
    return p;
  }
  void clear() {
    items_.clear();
    next_ = 0;
  }
  size_t size() const { return items_.size(); }

 private:
  std::vector<std::shared_ptr<T>> items_;
  size_t next_ = 0;
};

}  // namespace vio
