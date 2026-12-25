// Built without Basalt: the program still runs the camera, the link and the
// recorder (phases 1-2 of the plan) and reports VIO as not initialised.
#include "vio_backend.h"

#ifndef WITH_BASALT
namespace vio {
namespace {
class NullBackend : public VioBackend {
 public:
  const char* name() const override { return "none (recording only)"; }
  bool start(int, int, std::string*) override { run_ = true; return true; }
  void begin(const VioStart&) override { begun_ = true; }
  bool begun() const override { return begun_; }
  void stop() override { run_ = begun_ = false; }
  bool running() const override { return run_; }
  void imu(int64_t, const float*, const float*) override {}
  void frame(int64_t, const uint8_t*, int, int, int) override {}
  bool poll(VioResult*) override { return false; }
  int lastFeatures() const override { return 0; }

 private:
  bool run_ = false, begun_ = false;
};
}  // namespace

std::unique_ptr<VioBackend> makeBackend(const Config&) { return std::unique_ptr<VioBackend>(new NullBackend()); }
}  // namespace vio
#endif
