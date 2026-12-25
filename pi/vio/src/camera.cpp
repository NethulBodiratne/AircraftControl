#include "camera.h"

#ifdef WITH_LIBCAMERA
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <mutex>
#include <sys/eventfd.h>
#include <sys/mman.h>
#include <unistd.h>
#include <vector>

#include <libcamera/libcamera.h>
#include <libcamera/version.h>

namespace vio {

using namespace libcamera;

struct Camera::Impl {
  Config cfg;
  std::unique_ptr<CameraManager> cm;
  std::shared_ptr<libcamera::Camera> cam;
  std::unique_ptr<CameraConfiguration> conf;
  std::unique_ptr<FrameBufferAllocator> alloc;
  Stream* vioStream = nullptr;
  Stream* videoStream = nullptr;
  std::vector<std::unique_ptr<Request>> requests;
  std::map<const FrameBuffer*, std::pair<uint8_t*, size_t>> maps;
  std::mutex m;
  std::vector<Request*> done;
  int efd = -1;
  bool running = false;
  int expUs = 1000;
  float gain = 1.0f;
  bool expDirty = true;
  int fps = 20;
  bool fpsDirty = false;
  void applyFps(ControlList& c) {
    const int64_t period = 1000000LL / std::max(1, fps);
    c.set(controls::FrameDurationLimits, Span<const int64_t, 2>({period, period}));
  }

  void onComplete(Request* r) {
    if (r->status() == Request::RequestCancelled) return;
    {
      std::lock_guard<std::mutex> l(m);
      done.push_back(r);
    }
    const uint64_t one = 1;
    if (write(efd, &one, sizeof(one)) < 0) {
    }
  }

  uint8_t* map(const FrameBuffer* fb, size_t* len) {
    auto it = maps.find(fb);
    if (it != maps.end()) {
      *len = it->second.second;
      return it->second.first;
    }
    // All planes share one dmabuf on the Pi; map from offset 0 to the end.
    size_t total = 0;
    for (const auto& p : fb->planes()) total = std::max(total, static_cast<size_t>(p.offset + p.length));
    void* a = mmap(nullptr, total, PROT_READ, MAP_SHARED, fb->planes()[0].fd.get(), 0);
    uint8_t* ptr = a == MAP_FAILED ? nullptr : static_cast<uint8_t*>(a);
    maps[fb] = {ptr, total};
    *len = total;
    return ptr;
  }
};

Camera::Camera() : d_(new Impl) {}
Camera::~Camera() { close(); }
bool Camera::running() const { return d_->running; }
int Camera::eventFd() const { return d_->efd; }

void Camera::setExposure(int us, float gain) {
  d_->expUs = us;
  d_->gain = gain;
  d_->expDirty = true;
}

void Camera::setFrameRate(int fps) {
  if (fps == d_->fps) return;
  d_->fps = fps;
  d_->fpsDirty = true;
}

bool Camera::open(const Config& cfg, std::string* err) {
  close();
  d_->cfg = cfg;
  d_->fps = cfg.fps;
  // IMX708 HDR is a sensor setting, outside libcamera; it caps the mode at
  // 2304 x 1296, 30 fps (off by default).
  // The sensor's sub-device number differs between kernels: try each.
  for (int i = 0; i < 6; ++i) {
    char cmd[128];
    std::snprintf(cmd, sizeof(cmd), "v4l2-ctl --set-ctrl wide_dynamic_range=%d -d /dev/v4l-subdev%d >/dev/null 2>&1",
                  cfg.hdr ? 1 : 0, i);
    if (std::system(cmd) == 0) break;
  }
  d_->cm.reset(new CameraManager());
  if (d_->cm->start()) {
    if (err) *err = "libcamera: camera manager did not start";
    return false;
  }
  if (d_->cm->cameras().empty()) {
    if (err) *err = "no camera found";
    return false;
  }
  d_->cam = d_->cm->cameras()[0];
  if (d_->cam->acquire()) {
    if (err) *err = "camera busy";
    return false;
  }
  std::vector<StreamRole> roles;
  if (cfg.video) roles.push_back(StreamRole::VideoRecording);
  roles.push_back(StreamRole::Viewfinder);
  d_->conf = d_->cam->generateConfiguration(roles);
  if (!d_->conf) {
    if (err) *err = "camera: no configuration for these streams";
    return false;
  }
  int vi = 0;
  if (cfg.video) {
    StreamConfiguration& v = d_->conf->at(0);
    v.pixelFormat = formats::YUV420;
    v.size = Size(cfg.videoWidth, cfg.videoHeight);
    v.bufferCount = 6;
    vi = 1;
  }
  StreamConfiguration& s = d_->conf->at(vi);
  s.pixelFormat = formats::YUV420;  // the Y plane is the greyscale image
  s.size = Size(cfg.width, cfg.height);
  s.bufferCount = 6;
#if LIBCAMERA_VERSION_MAJOR > 0 || LIBCAMERA_VERSION_MINOR >= 2
  // Left alone, libcamera takes the smallest sensor mode that is large enough:
  // 1536 x 864, which is only the middle of the picture. Say which one.
  SensorConfiguration mode;
  mode.bitDepth = 10;
  mode.outputSize = Size(cfg.sensorWidth, cfg.sensorHeight);
  d_->conf->sensorConfig = mode;
#endif
  if (d_->conf->validate() == CameraConfiguration::Invalid) {
    if (err) *err = "camera: configuration invalid (sensor mode " + std::to_string(cfg.sensorWidth) + "x" + std::to_string(cfg.sensorHeight) + "?)";
    return false;
  }
  if (d_->cam->configure(d_->conf.get())) {
    if (err) *err = "camera: configure failed";
    return false;
  }
  d_->vioStream = d_->conf->at(vi).stream();
  d_->videoStream = cfg.video ? d_->conf->at(0).stream() : nullptr;
  d_->alloc.reset(new FrameBufferAllocator(d_->cam));
  for (StreamConfiguration& c : *d_->conf) {
    if (d_->alloc->allocate(c.stream()) < 0) {
      if (err) *err = "camera: buffer allocation failed";
      return false;
    }
  }
  const size_t n = d_->alloc->buffers(d_->vioStream).size();
  for (size_t i = 0; i < n; ++i) {
    std::unique_ptr<Request> r = d_->cam->createRequest(i);
    r->addBuffer(d_->vioStream, d_->alloc->buffers(d_->vioStream)[i].get());
    if (d_->videoStream && i < d_->alloc->buffers(d_->videoStream).size())
      r->addBuffer(d_->videoStream, d_->alloc->buffers(d_->videoStream)[i].get());
    d_->requests.push_back(std::move(r));
  }
  d_->efd = eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
  d_->cam->requestCompleted.connect(d_.get(), &Impl::onComplete);
  return true;
}

bool Camera::start(std::string* err) {
  if (!d_->cam || d_->running) return d_->running;
  ControlList c(d_->cam->controls());
  d_->applyFps(c);
  d_->fpsDirty = false;
  c.set(controls::AeEnable, false);
  c.set(controls::ExposureTime, d_->expUs);
  c.set(controls::AnalogueGain, d_->gain);
  c.set(controls::AfMode, controls::AfModeManual);
  c.set(controls::LensPosition, d_->cfg.lensPosition);
  if (d_->cam->start(&c)) {
    if (err) *err = "camera: start failed";
    return false;
  }
  d_->running = true;
  d_->expDirty = false;
  for (auto& r : d_->requests) {
    r->reuse(Request::ReuseBuffers);  // also frees requests held when we stopped
    d_->cam->queueRequest(r.get());
  }
  return true;
}

void Camera::stop() {
  if (!d_->running) return;
  d_->cam->stop();
  d_->running = false;
  std::lock_guard<std::mutex> l(d_->m);
  d_->done.clear();
}

void Camera::close() {
  stop();
  for (auto& mp : d_->maps)
    if (mp.second.first) munmap(mp.second.first, mp.second.second);
  d_->maps.clear();
  d_->requests.clear();
  d_->alloc.reset();
  d_->conf.reset();
  if (d_->cam) {
    d_->cam->requestCompleted.disconnect(d_.get());
    d_->cam->release();
    d_->cam.reset();
  }
  if (d_->cm) d_->cm->stop();
  d_->cm.reset();
  if (d_->efd >= 0) ::close(d_->efd);
  d_->efd = -1;
}

void Camera::release(void* token) {
  if (!d_->running || !token) return;
  Request* r = static_cast<Request*>(token);
  r->reuse(Request::ReuseBuffers);
  if (d_->expDirty) {
    r->controls().set(controls::ExposureTime, d_->expUs);
    r->controls().set(controls::AnalogueGain, d_->gain);
    d_->expDirty = false;
  }
  if (d_->fpsDirty) {
    d_->applyFps(r->controls());
    d_->fpsDirty = false;
  }
  d_->cam->queueRequest(r);
}

void Camera::dispatch(const std::function<bool(const CameraFrame&)>& fn) {
  uint64_t v;
  if (read(d_->efd, &v, sizeof(v)) < 0) {
  }
  std::vector<Request*> got;
  {
    std::lock_guard<std::mutex> l(d_->m);
    got.swap(d_->done);
  }
  for (Request* r : got) {
    if (!d_->running) break;
    CameraFrame f;
    std::memset(&f, 0, sizeof(f));
    const ControlList& md = r->metadata();
    const auto ts = md.get(controls::SensorTimestamp);
    const auto ex = md.get(controls::ExposureTime);
    f.exposureUs = ex ? *ex : d_->expUs;
    // Sensor time stamp = start of exposure of the first row (monotonic
    // clock). VIO wants one time per image: the middle of the exposure of
    // the middle row.
    const int64_t start = ts ? *ts : 0;
    f.tNs = start + static_cast<int64_t>(f.exposureUs) * 500 +
            static_cast<int64_t>(d_->cfg.readoutMs * 0.5e6f);
    const FrameBuffer* fb = r->buffers().at(d_->vioStream);
    size_t len = 0;
    f.grey = d_->map(fb, &len);
    const StreamConfiguration& sc = d_->vioStream->configuration();
    f.width = static_cast<int>(sc.size.width);
    f.height = static_cast<int>(sc.size.height);
    f.stride = static_cast<int>(sc.stride);
    if (d_->videoStream) {
      const FrameBuffer* vb = r->buffers().at(d_->videoStream);
      size_t vl = 0;
      f.video = d_->map(vb, &vl);
      f.videoBytes = d_->videoStream->configuration().frameSize;
      f.videoStride = static_cast<int>(d_->videoStream->configuration().stride);
      f.videoFd = vb->planes()[0].fd.get();
      f.videoBufLen = vl;
    } else {
      f.videoFd = -1;
    }
    f.token = r;
    const bool held = f.grey && ts && fn(f);
    if (!held) release(r);  // back to the camera, with the latest exposure
  }
}

}  // namespace vio

#else  // no libcamera: a stub so the rest builds and tests on a PC

namespace vio {
struct Camera::Impl {};
Camera::Camera() {}
Camera::~Camera() {}
bool Camera::open(const Config&, std::string* err) {
  if (err) *err = "built without libcamera";
  return false;
}
void Camera::close() {}
bool Camera::start(std::string*) { return false; }
void Camera::stop() {}
bool Camera::running() const { return false; }
int Camera::eventFd() const { return -1; }
void Camera::dispatch(const std::function<bool(const CameraFrame&)>&) {}
void Camera::release(void*) {}
void Camera::setExposure(int, float) {}
void Camera::setFrameRate(int) {}
}  // namespace vio
#endif
