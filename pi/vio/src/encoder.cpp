#include "encoder.h"

#ifdef __linux__
#include <algorithm>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include "system.h"

namespace vio {

namespace {
int xioctl(int fd, unsigned long req, void* arg) {
  int r;
  do r = ioctl(fd, req, arg);
  while (r < 0 && errno == EINTR);
  return r;
}
}  // namespace

bool H264Encoder::open(int w, int h, int stride, size_t frameBytes, int fps, int kbps, bool dmabuf,
                       std::string* err, VideoCodec codec, int jpegQuality, int keyIntervalFrames) {
  close();
  dmabuf_ = dmabuf;
  codec_ = codec;
  const bool jpeg = codec == VideoCodec::JPEG;
  const char* dev = jpeg ? "/dev/video31" : "/dev/video11";
  fd_ = ::open(dev, O_RDWR | O_NONBLOCK | O_CLOEXEC);
  if (fd_ < 0) {
    if (err) *err = std::string(dev) + ": " + std::strerror(errno);
    return false;
  }
  frameBytes_ = frameBytes;
  v4l2_control c;
  if (jpeg) {
    c.id = V4L2_CID_JPEG_COMPRESSION_QUALITY;
    c.value = jpegQuality;
    xioctl(fd_, VIDIOC_S_CTRL, &c);
  } else {
    c.id = V4L2_CID_MPEG_VIDEO_BITRATE;
    c.value = kbps * 1000;
    xioctl(fd_, VIDIOC_S_CTRL, &c);
    // A key frame every 2 s by default; live video wants them more often,
    // because after a lost frame the picture stays broken until the next one.
    c.id = V4L2_CID_MPEG_VIDEO_H264_I_PERIOD;
    c.value = keyIntervalFrames > 0 ? keyIntervalFrames : fps * 2;
    xioctl(fd_, VIDIOC_S_CTRL, &c);
    c.id = V4L2_CID_MPEG_VIDEO_REPEAT_SEQ_HEADER;
    c.value = 1;  // every key frame playable on its own (a crash cuts the file; live joins mid-stream)
    xioctl(fd_, VIDIOC_S_CTRL, &c);
  }

  v4l2_format f;
  std::memset(&f, 0, sizeof(f));
  f.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
  f.fmt.pix_mp.width = w;
  f.fmt.pix_mp.height = h;
  f.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_YUV420;
  f.fmt.pix_mp.field = V4L2_FIELD_ANY;
  f.fmt.pix_mp.colorspace = V4L2_COLORSPACE_REC709;
  f.fmt.pix_mp.num_planes = 1;
  f.fmt.pix_mp.plane_fmt[0].bytesperline = stride;
  f.fmt.pix_mp.plane_fmt[0].sizeimage = static_cast<uint32_t>(frameBytes);
  if (xioctl(fd_, VIDIOC_S_FMT, &f) < 0) {
    if (err) *err = "encoder: input format refused";
    close();
    return false;
  }
  std::memset(&f, 0, sizeof(f));
  f.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
  f.fmt.pix_mp.width = w;
  f.fmt.pix_mp.height = h;
  f.fmt.pix_mp.pixelformat = jpeg ? V4L2_PIX_FMT_JPEG : V4L2_PIX_FMT_H264;
  f.fmt.pix_mp.field = V4L2_FIELD_ANY;
  f.fmt.pix_mp.num_planes = 1;
  f.fmt.pix_mp.plane_fmt[0].sizeimage = jpeg ? static_cast<uint32_t>(std::max<size_t>(frameBytes, 512 << 10)) : 512 << 10;
  if (xioctl(fd_, VIDIOC_S_FMT, &f) < 0) {
    if (err) *err = jpeg ? "encoder: JPEG format refused" : "encoder: H.264 format refused";
    close();
    return false;
  }
  v4l2_streamparm parm;
  std::memset(&parm, 0, sizeof(parm));
  parm.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
  parm.parm.output.timeperframe.numerator = 1;
  parm.parm.output.timeperframe.denominator = fps;
  xioctl(fd_, VIDIOC_S_PARM, &parm);

  auto setup = [&](v4l2_buf_type type, int count, std::vector<Buf>& bufs, bool queue) {
    v4l2_requestbuffers rb;
    std::memset(&rb, 0, sizeof(rb));
    rb.count = count;
    rb.type = type;
    const bool imported = dmabuf_ && type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
    rb.memory = imported ? V4L2_MEMORY_DMABUF : V4L2_MEMORY_MMAP;
    if (xioctl(fd_, VIDIOC_REQBUFS, &rb) < 0) return false;
    if (imported) {
      for (unsigned i = 0; i < rb.count; ++i) bufs.push_back({nullptr, 0, true, nullptr});
      return true;
    }
    for (unsigned i = 0; i < rb.count; ++i) {
      v4l2_plane pl[VIDEO_MAX_PLANES];
      v4l2_buffer b;
      std::memset(&b, 0, sizeof(b));
      std::memset(pl, 0, sizeof(pl));
      b.type = type;
      b.memory = V4L2_MEMORY_MMAP;
      b.index = i;
      b.length = 1;
      b.m.planes = pl;
      if (xioctl(fd_, VIDIOC_QUERYBUF, &b) < 0) return false;
      void* p = mmap(nullptr, pl[0].length, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, pl[0].m.mem_offset);
      if (p == MAP_FAILED) return false;
      bufs.push_back({p, pl[0].length, true, nullptr});
      if (queue) {
        if (xioctl(fd_, VIDIOC_QBUF, &b) < 0) return false;
        bufs.back().free = false;
      }
    }
    return true;
  };
  if (!setup(V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE, 4, in_, false) ||
      !setup(V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE, 6, out_, true)) {
    if (err) *err = "encoder: buffer set-up failed";
    close();
    return false;
  }
  int t = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
  xioctl(fd_, VIDIOC_STREAMON, &t);
  t = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
  xioctl(fd_, VIDIOC_STREAMON, &t);
  return true;
}

void H264Encoder::close(const std::function<void(void*)>& release) {
  if (fd_ < 0) return;
  int t = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
  xioctl(fd_, VIDIOC_STREAMOFF, &t);  // the driver lets go of every input buffer
  for (auto& b : in_) {
    if (b.token && release) release(b.token);
    b.token = nullptr;
  }
  t = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
  xioctl(fd_, VIDIOC_STREAMOFF, &t);
  for (auto& b : in_)
    if (b.p) munmap(b.p, b.len);
  for (auto& b : out_) munmap(b.p, b.len);
  in_.clear();
  out_.clear();
  ::close(fd_);
  fd_ = -1;
}

void H264Encoder::reclaim(const std::function<void(void*)>& release) {
  if (fd_ < 0) return;
  for (;;) {
    v4l2_plane pl[VIDEO_MAX_PLANES];
    std::memset(pl, 0, sizeof(pl));
    v4l2_buffer b;
    std::memset(&b, 0, sizeof(b));
    b.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
    b.memory = dmabuf_ ? V4L2_MEMORY_DMABUF : V4L2_MEMORY_MMAP;
    b.length = 1;
    b.m.planes = pl;
    if (xioctl(fd_, VIDIOC_DQBUF, &b) < 0) break;
    Buf& u = in_[b.index];
    u.free = true;
    if (u.token && release) release(u.token);
    u.token = nullptr;
  }
}

bool H264Encoder::encodeDmabuf(int dfd, size_t bytes, size_t bufLen, int64_t tNs, void* token) {
  if (fd_ < 0 || !dmabuf_) return false;
  int idx = -1;
  for (size_t i = 0; i < in_.size(); ++i)
    if (in_[i].free) { idx = static_cast<int>(i); break; }
  if (idx < 0) return false;
  v4l2_plane pl[VIDEO_MAX_PLANES];
  std::memset(pl, 0, sizeof(pl));
  v4l2_buffer b;
  std::memset(&b, 0, sizeof(b));
  b.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
  b.memory = V4L2_MEMORY_DMABUF;
  b.index = idx;
  b.length = 1;
  b.m.planes = pl;
  pl[0].m.fd = dfd;
  pl[0].bytesused = static_cast<uint32_t>(bytes);
  pl[0].length = static_cast<uint32_t>(bufLen);
  b.timestamp.tv_sec = static_cast<long>(tNs / 1000000000LL);
  b.timestamp.tv_usec = static_cast<long>((tNs / 1000) % 1000000);
  if (xioctl(fd_, VIDIOC_QBUF, &b) < 0) return false;
  in_[idx].free = false;
  in_[idx].token = token;
  return true;
}

bool H264Encoder::encode(const uint8_t* yuv, size_t n, int64_t tNs) {
  if (fd_ < 0 || dmabuf_) return false;
  reclaim(nullptr);  // take back input buffers the encoder has finished with
  int idx = -1;
  for (size_t i = 0; i < in_.size(); ++i)
    if (in_[i].free) { idx = static_cast<int>(i); break; }
  if (idx < 0) return false;
  const size_t len = std::min(n, in_[idx].len);
  std::memcpy(in_[idx].p, yuv, len);
  v4l2_plane pl[VIDEO_MAX_PLANES];
  std::memset(pl, 0, sizeof(pl));
  v4l2_buffer b;
  std::memset(&b, 0, sizeof(b));
  b.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
  b.memory = V4L2_MEMORY_MMAP;
  b.index = idx;
  b.length = 1;
  b.m.planes = pl;
  pl[0].bytesused = static_cast<uint32_t>(len);
  pl[0].length = static_cast<uint32_t>(in_[idx].len);
  b.timestamp.tv_sec = static_cast<long>(tNs / 1000000000LL);
  b.timestamp.tv_usec = static_cast<long>((tNs / 1000) % 1000000);
  if (xioctl(fd_, VIDIOC_QBUF, &b) < 0) return false;
  in_[idx].free = false;
  return true;
}

void H264Encoder::drain(const std::function<void(const uint8_t*, size_t)>& sink) {
  if (fd_ < 0) return;
  for (;;) {
    v4l2_plane pl[VIDEO_MAX_PLANES];
    std::memset(pl, 0, sizeof(pl));
    v4l2_buffer b;
    std::memset(&b, 0, sizeof(b));
    b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    b.memory = V4L2_MEMORY_MMAP;
    b.length = 1;
    b.m.planes = pl;
    if (xioctl(fd_, VIDIOC_DQBUF, &b) < 0) return;
    // The driver hands each picture's time through.
    const int64_t took = monotonicNs() - (b.timestamp.tv_sec * 1000000000LL + b.timestamp.tv_usec * 1000LL);
    if (pl[0].bytesused && b.timestamp.tv_sec > 0 && took > 0) slowNs_ = std::max(slowNs_, took);
    if (pl[0].bytesused) sink(static_cast<const uint8_t*>(out_[b.index].p), pl[0].bytesused);
    pl[0].bytesused = 0;
    xioctl(fd_, VIDIOC_QBUF, &b);
  }
}

}  // namespace vio

#else
namespace vio {
bool H264Encoder::open(int, int, int, size_t, int, int, bool, std::string* err, VideoCodec, int, int) {
  if (err) *err = "no V4L2 encoder on this system";
  return false;
}
void H264Encoder::close(const std::function<void(void*)>&) {}
bool H264Encoder::encode(const uint8_t*, size_t, int64_t) { return false; }
bool H264Encoder::encodeDmabuf(int, size_t, size_t, int64_t, void*) { return false; }
void H264Encoder::reclaim(const std::function<void(void*)>&) {}
void H264Encoder::drain(const std::function<void(const uint8_t*, size_t)>&) {}
}  // namespace vio
#endif
