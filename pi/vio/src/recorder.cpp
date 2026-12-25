#include "recorder.h"

#include <cerrno>
#include <cinttypes>
#include <cstring>
#include <sys/stat.h>

#include "system.h"

namespace vio {

namespace {
bool mkdirs(const std::string& path) {
  std::string cur;
  for (size_t i = 0; i <= path.size(); ++i) {
    if (i == path.size() || path[i] == '/') {
      if (!cur.empty() && mkdir(cur.c_str(), 0755) != 0 && errno != EEXIST) return false;
    }
    if (i < path.size()) cur += path[i];
  }
  return true;
}
const size_t kMaxBacklog = 64u << 20;  // drop work past 64 MB queued (slow card)
}  // namespace

bool Recorder::start(const std::string& baseDir, bool frames, std::string* err) {
  stop();
  dir_ = baseDir + "/" + timestampDir();
  frames_ = frames;
  if (!mkdirs(dir_ + "/mav0/imu0") || !mkdirs(dir_ + "/mav0/imu1") || !mkdirs(dir_ + "/mav0/cam0/data")) {
    if (err) *err = "cannot create " + dir_ + ": " + std::strerror(errno);
    return false;
  }
  quit_ = false;
  framesDropped_ = 0;
  imuSeen_[0] = imuSeen_[1] = false;
  imuBatch_[0].clear();
  imuBatch_[1].clear();
  for (bool& b : slotBusy_) b = false;
  fq_.clear();
  // The headings first, before the writer runs: pictures overtake other lines.
  auto head = [this](const char* name, const char* text) {
    if (FILE* f = file(name)) std::fputs(text, f);
  };
  head("mav0/cam0/data.csv", "#timestamp [ns],filename\n");
  head("vio.csv", "t_ns,nano_us,status,features,px,py,pz,vx,vy,vz,yaw,reset_seq\n");
  head("state.csv", "t_ns,phase,vio_req,armed,airborne,quality,altitude,agl,throttle\n");
  running_ = true;
  thread_ = std::thread(&Recorder::worker, this);
  return true;
}

void Recorder::stop() {
  if (!running_) return;
  for (int k = 0; k < 2; ++k) flushImu(k);
  {
    std::lock_guard<std::mutex> l(m_);
    quit_ = true;
  }
  cv_.notify_all();
  thread_.join();
  for (auto& f : files_) std::fclose(f.second);
  files_.clear();
  running_ = false;
}

FILE* Recorder::file(const std::string& name) {
  for (auto& f : files_)
    if (f.first == name) return f.second;
  FILE* fp = std::fopen((dir_ + "/" + name).c_str(), "ab");
  if (fp) setvbuf(fp, nullptr, _IOFBF, 1 << 16);
  files_.emplace_back(name, fp);
  return fp;
}

void Recorder::post(std::function<void()> job, size_t bytes) {
  if (!running_) return;
  {
    std::lock_guard<std::mutex> l(m_);
    if (queued_ + bytes > kMaxBacklog) return;  // card too slow: drop
    queued_ += bytes;
    q_.push_back([job, bytes, this] {
      job();
      std::lock_guard<std::mutex> l2(m_);
      queued_ -= bytes;
    });
  }
  cv_.notify_one();
}

size_t Recorder::backlog() const {
  std::lock_guard<std::mutex> l(m_);
  return queued_;
}

void Recorder::worker() {
  for (;;) {
    std::function<void()> job;
    FrameJob fj{-1, 0, 0, 0};
    {
      std::unique_lock<std::mutex> l(m_);
      cv_.wait(l, [this] { return quit_ || !q_.empty() || !fq_.empty(); });
      if (q_.empty() && fq_.empty()) return;  // quit with nothing left
      if (!fq_.empty()) {
        fj = fq_.front();
        fq_.pop_front();
      } else {
        job = std::move(q_.front());
        q_.pop_front();
      }
    }
    if (fj.slot >= 0) {
      writeFrame(fj);
      std::lock_guard<std::mutex> l(m_);
      slotBusy_[fj.slot] = false;
    } else {
      job();
    }
  }
}

void Recorder::writeFrame(const FrameJob& j) {
  char name[64];
  std::snprintf(name, sizeof(name), "%" PRId64 ".pgm", j.tNs);
  FILE* f = std::fopen((dir_ + "/mav0/cam0/data/" + name).c_str(), "wb");
  if (f) {
    std::fprintf(f, "P5\n%d %d\n255\n", j.w, j.h);
    std::fwrite(slotMem_[j.slot].data(), 1, static_cast<size_t>(j.w) * j.h, f);
    std::fclose(f);
  }
  if (FILE* d = file("mav0/cam0/data.csv")) std::fprintf(d, "%" PRId64 ",%s\n", j.tNs, name);
}

void Recorder::flushImu(int id) {
  if (imuBatch_[id].empty()) return;
  std::string s;
  s.swap(imuBatch_[id]);
  imuBatch_[id].reserve(4352);
  const size_t n = s.size();
  post([this, id, s = std::move(s)] {
    if (FILE* f = file(id ? "mav0/imu1/data.csv" : "mav0/imu0/data.csv")) std::fwrite(s.data(), 1, s.size(), f);
  }, n);
}

void Recorder::imu(int64_t tNs, int id, const float g[3], const float a[3]) {
  id = id ? 1 : 0;
  if (!imuSeen_[id]) {
    imuSeen_[id] = true;
    imuBatch_[id] = "#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],"
                    "a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n";
  }
  char buf[160];
  std::snprintf(buf, sizeof(buf), "%" PRId64 ",%.6f,%.6f,%.6f,%.5f,%.5f,%.5f\n", tNs, g[0], g[1], g[2], a[0], a[1],
                a[2]);
  imuBatch_[id] += buf;
  if (imuBatch_[id].size() >= 4096) flushImu(id);
}

void Recorder::frame(int64_t tNs, const uint8_t* img, int w, int h, int stride) {
  if (!frames_ || !running_) return;
  const size_t bytes = static_cast<size_t>(w) * h;
  int slot = -1;
  {
    std::lock_guard<std::mutex> l(m_);
    for (int i = 0; i < kSlots; ++i)
      if (!slotBusy_[i]) {
        slot = i;
        slotBusy_[i] = true;
        break;
      }
  }
  if (slot < 0) {
    ++framesDropped_;  // the card is behind by kSlots frames
    return;
  }
  // Only this thread fills a slot it has just claimed: no lock needed.
  std::vector<uint8_t>& mem = slotMem_[slot];
  if (mem.size() < bytes) mem.resize(bytes);  // once, at the first frame
  for (int y = 0; y < h; ++y) std::memcpy(&mem[static_cast<size_t>(y) * w], img + y * stride, w);
  {
    std::lock_guard<std::mutex> l(m_);
    fq_.push_back(FrameJob{slot, tNs, w, h});
  }
  cv_.notify_one();
}

void Recorder::line(const char* name, const std::string& text) {
  const std::string n(name);
  post([this, n, text] {
    if (FILE* f = file(n)) std::fputs(text.c_str(), f);
  }, text.size());
}

void Recorder::video(const uint8_t* data, size_t n) {
  std::vector<uint8_t> copy(data, data + n);
  post([this, c = std::move(copy)] {
    if (FILE* f = file("video.h264")) std::fwrite(c.data(), 1, c.size(), f);
  }, n);
}

}  // namespace vio
