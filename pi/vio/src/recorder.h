// recorder.h - Saves each flight for replay on a PC (and on the Pi).
//
// Layout (one folder per arming, EuRoC style, readable by Basalt's
// "euroc" dataset reader):
//   <dir>/YYYYmmdd-HHMMSS/mav0/imu0/data.csv     t_ns, gyro xyz, accel xyz
//   <dir>/.../mav0/imu1/data.csv                 the same from the backup IMU, when it was used
//   <dir>/.../mav0/cam0/data.csv                 t_ns, file name
//   <dir>/.../mav0/cam0/data/<t_ns>.pgm          376 x 240 greyscale, as fed to VIO
//   <dir>/.../vio.csv                            what was sent to the flight computer
//   <dir>/.../state.csv                          what the flight computer sent
//   <dir>/.../camera.txt                         the camera settings the calibration depends on
//   <dir>/.../video.h264                         flight video (if on)
// Writing happens on a background thread so the SD card never stalls VIO.
// Frames are raw PGM: no compression work on the CPU.
#pragma once
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace vio {

class Recorder {
 public:
  ~Recorder() { stop(); }
  bool start(const std::string& baseDir, bool frames, std::string* err);
  void stop();
  bool active() const { return running_; }
  const std::string& dir() const { return dir_; }

  void imu(int64_t tNs, int id, const float g[3], const float a[3]);  // id 0 main IMU, 1 backup
  void frame(int64_t tNs, const uint8_t* img, int w, int h, int stride);
  void line(const char* file, const std::string& text);  // vio.csv, state.csv
  void video(const uint8_t* data, size_t n);
  size_t backlog() const;
  uint32_t framesDropped() const { return framesDropped_; }

 private:
  void post(std::function<void()> job, size_t bytes);
  void worker();
  FILE* file(const std::string& name);

  std::string dir_;
  bool frames_ = true;
  bool running_ = false;
  std::thread thread_;
  mutable std::mutex m_;
  std::condition_variable cv_;
  std::deque<std::function<void()>> q_;
  size_t queued_ = 0;
  bool quit_ = false;
  std::vector<std::pair<std::string, FILE*>> files_;
  std::string imuBatch_[2];  // IMU lines go to the writer in ~4 KB batches, not one by one
  // Frames: a fixed ring of image slots, filled by frame() and emptied by the
  // writer; no allocation per frame. A full ring (slow card) drops frames.
  struct FrameJob { int slot; int64_t tNs; int w, h; };
  static const int kSlots = 8;
  std::vector<uint8_t> slotMem_[kSlots];
  bool slotBusy_[kSlots] = {};
  std::deque<FrameJob> fq_;
  void writeFrame(const FrameJob& j);
  void flushImu(int id);
  bool imuSeen_[2] = {false, false};
  uint32_t framesDropped_ = 0;
};

}  // namespace vio
