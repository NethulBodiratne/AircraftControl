// config.h - Settings for the VIO program (config/vio.conf, key = value).
#pragma once
#include <string>

#include "blade_mask.h"
#include "exposure.h"

namespace vio {

struct Config {
  // Link to the flight computer
  std::string uart = "/dev/serial0";
  int baud = 460800;
  // Camera
  int width = 376, height = 240;     // VIO image (ISP-scaled, greyscale)
  int fps = 20;
  // The whole field of the wide lens (102 degrees across). The 1536 x 864 mode
  // reads faster but only the middle two thirds of the sensor.
  int sensorWidth = 2304, sensorHeight = 1296;
  float readoutMs = 17.0f;           // row 0 to last row, for the frame time
  float lensPosition = 0.0f;         // dioptres: 0 = infinity (focus locked)
  bool hdr = false;
  // Flight video (H.264, hardware encoder). Costs about 0.2 W.
  bool video = true;
  int videoWidth = 1280, videoHeight = 720, videoKbps = 4000;
  // Live video to the ground station (src/live.h). Off by default: it
  // costs Wi-Fi airtime and power. live_codec h264 shares the recording's
  // encoder (same size and bitrate); mjpeg adds the hardware JPEG encoder.
  bool live = false;
  std::string liveCodec = "h264";      // h264 | mjpeg
  std::string liveTransport = "udp";   // udp | tcp
  std::string liveHost = "192.168.4.2";
  int livePort = 5600;
  int liveFps = 15;                    // mjpeg: frames sent per second (every n-th camera frame)
  int liveJpegQuality = 50;
  float liveKeyS = 1.0f;               // h264: key frame interval, s (a lost frame breaks the picture until the next)
  // Recording for replay (EuRoC layout: grey frames + IMU + VIO output).
  bool record = true;
  bool recordFrames = true;
  std::string recordDir = "/home/pi/flights";
  // VIO (Basalt)
  std::string calib = "/home/pi/aircraft-vio/calib.json";
  // The backup IMU's own calibration (same camera, other sensor). Without the
  // file it is taken as mounted exactly like the main one.
  std::string calibBackup = "/home/pi/aircraft-vio/calib-backup.json";
  std::string calibDir = "/home/pi/calibration";  // recordings for the calibration (console: pi calib)
  std::string basaltSet;             // single Basalt settings, "kfs=7,iterations=5" (backend_basalt.cpp)
  bool vioDouble = false;            // double-precision estimator (only in builds with BASALT_DOUBLE)
  bool realtime = true;              // false: never drop a picture (replay)
  std::string basaltConfig;          // optional Basalt JSON, overrides the built-in settings
  int lightGrid = 40;                // optical-flow grid: ~50 features at 376x240
  int mediumGrid = 28;               // ~100 features
  int threads = 2;                   // the other two cores for capture and the link
  // Power
  int standbyMaxMhz = 600;           // camera off: lowest clock
  int runMaxMhz = 1000;              // VIO running (lower it if Basalt keeps up)
  bool wifiOffInFlight = false;      // switch the Pi's Wi-Fi off while VIO runs
  // Run when the flight computer is about to cut the power (ground idle).
  // Empty = do not halt (bench, Pi on its own supply).
  std::string poweroffCmd = "systemctl poweroff";
  // Heat: at thermal_step_c VIO drops to light and the camera to
  // thermal_fps, before the Pi's firmware halves the clock at 80 C; back
  // above thermal_resume_c.
  int thermalStepC = 75;
  int thermalResumeC = 70;
  int thermalFps = 15;
  // Threads: main loop + recorder on core 0 (with the UART and camera
  // interrupts), Basalt tracking on core 1, estimator and its workers on 2-3.
  bool pinThreads = true;
  // Basalt: estimate on every n-th tracked frame (1 = every frame). Test
  // 2 on replayed flights before flying it: tracking in hard turns.
  int vioSkipFrames = 1;
  // Runway recognition (runway_task.h): pictures a second compared on the way
  // in, more than 60 m from the edge / 60 to 20 m / closer.
  bool runway = true;
  float runwayHzFar = 2.0f, runwayHzMid = 4.0f, runwayHzNear = 8.0f;
  float noseDownDeg = 26.0f;    // further below the nose the fuselage is in the way
  float tailEdgeM = 0.65f;           // main wheels to the runway's edge at the start (flight computer: tail_edge_m)
  float camHeightM = 0.25f;          // camera above the ground, standing
  // Blade mask and exposure
  BladeMaskConfig blade;
  ExposureConfig exposure;

  bool load(const std::string& path, std::string* err);
};

}  // namespace vio
