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
  int sensorWidth = 1536, sensorHeight = 864;  // binned mode: short readout
  float readoutMs = 10.0f;           // row 0 to last row, for the frame time
  float lensPosition = 0.0f;         // dioptres: 0 = infinity (focus locked)
  bool hdr = false;
  // Flight video (H.264, hardware encoder). Costs about 0.2 W.
  bool video = true;
  int videoWidth = 1280, videoHeight = 720, videoKbps = 4000;
  // Recording for replay (EuRoC layout: grey frames + IMU + VIO output).
  bool record = true;
  bool recordFrames = true;
  std::string recordDir = "/home/pi/flights";
  // VIO (Basalt)
  std::string calib = "/home/pi/aircraft-vio/calib.json";
  std::string basaltConfig;          // optional Basalt JSON, overrides the built-in settings
  int lightGrid = 40;                // optical-flow grid: ~50 features at 376x240
  int mediumGrid = 28;               // ~100 features
  int threads = 2;                   // the other two cores for capture and the link
  // Power
  int standbyMaxMhz = 600;           // camera off: lowest clock
  int runMaxMhz = 1000;              // VIO running (lower it if Basalt keeps up)
  bool wifiOffInFlight = false;      // switch the Pi's Wi-Fi off while VIO runs
  // Blade mask and exposure
  BladeMaskConfig blade;
  ExposureConfig exposure;

  bool load(const std::string& path, std::string* err);
};

}  // namespace vio
