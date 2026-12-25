#include "config.h"

#include <cstdlib>
#include <fstream>
#include <sstream>

namespace vio {

namespace {
std::string trim(const std::string& s) {
  const auto a = s.find_first_not_of(" \t\r");
  if (a == std::string::npos) return "";
  const auto b = s.find_last_not_of(" \t\r");
  return s.substr(a, b - a + 1);
}
bool asBool(const std::string& v) { return v == "1" || v == "true" || v == "yes" || v == "on"; }
}  // namespace

bool Config::load(const std::string& path, std::string* err) {
  std::ifstream f(path);
  if (!f) {
    if (err) *err = "cannot open " + path;
    return false;
  }
  std::string line;
  int n = 0;
  while (std::getline(f, line)) {
    ++n;
    const auto hash = line.find('#');
    if (hash != std::string::npos) line = line.substr(0, hash);
    line = trim(line);
    if (line.empty()) continue;
    const auto eq = line.find('=');
    if (eq == std::string::npos) {
      if (err) *err = path + ":" + std::to_string(n) + ": expected key = value";
      return false;
    }
    const std::string k = trim(line.substr(0, eq)), v = trim(line.substr(eq + 1));
    const int i = std::atoi(v.c_str());
    const float x = static_cast<float>(std::atof(v.c_str()));
    if (k == "uart") uart = v;
    else if (k == "baud") baud = i;
    else if (k == "width") width = i;
    else if (k == "height") height = i;
    else if (k == "fps") fps = i;
    else if (k == "sensor_width") sensorWidth = i;
    else if (k == "sensor_height") sensorHeight = i;
    else if (k == "readout_ms") readoutMs = x;
    else if (k == "lens_position") lensPosition = x;
    else if (k == "hdr") hdr = asBool(v);
    else if (k == "video") video = asBool(v);
    else if (k == "video_width") videoWidth = i;
    else if (k == "video_height") videoHeight = i;
    else if (k == "video_kbps") videoKbps = i;
    else if (k == "live") live = asBool(v);
    else if (k == "live_codec") liveCodec = v;
    else if (k == "live_transport") liveTransport = v;
    else if (k == "live_host") liveHost = v;
    else if (k == "live_port") livePort = i;
    else if (k == "live_fps") liveFps = i;
    else if (k == "live_jpeg_quality") liveJpegQuality = i;
    else if (k == "live_key_s") liveKeyS = x;
    else if (k == "record") record = asBool(v);
    else if (k == "record_frames") recordFrames = asBool(v);
    else if (k == "record_dir") recordDir = v;
    else if (k == "calib") calib = v;
    else if (k == "calib_backup") calibBackup = v;
    else if (k == "basalt_config") basaltConfig = v;
    else if (k == "basalt_set") basaltSet = v;
    else if (k == "calib_dir") calibDir = v;
    else if (k == "light_grid") lightGrid = i;
    else if (k == "medium_grid") mediumGrid = i;
    else if (k == "threads") threads = i;
    else if (k == "standby_max_mhz") standbyMaxMhz = i;
    else if (k == "run_max_mhz") runMaxMhz = i;
    else if (k == "wifi_off_in_flight") wifiOffInFlight = asBool(v);
    else if (k == "poweroff_cmd") poweroffCmd = v;
    else if (k == "thermal_step_c") thermalStepC = i;
    else if (k == "thermal_resume_c") thermalResumeC = i;
    else if (k == "thermal_fps") thermalFps = i;
    else if (k == "pin_threads") pinThreads = asBool(v);
    else if (k == "vio_skip_frames") vioSkipFrames = i;
    else if (k == "runway") runway = asBool(v);
    else if (k == "runway_hz_far") runwayHzFar = x;
    else if (k == "runway_hz_mid") runwayHzMid = x;
    else if (k == "runway_hz_near") runwayHzNear = x;
    else if (k == "nose_down_deg" || k == "runway_max_down_deg") noseDownDeg = x;
    else if (k == "tail_edge_m") tailEdgeM = x;
    else if (k == "cam_height_m") camHeightM = x;
    else if (k == "blade_mask") blade.enabled = asBool(v);
    else if (k == "blade_dark_level") blade.darkLevel = i;
    else if (k == "blade_darker_by") blade.darkerBy = i;
    else if (k == "blade_row_top") blade.rowTop = i;
    else if (k == "blade_row_bottom") blade.rowBottom = i;
    else if (k == "ae_target") exposure.targetMean = x;
    else if (k == "ae_meter_from_row") exposure.meterFromRow = x;
    else if (k == "ae_max_exposure_us") exposure.maxExposureUs = i;
    else if (k == "ae_max_gain") exposure.maxGain = x;
    else {
      if (err) *err = path + ":" + std::to_string(n) + ": unknown key '" + k + "'";
      return false;
    }
  }
  if (liveCodec != "h264" && liveCodec != "mjpeg") {
    if (err) *err = path + ": live_codec must be h264 or mjpeg";
    return false;
  }
  if (liveTransport != "udp" && liveTransport != "tcp") {
    if (err) *err = path + ": live_transport must be udp or tcp";
    return false;
  }
  return true;
}

}  // namespace vio
