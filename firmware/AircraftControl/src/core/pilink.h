// pilink.h - Binary link between the flight computer (Nano ESP32) and the
// Pi Zero 2 W that runs visual-inertial odometry (VIO).
//
// Plain C++11, no Arduino and no STL: the same file is compiled into the
// firmware, the PC simulator, the unit tests and the Pi program
// (pi/vio/), so both ends always agree on the format.
//
// Frame:  0xA5 0x5A  type  len  payload[len]  crc16-lo  crc16-hi
//   crc16 = CRC-16/CCITT-FALSE over type, len and the payload.
//   Multi-byte fields are little-endian. Floats are IEEE-754 binary32.
//
// Clocks: every time stamp on the link is the NANO's microsecond clock
// (micros(), wraps every 71 minutes). The Nano stamps each IMU sample; the
// Pi learns the offset to its own clock from the IMU frames' arrival times
// (lowest one-way delay over a sliding window, see pi/vio/src/clock_sync.h)
// and converts its camera time stamps back to Nano time before it sends a
// VIO result. The Nano never has to know the Pi's clock.
//
// Low power: the Nano streams IMU samples only while the Pi is asked to run
// VIO (STATE.vio_req = 2). The Pi keeps its camera off otherwise.
#ifndef FC_PILINK_H
#define FC_PILINK_H

#include <stddef.h>
#include <stdint.h>

namespace pilink {

const uint8_t kSync0 = 0xA5;
const uint8_t kSync1 = 0x5A;
const size_t kMaxPayload = 64;
const size_t kMaxFrame = kMaxPayload + 6;

enum MsgType : uint8_t {
  MSG_IMU = 0x01,     // Nano -> Pi, 200 Hz while VIO runs
  MSG_STATE = 0x02,   // Nano -> Pi, 5 Hz
  MSG_VIO = 0x10,     // Pi -> Nano, at the VIO rate (about 20 Hz)
  MSG_FIX = 0x11,     // Pi -> Nano, a position fix from place recognition
  MSG_HEALTH = 0x12,  // Pi -> Nano, 1 Hz
  MSG_RUNWAY = 0x13,  // Pi -> Nano, 1 Hz once it has learned the runway
};

// IMU sample, body FRD axes as used by the flight core (bias NOT removed:
// the VIO estimates its own bias). Packed as int16 to keep the UART busy
// for as little time as possible:
//   gyro  1/4000 rad/s per count  (+-8.19 rad/s = +-469 deg/s)
//   accel 1/500  m/s^2 per count  (+-65.5 m/s^2 = +-6.7 g)
// Out-of-range values saturate and set the matching flag bit.
struct ImuSample {
  uint32_t t_us;      // Nano time when the sample was read
  float gyro[3];      // rad/s
  float accel[3];     // m/s^2 (specific force)
  uint8_t imu_id;     // 0 = main IMU, 1 = backup (instead of the main one; in VIO_CALIB both)
  uint8_t flags;      // bit0 gyro saturated, bit1 accel saturated (decode only)
};
const float kGyroLsb = 1.0f / 4000.0f;
const float kAccelLsb = 1.0f / 500.0f;

// What the flight computer tells the Pi.
enum VioRequest : uint8_t {
  VIO_OFF = 0,      // camera off, nothing running: Pi at idle power
  VIO_STANDBY = 1,  // program ready, camera off (mission selected, not armed)
  VIO_RUN = 2,      // camera on, VIO running, IMU streaming, recording on
  VIO_SHUTDOWN = 3, // power goes off shortly: stop, unmount, halt (only while disarmed)
  VIO_CALIB = 4,    // record pictures and both IMUs for the camera calibration (only while disarmed)
};
struct State {
  uint32_t t_us;
  uint8_t phase;          // FcPhase
  uint8_t vio_req;        // VioRequest
  uint8_t armed;
  uint8_t airborne;
  uint8_t reset_seq;      // incremented to make the Pi restart VIO
  uint8_t quality;        // 0 = light settings, 1 = medium (more features)
  float heading_ref_rad;  // runway heading (NED, gyro/compass): at arming, again as the roll starts
  float altitude_m;       // fused altitude above take-off, up +
  float agl_m;            // height above ground (rangefinder when valid), < 0 unknown
  float throttle;         // 0..1, lets the Pi expect prop blades in view
  float yaw_rad;          // heading now, same reference as heading_ref_rad
  // How the plane moves, for starting VIO again in the air (it cannot find its
  // speed and scale by itself in straight flight). Packed as int16.
  float roll_rad, pitch_rad;
  float vel[3];           // m/s north, east, down (same reference as yaw_rad)
  float vel_sd;           // m/s, 1-sigma; 0 = the velocity is not known
  float gyro_bias[3];     // rad/s, of the IMU being streamed, as it is read
  uint8_t moving;         // 0 = the flight computer is sure the plane stands still
  uint8_t imu;            // the IMU gyro_bias belongs to: 0 main, 1 backup
};

// VIO status from the Pi.
enum VioStatus : uint8_t {
  VIO_ST_OFF = 0,       // not running
  VIO_ST_INIT = 1,      // started, not yet initialised (needs motion)
  VIO_ST_OK = 2,        // tracking
  VIO_ST_DEGRADED = 3,  // tracking with few features
  VIO_ST_LOST = 4,      // tracking lost; restarting
};

// Pose and velocity in the VIO frame "V": a fixed, gravity-aligned frame
// with z DOWN (like NED) whose horizontal axes are turned by an unknown
// angle from north (the navigation filter estimates that angle). Origin =
// where VIO started (the plane on the runway). Distances carry VIO's own
// scale error, also estimated by the filter.
struct Vio {
  uint32_t t_us;     // Nano time of the camera frame this result is for
  float pos[3];      // m, V frame
  float vel[3];      // m/s, V frame
  float yaw_rad;     // body heading in the V frame (atan2(y, x) of the nose)
  float pos_sd;      // m, VIO's own 1-sigma horizontal position uncertainty
  float vel_sd;      // m/s, 1-sigma velocity uncertainty
  uint16_t features; // features tracked in this frame
  uint8_t status;    // VioStatus
  uint8_t reset_seq; // increments every time VIO restarts (new V frame)
};

// Position fix: the Pi recognised the take-off area from images it stored
// on the take-off roll and measured where the plane is relative to the
// arming point, in the RUNWAY frame "T": x along the runway heading sent in
// STATE, y to its right, z down, in VIO's metres (same scale as Vio).
// Independent of VIO restarts.
struct Fix {
  uint32_t t_us;
  float pos[3];
  float sd;          // m, 1-sigma along the runway
  float sd_y;        // m, 1-sigma across it (seen better from far out)
  uint8_t reset_seq; // VIO session that made the fix (informational)
};

// The runway as the camera saw it on the take-off roll and in the climb, in
// the frame T of Fix.
struct Runway {
  float axis_rad;    // its direction, from the runway heading of STATE
  float centre_m;    // y of its middle at x = 0
  float width_m;     // 0: it looks like its surroundings and cannot be recognised
  float length_m;    // from the edge the tail stood on; 0 = far end not seen
};

struct Health {
  uint8_t cpu_pct;      // whole Pi, 0..100
  int8_t temp_c;        // SoC temperature
  uint16_t freq_mhz;    // CPU clock now
  uint16_t lag_ms;      // camera exposure to VIO result, last second, max
  uint16_t dropped;     // frames skipped in the last second
  uint8_t blade_pct;    // share of the image masked as propeller blades
  uint8_t recording;    // 1 = dataset/video recording on
  uint8_t throttled;    // Pi firmware throttle flags (under-voltage etc.)
  uint8_t mode;         // bits 0-2: 0 light, 1 medium; HEALTH_MODE_* flags
  // How long the work took in the last second (longest), and how long it may
  // take; 0 = not done in that second.
  uint16_t look_ms;     // comparing one picture with the learned runway
  uint16_t look_due_ms; // until the next picture is wanted
  uint16_t video_ms;    // camera exposure to compressed picture
};
// The runway of this flight is learned well enough to be recognised (FIX).
const uint8_t HEALTH_MODE_RUNWAY = 0x08;
const uint8_t HEALTH_MODE_HOT = 0x10;  // Pi too hot: forced light, 15 fps
// In VIO_RUN: camera frames arriving, clocks synchronised, VIO started with
// its calibration, exposure settled. NOT "tracking": that needs motion.
const uint8_t HEALTH_MODE_READY = 0x20;
const uint8_t HEALTH_MODE_POWEROFF = 0x40;  // answer to VIO_SHUTDOWN: halting now
const uint8_t HEALTH_MODE_FAULT = 0x80;     // VIO cannot run: no camera or no calibration

// ---- encoding (returns the frame length, 0 if buf is too small) ----
size_t encodeImu(const ImuSample& m, uint8_t* buf, size_t cap);
size_t encodeState(const State& m, uint8_t* buf, size_t cap);
size_t encodeVio(const Vio& m, uint8_t* buf, size_t cap);
size_t encodeFix(const Fix& m, uint8_t* buf, size_t cap);
size_t encodeRunway(const Runway& m, uint8_t* buf, size_t cap);
size_t encodeHealth(const Health& m, uint8_t* buf, size_t cap);

// ---- decoding a payload of a frame already checked by Parser ----
bool decodeImu(const uint8_t* p, size_t n, ImuSample* m);
bool decodeState(const uint8_t* p, size_t n, State* m);
bool decodeVio(const uint8_t* p, size_t n, Vio* m);
bool decodeFix(const uint8_t* p, size_t n, Fix* m);
bool decodeRunway(const uint8_t* p, size_t n, Runway* m);
bool decodeHealth(const uint8_t* p, size_t n, Health* m);

uint16_t crc16(const uint8_t* data, size_t n, uint16_t crc = 0xFFFF);

// Byte-at-a-time frame parser. Resynchronises on the sync bytes after any
// error. feed() returns true when a complete, CRC-checked frame is ready;
// type()/payload()/length() are then valid until the next feed().
class Parser {
 public:
  Parser() { reset(); }
  void reset();
  bool feed(uint8_t b);
  uint8_t type() const { return type_; }
  const uint8_t* payload() const { return buf_; }
  size_t length() const { return len_; }
  uint32_t crcErrors() const { return crcErrors_; }
  uint32_t frames() const { return frames_; }

 private:
  enum St { S_SYNC0, S_SYNC1, S_TYPE, S_LEN, S_DATA, S_CRC0, S_CRC1 };
  St st_;
  uint8_t type_;
  size_t len_, pos_;
  uint16_t crc_;
  uint8_t crcLo_;
  uint8_t buf_[kMaxPayload];
  uint32_t crcErrors_, frames_;
};

}  // namespace pilink

#endif  // FC_PILINK_H
