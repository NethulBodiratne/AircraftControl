// pilink.cpp - see pilink.h.
#include "pilink.h"

#include <string.h>

namespace pilink {

namespace {

class W {
 public:
  W(uint8_t* buf, size_t cap) : b_(buf), cap_(cap), n_(4), ok_(cap >= 6) {}
  void u8(uint8_t v) { put(&v, 1); }
  void i8(int8_t v) { u8(static_cast<uint8_t>(v)); }
  void u16(uint16_t v) { uint8_t t[2] = {static_cast<uint8_t>(v), static_cast<uint8_t>(v >> 8)}; put(t, 2); }
  void i16(int16_t v) { u16(static_cast<uint16_t>(v)); }
  void u32(uint32_t v) {
    uint8_t t[4] = {static_cast<uint8_t>(v), static_cast<uint8_t>(v >> 8),
                    static_cast<uint8_t>(v >> 16), static_cast<uint8_t>(v >> 24)};
    put(t, 4);
  }
  void f32(float v) { uint32_t u; memcpy(&u, &v, 4); u32(u); }
  size_t finish(uint8_t type) {
    const size_t len = n_ - 4;
    if (!ok_ || len > kMaxPayload || n_ + 2 > cap_) return 0;
    b_[0] = kSync0;
    b_[1] = kSync1;
    b_[2] = type;
    b_[3] = static_cast<uint8_t>(len);
    const uint16_t c = crc16(b_ + 2, len + 2);
    b_[n_] = static_cast<uint8_t>(c);
    b_[n_ + 1] = static_cast<uint8_t>(c >> 8);
    return n_ + 2;
  }

 private:
  void put(const uint8_t* p, size_t k) {
    if (n_ + k + 2 > cap_) { ok_ = false; return; }
    memcpy(b_ + n_, p, k);
    n_ += k;
  }
  uint8_t* b_;
  size_t cap_, n_;
  bool ok_;
};

class R {
 public:
  R(const uint8_t* p, size_t n) : p_(p), n_(n), i_(0) {}
  bool ok(size_t need) const { return i_ + need <= n_; }
  uint8_t u8() { return p_[i_++]; }
  int8_t i8() { return static_cast<int8_t>(u8()); }
  uint16_t u16() { uint16_t v = static_cast<uint16_t>(p_[i_] | (p_[i_ + 1] << 8)); i_ += 2; return v; }
  int16_t i16() { return static_cast<int16_t>(u16()); }
  uint32_t u32() {
    uint32_t v = static_cast<uint32_t>(p_[i_]) | (static_cast<uint32_t>(p_[i_ + 1]) << 8) |
                 (static_cast<uint32_t>(p_[i_ + 2]) << 16) | (static_cast<uint32_t>(p_[i_ + 3]) << 24);
    i_ += 4;
    return v;
  }
  float f32() { uint32_t u = u32(); float f; memcpy(&f, &u, 4); return f; }

 private:
  const uint8_t* p_;
  size_t n_, i_;
};

int16_t pack(float v, float lsb, bool* sat) {
  float c = v / lsb;
  if (!(c == c)) c = 0.0f;  // NaN
  if (c > 32767.0f) { *sat = true; return 32767; }
  if (c < -32767.0f) { *sat = true; return -32767; }
  return static_cast<int16_t>(c >= 0.0f ? c + 0.5f : c - 0.5f);
}

const size_t kImuLen = 4 + 12 + 1;
const size_t kStateLen = 4 + 6 + 20 + 18 + 2;
const size_t kVioLen = 4 + 12 + 12 + 4 + 4 + 4 + 2 + 1 + 1;
const size_t kFixLen = 4 + 12 + 4 + 4 + 1;
const size_t kRunwayLen = 16;
const size_t kHealthLen = 1 + 1 + 2 + 2 + 2 + 1 + 1 + 1 + 1 + 2 + 2 + 2;

}  // namespace

uint16_t crc16(const uint8_t* data, size_t n, uint16_t crc) {
  for (size_t i = 0; i < n; ++i) {
    crc ^= static_cast<uint16_t>(data[i]) << 8;
    for (int b = 0; b < 8; ++b)
      crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021) : static_cast<uint16_t>(crc << 1);
  }
  return crc;
}

size_t encodeImu(const ImuSample& m, uint8_t* buf, size_t cap) {
  W w(buf, cap);
  w.u32(m.t_us);
  bool gs = false, as = false;
  for (int i = 0; i < 3; ++i) w.i16(pack(m.gyro[i], kGyroLsb, &gs));
  for (int i = 0; i < 3; ++i) w.i16(pack(m.accel[i], kAccelLsb, &as));
  w.u8(static_cast<uint8_t>((m.imu_id & 0x0F) | (gs ? 0x10 : 0) | (as ? 0x20 : 0)));
  return w.finish(MSG_IMU);
}

bool decodeImu(const uint8_t* p, size_t n, ImuSample* m) {
  if (n != kImuLen) return false;
  R r(p, n);
  m->t_us = r.u32();
  for (int i = 0; i < 3; ++i) m->gyro[i] = r.i16() * kGyroLsb;
  for (int i = 0; i < 3; ++i) m->accel[i] = r.i16() * kAccelLsb;
  const uint8_t f = r.u8();
  m->imu_id = f & 0x0F;
  m->flags = static_cast<uint8_t>(((f & 0x10) ? 1 : 0) | ((f & 0x20) ? 2 : 0));
  return true;
}

size_t encodeState(const State& m, uint8_t* buf, size_t cap) {
  W w(buf, cap);
  w.u32(m.t_us);
  w.u8(m.phase);
  w.u8(m.vio_req);
  w.u8(m.armed);
  w.u8(m.airborne);
  w.u8(m.reset_seq);
  w.u8(m.quality);
  w.f32(m.heading_ref_rad);
  w.f32(m.altitude_m);
  w.f32(m.agl_m);
  w.f32(m.throttle);
  w.f32(m.yaw_rad);
  bool sat = false;
  w.i16(pack(m.roll_rad, 1e-4f, &sat));
  w.i16(pack(m.pitch_rad, 1e-4f, &sat));
  for (int i = 0; i < 3; ++i) w.i16(pack(m.vel[i], 0.01f, &sat));
  w.i16(pack(m.vel_sd, 0.01f, &sat));
  for (int i = 0; i < 3; ++i) w.i16(pack(m.gyro_bias[i], 1e-5f, &sat));
  w.u8(m.moving);
  w.u8(m.imu);
  return w.finish(MSG_STATE);
}

bool decodeState(const uint8_t* p, size_t n, State* m) {
  if (n != kStateLen) return false;
  R r(p, n);
  m->t_us = r.u32();
  m->phase = r.u8();
  m->vio_req = r.u8();
  m->armed = r.u8();
  m->airborne = r.u8();
  m->reset_seq = r.u8();
  m->quality = r.u8();
  m->heading_ref_rad = r.f32();
  m->altitude_m = r.f32();
  m->agl_m = r.f32();
  m->throttle = r.f32();
  m->yaw_rad = r.f32();
  m->roll_rad = r.i16() * 1e-4f;
  m->pitch_rad = r.i16() * 1e-4f;
  for (int i = 0; i < 3; ++i) m->vel[i] = r.i16() * 0.01f;
  m->vel_sd = r.i16() * 0.01f;
  for (int i = 0; i < 3; ++i) m->gyro_bias[i] = r.i16() * 1e-5f;
  m->moving = r.u8();
  m->imu = r.u8();
  return true;
}

size_t encodeVio(const Vio& m, uint8_t* buf, size_t cap) {
  W w(buf, cap);
  w.u32(m.t_us);
  for (int i = 0; i < 3; ++i) w.f32(m.pos[i]);
  for (int i = 0; i < 3; ++i) w.f32(m.vel[i]);
  w.f32(m.yaw_rad);
  w.f32(m.pos_sd);
  w.f32(m.vel_sd);
  w.u16(m.features);
  w.u8(m.status);
  w.u8(m.reset_seq);
  return w.finish(MSG_VIO);
}

bool decodeVio(const uint8_t* p, size_t n, Vio* m) {
  if (n != kVioLen) return false;
  R r(p, n);
  m->t_us = r.u32();
  for (int i = 0; i < 3; ++i) m->pos[i] = r.f32();
  for (int i = 0; i < 3; ++i) m->vel[i] = r.f32();
  m->yaw_rad = r.f32();
  m->pos_sd = r.f32();
  m->vel_sd = r.f32();
  m->features = r.u16();
  m->status = r.u8();
  m->reset_seq = r.u8();
  return true;
}

size_t encodeFix(const Fix& m, uint8_t* buf, size_t cap) {
  W w(buf, cap);
  w.u32(m.t_us);
  for (int i = 0; i < 3; ++i) w.f32(m.pos[i]);
  w.f32(m.sd);
  w.f32(m.sd_y);
  w.u8(m.reset_seq);
  return w.finish(MSG_FIX);
}

bool decodeFix(const uint8_t* p, size_t n, Fix* m) {
  if (n != kFixLen) return false;
  R r(p, n);
  m->t_us = r.u32();
  for (int i = 0; i < 3; ++i) m->pos[i] = r.f32();
  m->sd = r.f32();
  m->sd_y = r.f32();
  m->reset_seq = r.u8();
  return true;
}

size_t encodeRunway(const Runway& m, uint8_t* buf, size_t cap) {
  W w(buf, cap);
  w.f32(m.axis_rad);
  w.f32(m.centre_m);
  w.f32(m.width_m);
  w.f32(m.length_m);
  return w.finish(MSG_RUNWAY);
}

bool decodeRunway(const uint8_t* p, size_t n, Runway* m) {
  if (n != kRunwayLen) return false;
  R r(p, n);
  m->axis_rad = r.f32();
  m->centre_m = r.f32();
  m->width_m = r.f32();
  m->length_m = r.f32();
  return true;
}

size_t encodeHealth(const Health& m, uint8_t* buf, size_t cap) {
  W w(buf, cap);
  w.u8(m.cpu_pct);
  w.i8(m.temp_c);
  w.u16(m.freq_mhz);
  w.u16(m.lag_ms);
  w.u16(m.dropped);
  w.u8(m.blade_pct);
  w.u8(m.recording);
  w.u8(m.throttled);
  w.u8(m.mode);
  w.u16(m.look_ms);
  w.u16(m.look_due_ms);
  w.u16(m.video_ms);
  return w.finish(MSG_HEALTH);
}

bool decodeHealth(const uint8_t* p, size_t n, Health* m) {
  if (n != kHealthLen) return false;
  R r(p, n);
  m->cpu_pct = r.u8();
  m->temp_c = r.i8();
  m->freq_mhz = r.u16();
  m->lag_ms = r.u16();
  m->dropped = r.u16();
  m->blade_pct = r.u8();
  m->recording = r.u8();
  m->throttled = r.u8();
  m->mode = r.u8();
  m->look_ms = r.u16();
  m->look_due_ms = r.u16();
  m->video_ms = r.u16();
  return true;
}

void Parser::reset() {
  st_ = S_SYNC0;
  type_ = 0;
  len_ = pos_ = 0;
  crc_ = 0xFFFF;
  crcLo_ = 0;
  crcErrors_ = frames_ = 0;
}

bool Parser::feed(uint8_t b) {
  switch (st_) {
    case S_SYNC0:
      if (b == kSync0) st_ = S_SYNC1;
      return false;
    case S_SYNC1:
      st_ = (b == kSync1) ? S_TYPE : (b == kSync0 ? S_SYNC1 : S_SYNC0);
      return false;
    case S_TYPE:
      type_ = b;
      crc_ = crc16(&b, 1);
      st_ = S_LEN;
      return false;
    case S_LEN:
      if (b > kMaxPayload) { st_ = S_SYNC0; return false; }
      len_ = b;
      pos_ = 0;
      crc_ = crc16(&b, 1, crc_);
      st_ = len_ ? S_DATA : S_CRC0;
      return false;
    case S_DATA:
      buf_[pos_++] = b;
      crc_ = crc16(&b, 1, crc_);
      if (pos_ >= len_) st_ = S_CRC0;
      return false;
    case S_CRC0:
      crcLo_ = b;
      st_ = S_CRC1;
      return false;
    case S_CRC1: {
      st_ = S_SYNC0;
      const uint16_t got = static_cast<uint16_t>(crcLo_ | (b << 8));
      if (got != crc_) { ++crcErrors_; return false; }
      ++frames_;
      return true;
    }
  }
  st_ = S_SYNC0;
  return false;
}

}  // namespace pilink
