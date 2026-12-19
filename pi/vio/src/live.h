// live.h - Live video to the ground station, over UDP or TCP.
//
// The Pi pushes encoded frames to the ground station (live_host:live_port):
//   codec 1 = H.264 (one access unit, Annex B, SPS/PPS repeated on key frames)
//   codec 2 = JPEG  (one whole image)
// Every frame starts with the same 16-byte header (little-endian):
//   0  'A' 'V'          magic
//   2  u8  version      1
//   3  u8  codec        1 = H.264, 2 = JPEG
//   4  u32 frame        frame number (wraps)
//   8  u16 chunk        index of this piece
//   10 u16 chunks       pieces in the frame
//   12 u32 t_ms         Pi time of capture, ms (wraps)
// UDP: one datagram per piece, header + up to kChunk bytes. A frame with a
// missing piece is dropped by the receiver; nothing is ever re-sent, so a
// bad moment costs frames, never delay.
// TCP: header (chunk 0 of 1) + u32 length + the whole frame. Nothing is
// lost, but on a weak link frames queue up; the sender drops whole frames
// while the socket is full instead of letting the queue grow.
// ground/gcs.py (VideoReceiver) is the receiving end.
#pragma once
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace vio {

enum class LiveCodec : uint8_t { H264 = 1, JPEG = 2 };

struct LiveStats {
  uint32_t frames = 0;    // frames handed to the network
  uint32_t dropped = 0;   // frames dropped here (socket full, not connected)
  uint64_t bytes = 0;     // payload bytes sent
};

namespace live {
constexpr size_t kHeader = 16;
constexpr size_t kChunk = 1400;  // payload per UDP datagram: fits a 1500-byte MTU with IP/UDP headers
void putHeader(uint8_t* h, LiveCodec codec, uint32_t frame, uint16_t chunk, uint16_t chunks, uint32_t tMs);
// UDP: the datagrams for one frame, header included.
std::vector<std::vector<uint8_t>> packetize(LiveCodec codec, uint32_t frame, uint32_t tMs, const uint8_t* d, size_t n);
}  // namespace live

class LiveSender {
 public:
  ~LiveSender() { close(); }
  // transport "udp" or "tcp". TCP connects in the background and reconnects.
  bool open(const std::string& transport, const std::string& host, int port, std::string* err);
  void close();
  bool isOpen() const { return fd_ >= 0 || tcp_; }
  void send(LiveCodec codec, const uint8_t* d, size_t n, int64_t tNs);
  const LiveStats& stats() const { return stats_; }

 private:
  bool connectTcp();
  int fd_ = -1;
  bool tcp_ = false;
  bool connected_ = false;
  int64_t retryNs_ = 0;
  std::string host_;
  int port_ = 0;
  uint32_t frame_ = 0;
  std::vector<uint8_t> pending_;  // TCP: rest of a frame the socket could not take at once
  size_t pendingOff_ = 0;
  LiveStats stats_;
};

}  // namespace vio
