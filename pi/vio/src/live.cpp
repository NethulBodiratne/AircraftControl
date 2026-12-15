#include "live.h"

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

namespace vio {

namespace {
int64_t nowNs() {
  timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
}
void put16(uint8_t* p, uint16_t v) { p[0] = v & 0xff; p[1] = v >> 8; }
void put32(uint8_t* p, uint32_t v) { for (int i = 0; i < 4; ++i) p[i] = (v >> (8 * i)) & 0xff; }

bool resolve(const std::string& host, int port, int type, sockaddr_storage* sa, socklen_t* len) {
  addrinfo hints{}, *res = nullptr;
  hints.ai_family = AF_INET;
  hints.ai_socktype = type;
  if (getaddrinfo(host.c_str(), std::to_string(port).c_str(), &hints, &res) != 0 || !res) return false;
  std::memcpy(sa, res->ai_addr, res->ai_addrlen);
  *len = res->ai_addrlen;
  freeaddrinfo(res);
  return true;
}
}  // namespace

namespace live {
void putHeader(uint8_t* h, LiveCodec codec, uint32_t frame, uint16_t chunk, uint16_t chunks, uint32_t tMs) {
  h[0] = 'A';
  h[1] = 'V';
  h[2] = 1;
  h[3] = static_cast<uint8_t>(codec);
  put32(h + 4, frame);
  put16(h + 8, chunk);
  put16(h + 10, chunks);
  put32(h + 12, tMs);
}

std::vector<std::vector<uint8_t>> packetize(LiveCodec codec, uint32_t frame, uint32_t tMs, const uint8_t* d,
                                            size_t n) {
  std::vector<std::vector<uint8_t>> out;
  const size_t chunks = std::max<size_t>(1, (n + kChunk - 1) / kChunk);
  if (chunks > 0xffff) return out;  // 90 MB frame: not a video frame
  for (size_t i = 0; i < chunks; ++i) {
    const size_t a = i * kChunk, b = std::min(n, a + kChunk);
    std::vector<uint8_t> p(kHeader + (b - a));
    putHeader(p.data(), codec, frame, static_cast<uint16_t>(i), static_cast<uint16_t>(chunks), tMs);
    if (b > a) std::memcpy(p.data() + kHeader, d + a, b - a);
    out.push_back(std::move(p));
  }
  return out;
}
}  // namespace live

bool LiveSender::open(const std::string& transport, const std::string& host, int port, std::string* err) {
  close();
  host_ = host;
  port_ = port;
  if (transport == "tcp") {
    tcp_ = true;  // connects on the first frame, and again after a drop
    return true;
  }
  if (transport != "udp") {
    if (err) *err = "live_transport must be udp or tcp";
    return false;
  }
  sockaddr_storage sa;
  socklen_t len;
  if (!resolve(host, port, SOCK_DGRAM, &sa, &len)) {
    if (err) *err = "cannot resolve live_host " + host;
    return false;
  }
  fd_ = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
  if (fd_ < 0 || ::connect(fd_, reinterpret_cast<sockaddr*>(&sa), len) < 0) {
    if (err) *err = std::string("live UDP socket: ") + std::strerror(errno);
    close();
    return false;
  }
  // A small send buffer: frames that cannot go out at once are dropped
  // rather than sent late.
  int sz = 256 * 1024;
  setsockopt(fd_, SOL_SOCKET, SO_SNDBUF, &sz, sizeof(sz));
  return true;
}

void LiveSender::close() {
  if (fd_ >= 0) ::close(fd_);
  fd_ = -1;
  tcp_ = false;
  connected_ = false;
  pending_.clear();
  pendingOff_ = 0;
}

bool LiveSender::connectTcp() {
  const int64_t now = nowNs();
  if (now < retryNs_) return false;
  retryNs_ = now + 2000000000LL;  // at most one attempt every 2 s
  if (fd_ >= 0) ::close(fd_);
  connected_ = false;
  sockaddr_storage sa;
  socklen_t len;
  if (!resolve(host_, port_, SOCK_STREAM, &sa, &len)) return false;
  fd_ = socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
  if (fd_ < 0) return false;
  int one = 1;
  setsockopt(fd_, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
  int sz = 256 * 1024;  // bounds the queue a weak link can build up
  setsockopt(fd_, SOL_SOCKET, SO_SNDBUF, &sz, sizeof(sz));
  if (::connect(fd_, reinterpret_cast<sockaddr*>(&sa), len) < 0 && errno != EINPROGRESS) {
    ::close(fd_);
    fd_ = -1;
    return false;
  }
  return true;
}

void LiveSender::send(LiveCodec codec, const uint8_t* d, size_t n, int64_t tNs) {
  const uint32_t tMs = static_cast<uint32_t>(tNs / 1000000LL);
  const uint32_t id = frame_++;
  if (!tcp_) {
    if (fd_ < 0) return;
    bool ok = true;
    for (const auto& p : live::packetize(codec, id, tMs, d, n)) {
      if (::send(fd_, p.data(), p.size(), MSG_DONTWAIT) < 0) {
        ok = false;  // buffer full or nobody listening (ECONNREFUSED): drop the frame
        break;
      }
      stats_.bytes += p.size() - live::kHeader;
    }
    ok ? ++stats_.frames : ++stats_.dropped;
    return;
  }
  // TCP
  if (fd_ < 0 && !connectTcp()) {
    ++stats_.dropped;
    return;
  }
  if (!connected_) {
    // Non-blocking connect: writable once it has finished.
    int e = 0;
    socklen_t el = sizeof(e);
    if (getsockopt(fd_, SOL_SOCKET, SO_ERROR, &e, &el) < 0 || (e != 0 && e != EINPROGRESS)) {
      ::close(fd_);
      fd_ = -1;
      ++stats_.dropped;
      return;
    }
    uint8_t probe;
    const ssize_t r = ::send(fd_, &probe, 0, MSG_DONTWAIT | MSG_NOSIGNAL);
    if (r < 0) {
      ++stats_.dropped;
      return;
    }
    connected_ = true;
  }
  // Finish the previous frame first; while it is still going out, drop this one.
  while (pendingOff_ < pending_.size()) {
    const ssize_t w = ::send(fd_, pending_.data() + pendingOff_, pending_.size() - pendingOff_,
                             MSG_DONTWAIT | MSG_NOSIGNAL);
    if (w < 0) {
      if (errno == EAGAIN || errno == EWOULDBLOCK) {
        ++stats_.dropped;
        return;
      }
      ::close(fd_);
      fd_ = -1;
      connected_ = false;
      pending_.clear();
      pendingOff_ = 0;
      ++stats_.dropped;
      return;
    }
    pendingOff_ += static_cast<size_t>(w);
  }
  pending_.resize(live::kHeader + 4 + n);
  live::putHeader(pending_.data(), codec, id, 0, 1, tMs);
  put32(pending_.data() + live::kHeader, static_cast<uint32_t>(n));
  std::memcpy(pending_.data() + live::kHeader + 4, d, n);
  pendingOff_ = 0;
  while (pendingOff_ < pending_.size()) {
    const ssize_t w = ::send(fd_, pending_.data() + pendingOff_, pending_.size() - pendingOff_,
                             MSG_DONTWAIT | MSG_NOSIGNAL);
    if (w < 0) {
      if (errno == EAGAIN || errno == EWOULDBLOCK) break;  // the rest goes before the next frame
      ::close(fd_);
      fd_ = -1;
      connected_ = false;
      pending_.clear();
      pendingOff_ = 0;
      ++stats_.dropped;
      return;
    }
    pendingOff_ += static_cast<size_t>(w);
  }
  ++stats_.frames;
  stats_.bytes += n;
}

}  // namespace vio
