#include "ip_tunnel.h"

#include <arpa/inet.h>
#include <fcntl.h>
#include <linux/if_tun.h>
#include <net/if.h>
#include <netinet/in.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstring>

#include "mabur/crc16.h"
#include "mabur/siphash.h"

namespace wyvern {

using mabur::rc::TagCtx;

namespace {

constexpr size_t kTail = mabur::rc::kTagLen + 2;
constexpr double kBurst = 3 * (kIpMtu + kIpHead + kTail);

void put(std::vector<uint8_t>& b, uint64_t v, int bytes) {
  for (int i = 0; i < bytes; ++i) b.push_back(static_cast<uint8_t>(v >> (8 * i)));
}

uint64_t get(const uint8_t* p, int bytes) {
  uint64_t v = 0;
  for (int i = bytes; i-- > 0;) v = v << 8 | p[i];
  return v;
}

uint64_t tag(const mabur::LinkKey& key, const uint8_t* p, size_t n, const TagCtx& c, uint32_t counter) {
  std::vector<uint8_t> m(p, p + n);
  put(m, c.vrx_nonce, 4);
  put(m, c.vtx_nonce, 4);
  put(m, counter, 4);
  return mabur::siphash24(key, m.data(), m.size());
}

// The length of the IPv4 packet at p, 0: there is none.
size_t packet_len(const uint8_t* p, size_t n) {
  if (n < 20 || p[0] >> 4 != 4) return 0;
  const size_t len = static_cast<size_t>(p[2]) << 8 | p[3];
  return len >= 20 && len <= n ? len : 0;
}

bool is_telemetry(const std::vector<uint8_t>& p) {
  const size_t head = (p[0] & 15) * 4u;
  if (p[9] != IPPROTO_UDP) return false;
  if ((p[6] & 0x1f) || p[7]) return true;   // the rest of a large datagram: no ports in it
  if (p.size() < head + 4) return false;
  const auto port = [&](size_t at) { return p[at] << 8 | p[at + 1]; };
  return port(head) == kTelemetryPort || port(head + 2) == kTelemetryPort;
}

}  // namespace

IpTunnel::IpTunnel(const mabur::LinkKey& key, uint8_t sends, IpLimits limits)
    : key_(key), sends_(sends), limits_(limits) {}

IpTunnel::~IpTunnel() {
  if (fd_ >= 0) close(fd_);
}

bool IpTunnel::open(const std::string& spec, std::string* why, const char* name) {
  const auto fail = [&](const std::string& what) {
    *why = what;
    if (fd_ >= 0) close(fd_);
    fd_ = -1;
    return false;
  };
  if (key_ == mabur::kDefaultLinkKey)
    return fail("the link has the public default key: anyone could log in; give it a key of its own");
  const size_t cut = spec.find('/');
  sockaddr_in ours{}, theirs{}, mask{};
  ours.sin_family = theirs.sin_family = mask.sin_family = AF_INET;
  mask.sin_addr.s_addr = 0xffffffff;
  if (cut == std::string::npos || inet_pton(AF_INET, spec.substr(0, cut).c_str(), &ours.sin_addr) != 1 ||
      inet_pton(AF_INET, spec.substr(cut + 1).c_str(), &theirs.sin_addr) != 1)
    return fail("not two addresses: " + spec);
  fd_ = ::open("/dev/net/tun", O_RDWR | O_NONBLOCK | O_CLOEXEC);
  if (fd_ < 0) return fail(std::string("/dev/net/tun: ") + std::strerror(errno));
  ifreq r{};
  std::strncpy(r.ifr_name, name, IFNAMSIZ - 1);
  r.ifr_flags = IFF_TUN | IFF_NO_PI;
  if (ioctl(fd_, TUNSETIFF, &r)) return fail(std::string("tun: ") + std::strerror(errno));
  const int s = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
  const auto set = [&](unsigned long what, const sockaddr_in& a) {
    std::memcpy(&r.ifr_addr, &a, sizeof(a));
    return ioctl(s, what, &r) == 0;
  };
  bool ok = set(SIOCSIFADDR, ours) && set(SIOCSIFDSTADDR, theirs) && set(SIOCSIFNETMASK, mask);
  r.ifr_mtu = static_cast<int>(kIpMtu);
  ok = ok && ioctl(s, SIOCSIFMTU, &r) == 0;
  ok = ok && ioctl(s, SIOCGIFFLAGS, &r) == 0;
  r.ifr_flags |= IFF_UP | IFF_RUNNING;
  ok = ok && ioctl(s, SIOCSIFFLAGS, &r) == 0;
  const int e = errno;
  close(s);
  return ok || fail(std::string("the interface: ") + std::strerror(e));
}

void IpTunnel::read_system(const TagCtx& session, uint32_t rate) {
  uint8_t b[2048];
  // at most a quarter of a second of it waits, so that a key press does not
  // stand behind a file copy for long
  const size_t room = std::max<size_t>(rate / 4, 4 * kIpMtu);
  for (int i = 0; i < 64; ++i) {
    const ssize_t n = read(fd_, b, sizeof(b));
    if (n <= 0) return;
    const size_t len = packet_len(b, static_cast<size_t>(n));
    if (!len || len > kIpMtu || !session.vtx_nonce) continue;   // IPv6 chatter, or no link
    std::vector<uint8_t> p(b, b + len);
    if (is_telemetry(p)) {
      if (telemetry_.size() >= 32) {     // old telemetry is of no use
        telemetry_.pop_front();
        ++stats_.dropped;
      }
      telemetry_.push_back(std::move(p));
    } else if (rest_bytes_ + len > room) {
      ++stats_.dropped;
    } else {
      rest_bytes_ += len;
      rest_.push_back(std::move(p));
    }
  }
}

std::vector<uint8_t> IpTunnel::pack(const TagCtx& session, const std::vector<uint8_t>& payload) {
  std::vector<uint8_t> f;
  f.reserve(kIpHead + payload.size() + kTail);
  put(f, mabur::rc::RC_MAGIC, 2);
  f.push_back(mabur::rc::RC_VERSION);
  f.push_back(sends_);
  put(f, ++counter_, 4);
  put(f, payload.size(), 2);
  f.insert(f.end(), payload.begin(), payload.end());
  put(f, tag(key_, f.data(), f.size(), session, counter_), 8);
  put(f, mabur::crc16_ccitt(f.data(), f.size()), 2);
  return f;
}

void IpTunnel::poll(const TagCtx& session, Arm arm, uint64_t now_us, int max_frames, const Send& send) {
  if (fd_ < 0) return;
  const uint32_t rate = arm == Arm::Transfer   ? limits_.transfer
                        : arm == Arm::Disarmed ? limits_.ground
                                               : limits_.flying;
  // The link lost for a moment may come back as the same session: the other end
  // still knows what it has seen, so the count goes on. A new one starts at 1.
  if (session.vtx_nonce && (session.vtx_nonce != sent_vtx_ || session.vrx_nonce != sent_vrx_)) {
    sent_vtx_ = session.vtx_nonce;
    sent_vrx_ = session.vrx_nonce;
    counter_ = 0;
  }
  if (!session.vtx_nonce) {
    telemetry_.clear();
    rest_.clear();
    rest_bytes_ = 0;
  }
  read_system(session, rate);
  const double dt = last_us_ && now_us > last_us_ ? (now_us - last_us_) / 1e6 : 0;
  last_us_ = now_us;
  telemetry_may_ = std::min(kBurst, telemetry_may_ + dt * limits_.telemetry);
  rest_may_ = std::min(kBurst, rest_may_ + dt * rate);
  while (max_frames-- > 0) {
    const bool t = !telemetry_.empty() && telemetry_may_ > 0;
    if (!t && (rest_.empty() || rest_may_ <= 0)) return;
    std::vector<uint8_t> payload;
    const auto take = [&](Queue& q) {
      while (!q.empty() && payload.size() + q.front().size() <= kIpMtu) {
        payload.insert(payload.end(), q.front().begin(), q.front().end());
        if (&q == &rest_) rest_bytes_ -= q.front().size();
        q.pop_front();
        ++stats_.tx_packets;
      }
    };
    take(t ? telemetry_ : rest_);
    // the limits are in what the air carries
    (t ? telemetry_may_ : rest_may_) -= static_cast<double>(payload.size() + kIpHead + kTail);
    ++stats_.tx_frames;
    send(pack(session, payload));
  }
}

bool IpTunnel::fresh(const TagCtx& s, uint32_t c) {
  if (s.vrx_nonce != pair_vrx_ || s.vtx_nonce != pair_vtx_) {
    pair_vrx_ = s.vrx_nonce;
    pair_vtx_ = s.vtx_nonce;
    high_ = c;
    seen_ = 1;
    return true;
  }
  if (c > high_) {
    const uint32_t by = c - high_;
    seen_ = (by > 63 ? 0 : seen_ << by) | 1;
    high_ = c;
    return true;
  }
  const uint32_t back = high_ - c;
  if (back > 63 || (seen_ >> back & 1)) return false;
  seen_ |= uint64_t{1} << back;
  return true;
}

void IpTunnel::on_frame(const TagCtx& session, const uint8_t* b, size_t len) {
  if (fd_ < 0 || !session.vtx_nonce) return;
  // the 802.11 FCS may follow: the frame's own length counts, never len
  const size_t n = len >= kIpHead + kTail ? get(b + 8, 2) : 0;
  if (!n || n > kIpMtu || len < kIpHead + n + kTail ||
      get(b + kIpHead + n + 8, 2) != mabur::crc16_ccitt(b, kIpHead + n + 8)) {
    ++stats_.broken;
    return;
  }
  const uint32_t counter = static_cast<uint32_t>(get(b + 4, 4));
  // our own type coming back is our other card hearing us
  if (b[3] == sends_ || !is_ip_frame(b[3])) return;
  if (get(b + kIpHead + n, 8) != tag(key_, b, kIpHead + n, session, counter) || !fresh(session, counter)) {
    ++stats_.refused;
    return;
  }
  ++stats_.rx_frames;
  for (size_t at = kIpHead; at < kIpHead + n;) {
    const size_t p = packet_len(b + at, kIpHead + n - at);
    if (!p) {
      ++stats_.refused;
      return;
    }
    (void)!write(fd_, b + at, p);
    ++stats_.rx_packets;
    at += p;
  }
}

}  // namespace wyvern
