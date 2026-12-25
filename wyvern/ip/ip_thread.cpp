// maburd's end of the IP tunnel: ip_tunnel.h. The receive side is called from
// the radio's thread (rx_path.cpp); this thread sends.
#include <poll.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <thread>

#include "SignalStop.h"
#include "ip_tunnel.h"
#include "real_mode.h"

namespace mabur::maburd {

void wyvern_ip_loop(RealMode& m) {
  if (!m.ip) return;
  name_thread("mbr-ip");
  ControlRadiotap radiotap = m.make_control_radiotap();
  const auto send = [&](std::vector<uint8_t> body) {
    const auto frame = build_control_frame(
        radiotap.get(), m.telem_dot11_seq.fetch_add(1, std::memory_order_relaxed) & 0xFFF,
        body.data(), body.size());
    m.dev_sink.send(frame.data(), frame.size());
  };
  uint64_t said_us = 0;
  while (!g_devourer_should_stop) {
    // asleep until the system has something, or the limit lets more go
    pollfd p{m.ip->fd(), POLLIN, 0};
    if (m.ip->waiting()) std::this_thread::sleep_for(std::chrono::milliseconds(5));
    else ::poll(&p, 1, 50);
    // nothing of ours on the air while the radio is being measured
    const bool quiet = m.cal_sweeping.load(std::memory_order_relaxed);
    const auto session = quiet || !m.agent.has_published_session()
                             ? std::nullopt : m.agent.uplink_ctx(false);
    const uint64_t now = now_steady_us();
    m.ip->poll(session.value_or(rc::TagCtx{}), m.ip_arm.load(), now, 2, send);
    if (now - said_us > 30000000) {
      said_us = now;
      const wyvern::IpStats& s = m.ip->stats();
      std::fprintf(stderr, "maburd ip: sent %llu, received %llu packets, over the limit %llu, refused %llu\n",
                   static_cast<unsigned long long>(s.tx_packets),
                   static_cast<unsigned long long>(s.rx_packets),
                   static_cast<unsigned long long>(s.dropped),
                   static_cast<unsigned long long>(s.refused + s.broken));
    }
  }
}

}  // namespace mabur::maburd
