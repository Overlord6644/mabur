// cam.h in maburd: its socket, the temperature, and what each setting moves.
#include "cam_thread.h"

#include <arpa/inet.h>
#include <poll.h>
#include <pthread.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <thread>

#include "SignalStop.h"
#include "cam.h"
#include "mabur/config_params.h"
#include "real_mode.h"
#ifdef MABUR_HAVE_VENC
#include "cam_venc.h"
#endif

namespace mabur::maburd {
namespace {

size_t row(const char* id) {
  for (size_t i = 0; i < cfgparam::kCount; ++i)
    if (!std::strcmp(cfgparam::kTable[i].id, id)) return i;
  return cfgparam::kCount;
}

struct Host final : wyvern::CamHost {
  RealMode& m;
  const std::string guard;  // beside our settings: on flash, or in RAM for a trial
  Host(RealMode& mode, const char* path) : m(mode), guard(std::string(path) + ".ai") {}

  // Waits for the end: a set is answered with what became of it. mabur's MAVLink
  // thread takes the result (and says it had not asked), which is when busy ends.
  bool free_for(int ms) {
    for (; m.applier.busy() && ms > 0 && !g_devourer_should_stop; ms -= 10)
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    return !m.applier.busy();
  }
  bool apply(const char* id, const mavparam::Value& v) {
    std::string why = "busy";
    const uint64_t before = m.applier.stats().failed;
    if (!free_for(500) || !m.applier.submit(row(id), v, &why) || !free_for(2300)) {
      std::fprintf(stderr, "wyvern cam: %s: %s\n", id, why.c_str());
      return false;
    }
    return m.applier.stats().failed == before;
  }
  static mavparam::Value flag(bool b) {
    mavparam::Value v{cfgparam::Type::Bool};
    v.b = b;
    return v;
  }

  // The applier's thread writes the live config: not read while it works. Under Cam's lock.
  Video last{};
  Video video() override {
    if (m.applier.busy() && last.fps) return last;
    const Config& c = m.applier.live();
    return last = {c.venc.core.fps, c.venc.core.width, c.venc.core.height,
                   c.encoder.bitrate_max_kbps, c.venc.core.mirror, c.venc.core.flip};
  }
  bool power(int q) override {
    std::array<double, 8> db;
    db.fill(q / 4.0);
    return m.power_table.set_own(db, /*now=*/true);
  }
  bool set_fps(int fps) override {
    if (!free_for(500)) return false;
    const Config& c = m.applier.live();
    mavparam::Value v{cfgparam::Type::Str};
    v.s = cfgparam::render_mode_text(fps, c.venc.core.width, c.venc.core.height, c.venc.core.binning);
    return apply("VENC_MODE", v);
  }
  bool set_kbps_max(int kbps) override {
    mavparam::Value v{cfgparam::Type::Int32};
    v.i = kbps;
    return apply("ENC_BITRATE_MAX", v);
  }
  bool set_mirror(bool b) override { return apply("VENC_MIRROR", flag(b)); }
  bool set_flip(bool b) override { return apply("VENC_FLIP", flag(b)); }

  void limits(int fps, int kbps, [[maybe_unused]] int sensor) override {
#ifdef MABUR_HAVE_VENC
    // the sensor itself, before the agent asks the encoder for the rate
    wyvern_cam_sensor_fps(static_cast<uint32_t>(sensor));
#endif
    m.agent.set_camera_limits(fps, kbps);
  }
  void exposure([[maybe_unused]] int max_us, [[maybe_unused]] int min_us,
                [[maybe_unused]] int gain) override {
#ifdef MABUR_HAVE_VENC
    wyvern_cam_exposure(static_cast<uint32_t>(max_us), static_cast<uint32_t>(min_us),
                        static_cast<uint32_t>(gain));
#endif
  }
  // The filter is a setting of the pipeline's start, and setting the mirror to what
  // it is starts it again through mabur's own way, which knows how to go back.
  bool noise([[maybe_unused]] int level) override {
#ifdef MABUR_HAVE_VENC
    const int was = wyvern_cam_noise_level();
    wyvern_cam_noise(level);
    if (apply("VENC_MIRROR", flag(video().mirror))) return true;
    wyvern_cam_noise(was);
#endif
    return false;
  }
  void ai([[maybe_unused]] const wyvern::CamSettings& s, [[maybe_unused]] bool asked) override {
#ifdef MABUR_HAVE_VENC
    WyvernDetectCfg c{};
    c.enabled = s.ai;
    std::snprintf(c.plugin, sizeof c.plugin, "%s", s.ai_plugin.c_str());
    std::snprintf(c.model, sizeof c.model, "%s", s.ai_model.c_str());
    std::snprintf(c.firmware, sizeof c.firmware, "%s", s.ai_firmware.c_str());
    c.net_w = static_cast<uint32_t>(s.ai_width);
    c.net_h = static_cast<uint32_t>(s.ai_height);
    c.model_id = static_cast<uint32_t>(s.ai_model_id);
    c.interval = s.ai_interval;
    c.conf = static_cast<float>(s.ai_conf);
    c.iou = static_cast<float>(s.ai_iou);
    c.port = 5602;
    wyvern_cam_detect(&c, guard.c_str(), asked);
#endif
  }
  void keyframe() override { m.agent.request_keyframe(); }
  // where wyvern-air reads the link's state (aalink's file, which is not running)
  std::atomic<bool> is_hot{false};
  void hot(bool on) override { is_hot = on; }
  // once a second, in aalink's words. Through a second file: never read half.
  void status() {
    const char* name = std::getenv("WYVERN_CAM_STATUS");
    if (!name) name = "/tmp/MSPOSD.msg";
    const std::string tmp = std::string(name) + ".new";
    std::FILE* f = std::fopen(tmp.c_str(), "w");
    if (!f) return;
    if (const int mcs = m.cam_mcs; mcs >= 0) std::fprintf(f, "MCS:%d | ", mcs);
    std::fprintf(f, "%dkbps\n", m.cam_kbps.load());
    if (const auto up = m.uplink_track.snap(); up.has) {
      const double dbm = std::max(up.rssi[0], up.rssi[1]) - 110;
      std::fprintf(f, "[%d%%] uplink\n", std::clamp(static_cast<int>(dbm + 100.5), 0, 100));
    }
    // the width of the present speed, not the one the radio is tuned to
    std::fprintf(f, "Ch:%d-%dmhz\n%s", m.cam_channel.load(),
                 m.cam_bw ? m.cam_bw.load() : m.live_width.load(), is_hot ? "REDUCING_HEAT\n" : "");
    std::fclose(f);
    std::rename(tmp.c_str(), name);
  }
};

struct Running {
  Host host;
  wyvern::Cam cam;
  Running(RealMode& m, const char* path) : host(m, path), cam(host, path) {}
};

// pcpilot's keyframe requests as aalink took them: three letters, answered "ACK:abc".
void tokens(int fd, wyvern::CamHost& host) {
  sockaddr_in from{};
  socklen_t len = sizeof from;
  char b[16];
  while (::recvfrom(fd, b, sizeof b, MSG_DONTWAIT, reinterpret_cast<sockaddr*>(&from), &len) >= 3) {
    host.keyframe();
    const std::string ack = "ACK:" + std::string(b, 3);
    (void)!::sendto(fd, ack.data(), ack.size(), MSG_DONTWAIT, reinterpret_cast<sockaddr*>(&from), len);
    len = sizeof from;
  }
}

void serve(wyvern::Cam& cam, wyvern::CamHost& host, int port, int token_port) {
  name_thread("wyvern-cam");
  sockaddr_in a{};
  a.sin_family = AF_INET;
  // no Wi-Fi here: this camera itself, and the authenticated tunnel
  a.sin_addr.s_addr = htonl(INADDR_ANY);
  a.sin_port = htons(static_cast<uint16_t>(port));
  const int fd = ::socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0), one = 1;
  ::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
  if (::bind(fd, reinterpret_cast<sockaddr*>(&a), sizeof a) || ::listen(fd, 8)) {
    std::fprintf(stderr, "wyvern cam: port %d is taken: no settings\n", port);
    ::close(fd);
    return;
  }
  const int udp = ::socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
  a.sin_port = htons(static_cast<uint16_t>(token_port));
  if (::bind(udp, reinterpret_cast<sockaddr*>(&a), sizeof a))
    std::fprintf(stderr, "wyvern cam: port %d is taken: keyframes over HTTP only\n", token_port);
  while (!g_devourer_should_stop) {
    pollfd p[2] = {{fd, POLLIN, 0}, {udp, POLLIN, 0}};
    if (::poll(p, 2, 200) <= 0) continue;
    if (p[1].revents) tokens(udp, host);
    if (!p[0].revents) continue;
    const int c = ::accept4(fd, nullptr, nullptr, SOCK_CLOEXEC);
    if (c < 0) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      continue;
    }
    timeval limit{2, 0};
    ::setsockopt(c, SOL_SOCKET, SO_RCVTIMEO, &limit, sizeof limit);
    ::setsockopt(c, SOL_SOCKET, SO_SNDTIMEO, &limit, sizeof limit);
    char buf[1024];
    size_t n = 0;
    ssize_t got;
    while (n < sizeof buf && (got = ::recv(c, buf + n, sizeof buf - n, 0)) > 0) {
      n += static_cast<size_t>(got);
      if (std::string_view(buf, n).find("\r\n\r\n") != std::string_view::npos) break;
    }
    const std::string req(buf, n);
    const std::string body = cam.answer(req.substr(0, req.find("\r\n")));
    const std::string out = "HTTP/1.0 200 OK\r\nContent-Type: application/json\r\nContent-Length: " +
                            std::to_string(body.size()) + "\r\nConnection: close\r\n\r\n" + body;
    (void)!::send(c, out.data(), out.size(), MSG_NOSIGNAL);
    ::close(c);
  }
  ::close(udp);
  ::close(fd);
}

Running* g_cam;
std::thread g_serve, g_heat;

}  // namespace

void wyvern_cam_boot(RealMode& m) {
  const char* path = std::getenv("WYVERN_CAM");
  if (!path || !*path) return;
  g_cam = new Running(m, path);
#ifdef MABUR_HAVE_VENC
  wyvern_cam_noise(g_cam->cam.settings().noise);
#endif
  g_cam->cam.start();
}

void wyvern_cam_run() {
  if (!g_cam) return;
  const char* p = std::getenv("WYVERN_CAM_PORT");
  const char* t = std::getenv("WYVERN_CAM_TOKENS");
  g_serve = std::thread([port = p ? std::atoi(p) : 80, tokens = t ? std::atoi(t) : 11223] {
    serve(g_cam->cam, g_cam->host, port, tokens);
  });
  g_heat = std::thread([] {
    name_thread("wyvern-heat");
    while (!g_devourer_should_stop) {
      int c = read_soc_temp_c();
      if (c == -128) c = read_soc_temp_c_sigmastar();
      g_cam->cam.tick(c, now_steady_ms());
      g_cam->host.status();
      for (int i = 0; i < 10 && !g_devourer_should_stop; ++i)
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  });
}

void wyvern_cam_stop() {
  if (g_serve.joinable()) g_serve.join();
  if (g_heat.joinable()) g_heat.join();
}

}  // namespace mabur::maburd
