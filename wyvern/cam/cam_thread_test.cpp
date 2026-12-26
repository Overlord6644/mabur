// cam_thread.cpp in the real RealMode: its port, mabur's own applier and mabur.toml.
// The radio and the encoder are not there; the bitrate needs neither.
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <sstream>
#include <thread>

#include "SignalStop.h"
#include "cam_thread.h"
#include "config.h"
#include "real_mode.h"

using namespace mabur;
using namespace mabur::maburd;

static int fails;
static void check(bool ok, const char* what) {
  std::printf("%s  maburd: %s\n", ok ? "ok  " : "FAIL", what);
  fails += !ok;
}

static std::string ask(int port, const std::string& path) {
  sockaddr_in a{};
  a.sin_family = AF_INET;
  a.sin_port = htons(static_cast<uint16_t>(port));
  a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
  std::string out;
  if (!::connect(fd, reinterpret_cast<sockaddr*>(&a), sizeof a)) {
    const std::string q = "GET /api/v1/" + path + " HTTP/1.0\r\n\r\n";
    (void)!::send(fd, q.data(), q.size(), MSG_NOSIGNAL);
    char b[512];
    for (ssize_t n; (n = ::recv(fd, b, sizeof b, 0)) > 0;) out.append(b, static_cast<size_t>(n));
  }
  ::close(fd);
  return out;
}

int main(int, char** argv) {
  const std::string toml = argv[1];
  const Config cfg = load_config(toml);
  setenv("WYVERN_CAM", argv[2], 1);
  setenv("WYVERN_CAM_PORT", "18080", 1);
  setenv("WYVERN_CAM_TOKENS", "18123", 1);
  const std::string status = std::string(argv[2]) + ".msg";
  setenv("WYVERN_CAM_STATUS", status.c_str(), 1);
  auto m = std::make_unique<RealMode>(cfg, 149, toml, nullptr, IgiFloorParams{});
  wyvern_cam_boot(*m);
  wyvern_cam_run();
  // what mabur's MAVLink thread does at every turn
  std::atomic<bool> stop{false};
  std::thread mav([&] {
    ConfigApplyResult r;
    while (!stop) {
      m->applier.take_result(&r);
      usleep(5000);
    }
  });
  usleep(200000);
  const auto has = [](const std::string& s, const char* t) { return s.find(t) != std::string::npos; };
  check(has(ask(18080, "get?video0.fps"), "\"value\":90") && has(ask(18080, "get?video0.size"), "1920x1080"),
        "answers on its port, with mabur.toml's values");
  check(has(ask(18080, "set?video0.bitrate=15000"), "\"value\":15000") && m->applier.live().encoder.bitrate_max_kbps == 15000 &&
            load_config(toml).encoder.bitrate_max_kbps == 15000,
        "a new bitrate runs, and is in mabur.toml");
  check(has(ask(18080, "set?video0.bitrate=600"), "\"ok\":false") && load_config(toml).encoder.bitrate_max_kbps == 15000,
        "one mabur does not take: refused, the file as it was");
  check(has(ask(18080, "set?detect.enabled=false"), "\"value\":false") && has(ask(18080, "get?detect.enabled"), "false"), "ours too");
  {
    const int u = ::socket(AF_INET, SOCK_DGRAM, 0);
    timeval lim{2, 0};
    ::setsockopt(u, SOL_SOCKET, SO_RCVTIMEO, &lim, sizeof lim);
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_port = htons(18123);
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    (void)!::sendto(u, "abc\n", 4, 0, reinterpret_cast<sockaddr*>(&a), sizeof a);
    char b[16] = "";
    check(::recv(u, b, sizeof b, 0) == 7 && !std::string(b, 7).compare("ACK:abc"), "pcpilot's keyframe token is answered");
    ::close(u);
  }
  usleep(1100000);
  std::ifstream i(status);
  std::stringstream text;
  text << i.rdbuf();
  check(has(text.str(), "kbps") && has(text.str(), "-20mhz") && !has(text.str(), "HEAT"), "the link's values for the ground");
  g_devourer_should_stop = true;
  wyvern_cam_stop();
  check(ask(18080, "version").empty(), "its threads end with maburd");
  stop = true;
  mav.join();
  m->applier.shutdown();
  std::fflush(stdout);
  _exit(fails != 0);
}
