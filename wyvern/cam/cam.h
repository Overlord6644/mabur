// The camera's settings, asked for as from waybeam: the ground's menu and the night
// mode (wyvern: air/commands, air/night) speak its HTTP interface, and here maburd
// answers. Port 80, for this camera and the other end of the link's tunnel. Also the heat protection aalink had.
//
//   GET /api/v1/get?<name>              GET /api/v1/version
//   GET /api/v1/live/set?<name>=<v>     until maburd ends
//   GET /api/v1/set?<name>=<v>          kept: mabur's own in mabur.toml, ours in ours
//   GET /request/idr                    a keyframe
//
// On when WYVERN_CAM names our file. No thread, socket or SDK here: cam_thread.cpp.
#pragma once
#include <cstdint>
#include <mutex>
#include <string>

namespace wyvern {

struct CamSettings {
  int shutter_max_us = 0;  // 0: the sensor file's
  int noise = 0;           // 0..7
  bool ai = true;
  double ai_conf = 0.40, ai_iou = 0.45;
  std::string ai_plugin = "/root/libwaybeam_detect.so";
  std::string ai_model = "/root/models/yolov8n352drone.img";
  std::string ai_firmware = "/config/dla/ipu_firmware.bin";
  int ai_width = 640, ai_height = 352, ai_interval = 1, ai_model_id = 1;
  int heat = 95;           // degrees; 0: no protection

  // Lines `name = value`. Wrong or unknown ones are said and left out.
  static CamSettings load(const std::string& path);
  bool save(const std::string& path) const;
};

// 30 a second when hot, then 20, 10; back 5 degrees lower for 5 s. aalink went to 5: too
// few for the ground to test a faster speed. It stayed at mcs 0, whose long time on the
// air kept the camera at 118 degrees for 22 minutes (2026-12-27).
class Heat {
 public:
  // Celsius, anything under -100: not known, nothing changes. The rate to stay
  // under, 0 = none.
  int step(int celsius, int limit, uint64_t now_ms);

 private:
  int fps_ = 0;
  bool cooling_ = false;
  uint64_t cool_since_ = 0;
};
inline constexpr int kHeatKbps = 1500;

// What Cam moves. The real one is in cam_thread.cpp.
struct CamHost {
  virtual ~CamHost() = default;
  struct Video { int fps, width, height, kbps_max; bool mirror, flip; };
  virtual Video video() = 0;                   // as mabur.toml has it
  // mabur.toml's, through mabur's own applier: tried, then kept. false: refused.
  virtual bool set_fps(int) = 0;
  virtual bool set_kbps_max(int) = 0;
  virtual bool set_mirror(bool) = 0;
  virtual bool set_flip(bool) = 0;
  // 0: none. sensor: the rate the sensor itself takes, for more light at night and
  // against heat. Refused by it: the encoder leaves pictures out.
  virtual void limits(int fps, int kbps, int sensor) = 0;
  virtual void exposure(int max_us, int min_us, int gain) = 0;
  virtual bool noise(int level) = 0;           // restarts the picture
  virtual void ai(const CamSettings&, bool asked) = 0;
  virtual bool power(int quarter_db) = 0;      // every speed alike, until the next start: for the bench
  virtual void hot(bool) = 0;                  // for the ground's display
  virtual void keyframe() = 0;
};

class Cam {
 public:
  Cam(CamHost& host, std::string path);
  const CamSettings& settings() const { return s_; }
  void start();                                // before the encoder: exposure, AI
  std::string answer(const std::string& request_line);  // the JSON
  void tick(int celsius, uint64_t now_ms);     // once a second, any thread

 private:
  std::string set(const std::string& key, const std::string& value, bool keep);
  std::string get(const std::string& key);
  void limits();
  void ai(bool asked);
  bool save();

  CamHost& host_;
  const std::string path_;
  std::mutex m_;                               // the fields below
  CamSettings s_;
  int fps_ = 0, kbps_ = 0;                     // the night mode's, 0 = none
  int shutter_max_ = 0, shutter_min_ = 0, gain_max_ = 0;
  Heat heat_;
  int heat_fps_ = 0;
  uint64_t read_at_ = 0;                       // the last temperature
};

}  // namespace wyvern
