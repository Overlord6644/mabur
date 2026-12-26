// The limits in mabur's own agent, with its own test's radio and encoder.
#include "../../tests/test_agent.cpp"

static bool limits_hold() {
  Config cfg = make_cfg();
  cfg.low_power.enable = false;
  cfg.encoder.bitrate_max_kbps = 50000;  // the speed is the limit, as on our camera
  MockActuator act;
  RcAgent agent(cfg, act);
  const uint32_t vtx = link_up_mcs5(agent, act, cfg);
  const int full = act.bitrates.back();
  const size_t n = act.fps.size();
  uint64_t t = 200;
  auto rcf = [&, seq = uint16_t{2}](int mcs) mutable {
    auto w = make_rcf_wire(seq++, encode_profile(PhyMode::HT, mcs, 20), 8, vtx);
    agent.on_rc_frame(w.data(), w.size(), t += 100);
    agent.tick(t += 100, RadioHealth{});
  };
  agent.tick(t, RadioHealth{});
  CHECK(act.fps.size() == n);  // never asked: as upstream
  CHECK(!agent.rate_capped());
  agent.set_camera_limits(30, 7000);
  agent.tick(t += 100, RadioHealth{});
  CHECK(full > 7000 && act.bitrates.back() == 7000 && act.fps.back() == 30);
  CHECK(agent.rate_capped());
  CHECK(act.verbs[act.verbs.size() - 2] == "fps");
  for (int i = 0; i < 12; ++i) rcf(5);
  CHECK(act.bitrates.back() == 7000 && act.fps.back() == 30);
  rcf(0);                      // the link gets worse: its own, lower rate counts
  CHECK(act.bitrates.back() < 7000 && !agent.rate_capped());  // the speed limits, not we
  for (int i = 0; i < 12; ++i) rcf(5);
  CHECK(act.bitrates.back() == 7000);
  agent.note_pipeline_rebuilt();  // a new encoder has to be told again
  const size_t before = act.fps.size();
  rcf(5);
  CHECK(act.fps.size() > before && act.fps.back() == 30);
  agent.set_camera_limits(5, 100);  // not under the encoder's lowest
  agent.tick(t += 100, RadioHealth{});
  CHECK(act.bitrates.back() == cfg.encoder.bitrate_min_kbps && act.fps.back() == 5);
  const int idrs = act.idr_calls;
  agent.request_keyframe();
  agent.tick(t += 200, RadioHealth{});
  CHECK(act.idr_calls == idrs + 1);
  agent.tick(t += 200, RadioHealth{});
  CHECK(act.idr_calls == idrs + 1);
  act.fps_ok = false;          // refused once: asked again
  agent.set_camera_limits(0, 0);
  agent.tick(t += 100, RadioHealth{});
  act.fps_ok = true;
  for (int i = 0; i < 12; ++i) rcf(5);
  CHECK(act.bitrates.back() == full && act.fps.back() == 60 && !agent.rate_capped());
  return true;
}
TEST(wyvern_camera_limits) { limits_hold(); }

TEST(wyvern_limits_and_low_power) {
  Config cfg = make_cfg();
  MockActuator act;
  RcAgent agent(cfg, act);
  link_up_mcs5(agent, act, cfg);
  agent.set_camera_limits(30, 7000);
  agent.note_arm_state(false, 150);
  agent.tick(200, RadioHealth{});
  CHECK(act.fps.back() == 15 && act.bitrates.back() == cfg.low_power.bitrate_kbps && !agent.rate_capped());
  agent.note_arm_state(true, 250);
  agent.tick(300, RadioHealth{});
  CHECK(act.fps.back() == 30 && act.bitrates.back() == 7000 && agent.rate_capped());
}

TEST(wyvern_weak_fps) {
  for (const int weak : {0, 45}) {
    Config cfg = make_cfg();
    cfg.low_power.enable = false;
    cfg.encoder.bitrate_max_kbps = 50000;
    cfg.encoder.weak_fps = weak;
    MockActuator act;
    RcAgent agent(cfg, act);
    for (uint64_t t = 0; t < 5000; t += 100) agent.tick(t, RadioHealth{});
    CHECK(act.fps.empty());  // no link yet: nothing to save
    RcAgent flying(cfg, act);
    const uint32_t vtx = link_up_mcs5(flying, act, cfg);
    uint64_t t = 200;
    uint16_t seq = 2;
    auto at = [&](int mcs, int ms) {
      for (const uint64_t end = t + ms; t < end;) {
        auto w = make_rcf_wire(seq++, encode_profile(PhyMode::HT, mcs, 20), 8, vtx);
        flying.on_rc_frame(w.data(), w.size(), t += 25);
        flying.tick(t += 25, RadioHealth{});
      }
    };
    at(5, 5000);
    CHECK(act.fps.empty());
    for (int i = 0; i < 6; ++i) { at(0, 800); at(1, 800); }  // to and fro: no change
    CHECK(act.fps.empty());
    at(0, 1300);
    if (!weak) { CHECK(act.fps.empty()); continue; }
    CHECK(act.fps.size() == 1 && act.fps.back() == 45);
    for (int i = 0; i < 4; ++i) { at(1, 2000); at(0, 500); }
    CHECK(act.fps.size() == 1);
    flying.set_camera_limits(30, 0);  // night counts first
    at(0, 200);
    CHECK(act.fps.back() == 30);
    flying.set_camera_limits(0, 0);
    at(0, 200);
    CHECK(act.fps.back() == 45);
    const size_t n = act.fps.size();
    at(1, 3400);
    CHECK(act.fps.size() == n + 1 && act.fps.back() == 60);
    for (int i = 0; i < 40; ++i) flying.tick(t += 100, RadioHealth{});  // the link gone: failsafe, mcs 0
    CHECK(act.fps.back() == 45);
  }
}

// Disarmed: the sensor itself is slowed too, and told before the encoder is.
struct RestActuator : MockActuator {
  std::vector<int> rest;
  void set_sensor_rest(int f) override { rest.push_back(f); verbs.push_back("rest"); }
};
TEST(wyvern_low_power_slows_the_sensor) {
  Config cfg = make_cfg();
  cfg.low_power.enable = true;
  cfg.low_power.fps = 30;
  cfg.low_power.bitrate_kbps = 2000;
  RestActuator act;
  RcAgent agent(cfg, act);
  link_up_mcs5(agent, act, cfg);
  agent.note_arm_state(false, 200);
  agent.tick(210, RadioHealth{});
  CHECK(!act.rest.empty() && act.rest.back() == 30 && act.fps.back() == 30 && act.bitrates.back() == 2000);
  size_t i = act.verbs.size();
  while (i > 0 && act.verbs[i - 1] != "fps") --i;
  CHECK(i >= 2 && act.verbs[i - 2] == "rest");
  agent.note_arm_state(true, 300);  // armed: at once, no waiting for a second
  agent.tick(310, RadioHealth{});
  CHECK(act.rest.back() == 0 && act.fps.back() == 60 && act.bitrates.back() > 2000);
  agent.note_arm_state(false, 400);
  agent.tick(410, RadioHealth{});
  CHECK(act.rest.back() == 30);
  agent.tick(410 + cfg.low_power.stale_ms + 10, RadioHealth{});  // the FC is silent: full power
  CHECK(act.rest.back() == 0);
}
