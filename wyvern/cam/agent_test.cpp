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
