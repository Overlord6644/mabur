# What Wyvern changes in mabur's files

Our own code is in `wyvern/`. One line per file here, in the commit that changes it.

| File | Change | Why |
|---|---|---|
| `drone/CMakeLists.txt` | `wyvern/ip/*.cpp` in `maburd`, its include folder | IP over the link: SSH and telemetry |
| `drone/src/maburd/real_mode.h` | members `ip`, `ip_arm`; `wyvern_ip_loop` | the same |
| `drone/src/maburd/real_mode.cpp` | opens the tunnel when `WYVERN_IP` is set, its thread | the same |
| `drone/src/maburd/rx_path.cpp` | frames of type 0x70 go to the tunnel | the same |
| `drone/src/maburd/agent_thread.cpp` | tells the tunnel armed / disarmed / unknown | its limit in flight |
| `drone/CMakeLists.txt` | `wyvern/cam`, `wyvern/detect` in `maburd` and `venc_core` | camera settings, night mode, detector, heat |
| `drone/src/maburd/real_mode.cpp` | `wyvern_cam_boot` before the encoder, `wyvern_cam_run` after the agent, `wyvern_cam_stop` at the end | the same; nothing without `WYVERN_CAM` |
| `drone/src/rc_agent.{h,cpp}` | `set_camera_limits`: most fps and kbit/s, under the policy's own; `set_sensor_rest`: the disarmed rate for the sensor too | night mode, heat |
| `drone/src/maburd/real_mode.cpp` | devourer's warnings go to a stderr of their own | the encoder's start silenced them: whether the DPK works, a failed calibration |
| `drone/src/radio_tx.{h,cpp}`, `drone/src/config.{h,cpp}`, `drone/src/maburd/{real_mode,rx_path,tx_writer,agent_thread}.*` | `radio.ack_retries` (off), `radio.ack_max_wait_ms`: `mabur/ack_link.h` | the radio chips repeat a lost packet by themselves, as APFPV's do |
| `drone/src/config.{h,cpp}`, `drone/src/maburd/real_mode.cpp` | `radio.dpk`, off | the RTL8812CU's DPK (`wyvern/devourer/8822c-with-dpk.patch`): cleaner at MCS5 and 7, but 3 to 4 dB weaker, and we fly up to MCS4 |
| `drone/src/{config,rc_agent}.{h,cpp}` | `encoder.weak_fps`, `weak_kbps`: fewer pictures after 1 s at a speed that carries little, all again after 3 s at a better one | a sharper picture at mcs 0 (39 ms at 45 a second, 32 at 90) |
| `drone/src/{config,rc_agent}.{h,cpp}` | `encoder.weak_airtime` (off): `airtime_budget` at 20 MHz | at weak signal repairs need the air that video took: they waited, up to 140 ms |
| `drone/src/{config,rc_agent}.{h,cpp}` | `encoder.idr_gap_ms` (100, as before); `serve_idr` | a keyframe lost on the way: the next one waited 100 ms, the picture stood still; and each one waited for the 100 ms tick |
| `drone/src/chip_pace.h`, `drone/src/config.{h,cpp}`, `drone/src/maburd/{tx_writer,agent_thread}.cpp`, `real_mode.h` | `radio.chip_ms` (off): at 20 MHz the chip gets so many ms of packets at a time | its own queue takes 145 packets, 0.3 to 1 s at mcs 0, that nothing sees or takes back |
| `drone/src/config.{h,cpp}`, `drone/src/maburd/real_mode.cpp` | `radio.chip_life_ms` (off): the chip drops a video packet it has held so long (devourer `ac_lifetime_us`); its repeats keep the packet's speed | with `ack_retries` it went on with old packets, up to 1 s late; its own fallback ends at 6M without LDPC |
| `drone/src/{tx_queue.h,air_clock.h}`, `drone/src/config.{h,cpp}`, `drone/src/maburd/{hot_thread,tx_writer,agent_thread}.cpp` | `air_clock.max_wait_ms` (off): packets that waited longer are not sent, a keyframe follows; `shed_ms` looks at the real queue too | after a step down in speed the queue was sent whole, up to 0.8 s late |
| `drone/src/{rc_agent,telemetry}.{h,cpp}`, `drone/src/maburd/agent_thread.cpp`, `common/include/mabur/rc_proto.h` | `rate_capped`, telemetry flag bit 6 | the ground stops climbing when the video already fits |
| `drone/src/rc_agent.{h,cpp}` | `request_keyframe`, through the agent's own pacer | pcpilot asks over IP |
| `drone/src/maburd/{real_mode.h,agent_thread.cpp}` | `cam_kbps`, `cam_mcs`, `cam_bw`, `cam_channel` | the link's values on the HUD |
| `drone/venc/star6e_runtime.{h,c}` | a lock around the sensor's trim; `sensor_moved`; tells `wyvern/cam` the pipeline is up; the detector is unloaded before the encoder stops | the sensor's rate changes while it runs |
| `drone/venc/star6e_controls.c` | `apply_fps` first moves the sensor, then binds from its new rate; fails while the sensor is not back, so that the agent asks again | more light at 30 fps |
| `drone/venc/star6e_pipeline.c` | the detector stops first; the noise filter's level is a setting | detector, menu |
| `drone/venc/venc_record.{h,c}` | says whether it has VPE port 1 | the detector uses the same output |
| `drone/src/live_power_table.{h,cpp}`, `config.{h,cpp}`, `real_mode.cpp` | `radio.power_db`: dB per speed over the chip's own table | the slow speeds stand more power |
| `drone/src/narrow_link.h` (new), `drone/src/{rc_agent,radio_tx}.{h,cpp}`, `drone/src/maburd/{agent_thread,real_mode,tx_writer,real_actuator}.*`, `drone/venc/venc_cfg.h`, `common/src/profile.cpp`, `common/include/mabur/rc_proto.h` | the camera's half of the 10 and 5 MHz switch: follows the ground's order, goes to 5 MHz by itself when nothing is heard, 500 kbit/s and 20 fps there. Nothing unless the ground has `[link.narrow]` | the same power in less width reaches 3 and 6 dB further |
| `drone/src/ground_power.h` (new), `drone/src/config.{h,cpp}`, `drone/src/maburd/agent_thread.cpp` | `low_power.power_cut_db` (0 = off) | less transmit power while disarmed and the link is fast: only heat there |
