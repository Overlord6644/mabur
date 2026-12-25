# What Wyvern changes in mabur's files

Our own code is in `wyvern/`. One line per file here, in the commit that changes it.

| File | Change | Why |
|---|---|---|
| `drone/CMakeLists.txt` | `wyvern/ip/*.cpp` in `maburd`, its include folder | IP over the link: SSH and telemetry |
| `drone/src/maburd/real_mode.h` | members `ip`, `ip_arm`; `wyvern_ip_loop` | the same |
| `drone/src/maburd/real_mode.cpp` | opens the tunnel when `WYVERN_IP` is set, its thread | the same |
| `drone/src/maburd/rx_path.cpp` | frames of type 0x70 go to the tunnel | the same |
| `drone/src/maburd/agent_thread.cpp` | tells the tunnel armed / disarmed / unknown | its limit in flight |
