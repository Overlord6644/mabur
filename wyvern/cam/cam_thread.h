// Wyvern's camera settings in maburd (cam.h). Nothing happens without WYVERN_CAM.
#pragma once

namespace mabur::maburd {
struct RealMode;
void wyvern_cam_boot(RealMode& m);  // before the encoder starts
void wyvern_cam_run();              // once the agent and the MAVLink thread run
}  // namespace mabur::maburd
