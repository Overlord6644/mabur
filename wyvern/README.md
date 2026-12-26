# Wyvern

Our branch of mabur, for the EMAX Wyvern Link Alpha camera (SSC338Q, IMX415,
RTL8812CU). mabur is gilankpam's; everything of ours is in this folder, and what
we change in the other files is listed in [HOOKS.md](HOOKS.md).

- `build.sh arm`: `maburd` for the camera. `build.sh test`: mabur's tests on the PC.
- `update.sh`: rebase on upstream, build both, run the tests.

- `ip/`: IP packets in the link, for SSH and telemetry. On with `WYVERN_IP`.
- `cam/`: camera settings, asked for as from waybeam, on port 80 for the camera itself and
  the tunnel; keyframe requests on UDP 11223; the link's values for the HUD; the night
  mode's limits; heat protection. On with `WYVERN_CAM=<settings file>`.
- `detect/`: runs waybeam's detector plugin on a second, small picture and sends its
  boxes as waybeam does. A switch in the same settings file.

Without these variables `maburd` behaves as upstream.

How it is put on the camera, and the switch between links, is in the `wyvern`
repository (`air/link/mabur`).
