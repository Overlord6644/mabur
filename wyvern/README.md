# Wyvern

Our branch of mabur, for the EMAX Wyvern Link Alpha camera (SSC338Q, IMX415,
RTL8812CU). mabur is gilankpam's; everything of ours is in this folder, and what
we change in the other files is listed in [HOOKS.md](HOOKS.md).

- `build.sh arm`: `maburd` for the camera. `build.sh test`: mabur's tests on the PC.
- `update.sh`: rebase on upstream, build both, run the tests.

How it is put on the camera, and the switch between links, is in the `wyvern`
repository (`air/link/mabur`).
