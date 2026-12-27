cd /mnt/c/Users/overl/AppData/Local/Temp/claude/s/798566148921/scratchpad/sim; M=/root/mabur-dev/mabur; G=/root/mabur-dev/mabur-ground; L=/root/mabur-dev/b-gnd

echo "#include \"$M/drone/src/config.h\"" > drone_config.h; echo "#include \"$G/gs/src/config.h\"" > gs_config.h
g++ -std=c++20 -O2 -o /root/simlink sim.cpp -I. -I$M/drone/src -I$M/drone/venc -I$M/common/include -I$G/gs/src -I$G/common/include -I$L/_deps/tomlplusplus-src/include $L/gs/libmabur_gs_core.a $L/mabur/drone/libmabur_drone_core.a $L/mabur/common/libmabur_common.a -lpthread 2>&1 | grep -E "error|undefined" | head -12; ls -l /root/simlink
