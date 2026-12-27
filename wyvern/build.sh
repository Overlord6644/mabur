#!/bin/bash
# wyvern/build.sh arm|test   (Linux or WSL)
#   WORK     where to build (default ~/mabur-dev): devourer, libusb, outputs
#   OPENIPC_HOST_BIN  OpenIPC's infinity6e toolchain, its bin folder; default
#            $WORK/toolchain.sigmastar-infinity6e/bin, downloaded when missing
#   JOBS     compile jobs (default: half the cores)
# No nix: tools/build-arm.sh does the same for the 8812EU on NixOS.
set -eo pipefail
SRC=$(cd "$(dirname "$0")/.." && pwd); WORK=${WORK:-$HOME/mabur-dev}
JOBS=${JOBS:-$((($(nproc) + 1) / 2))}; USB=1.0.27
mkdir -p "$WORK/out"; cd "$WORK"
# devourer, at the commit mabur pins
PIN=$(git -C "$SRC" rev-parse HEAD:third_party/devourer)
[ -d devourer ] || git clone -q https://github.com/gilankpam/devourer devourer
# one build at a time touches the shared checkouts and libraries
exec 9> "$WORK/.lock"; flock 9
git -C devourer cat-file -e "$PIN" 2>/dev/null || git -C devourer fetch -q origin
# and ours on top (wyvern/devourer); this checkout is the build's own, nobody edits it
OURS="$PIN $(cat "$SRC"/wyvern/devourer/*.patch | tr -d '\r' | md5sum)"
if [ "$(cat devourer.ours 2>/dev/null)" != "$OURS" ]; then
	git -C devourer checkout -qf "$PIN"; git -C devourer clean -fdq
	for p in "$SRC"/wyvern/devourer/*.patch; do tr -d '\r' < "$p" | git -C devourer apply; done
	echo "$OURS" > devourer.ours
fi
usb() { # usb <prefix> [configure arguments]: a static libusb
	[ -e "$WORK/$1/lib/libusb-1.0.a" ] && return
	[ -d "libusb-$USB" ] || curl -sfL "https://github.com/libusb/libusb/releases/download/v$USB/libusb-$USB.tar.bz2" | tar xj
	rm -rf "$1-src"; cp -a "libusb-$USB" "$1-src"
	(cd "$1-src" && ./configure --prefix="$WORK/$1" --enable-static --disable-shared --disable-udev "${@:2}" &&
		make -j"$JOBS" && make install) > "$1.log" 2>&1 || { tail -15 "$1.log"; exit 1; }
}
bld() { # bld <dir> <target or ""> <cmake arguments>
	cmake -S "$SRC" -B "$1" -DCMAKE_BUILD_TYPE=Release -DDEVOURER_DIR="$WORK/devourer" "${@:3}" > "$1.cfg.log" 2>&1 || { tail -15 "$1.cfg.log"; exit 1; }
	cmake --build "$1" -j"$JOBS" ${2:+--target $2} > "$1.log" 2>&1 || { grep -E 'error|Error' "$1.log" | head -20; exit 1; }
}
case "$1" in
arm)
	TC=toolchain.sigmastar-infinity6e
	if [ -z "$OPENIPC_HOST_BIN" ]; then
		[ -d $TC ] || { mkdir $TC; curl -sfL https://github.com/openipc/firmware/releases/download/toolchain/$TC.tgz | tar xz -C $TC --strip-components=1; }
		OPENIPC_HOST_BIN=$WORK/$TC/bin
	fi
	export OPENIPC_HOST_BIN PATH="$PATH:$OPENIPC_HOST_BIN"
	usb usb-arm --host=arm-openipc-linux-gnueabihf; flock -u 9
	export MABUR_GLIBC_STAGING=$WORK/usb-arm PKG_CONFIG_LIBDIR=$WORK/usb-arm/lib/pkgconfig CPATH=$WORK/usb-arm/include
	# every radio off but ours, the RTL8812CU (0bda:c812, devourer's 8822C)
	off=(); for o in JAGUAR1 8814 JAGUAR2_8822B JAGUAR2_8821C JAGUAR3_8822E 8733B KESTREL_8852B KESTREL_8852C; do off+=("-DDEVOURER_$o=OFF"); done
	bld b-arm maburd -DCMAKE_TOOLCHAIN_FILE="$SRC/cmake/arm-openipc.cmake" -DBUILD_SHARED_LIBS=OFF \
		-DMABUR_BUILD_TESTS=OFF -DMABUR_BUILD_LINKBENCH=OFF -DDEVOURER_LOG_MAX_LEVEL=WARN \
		-DMABUR_BOARD=ssc338q_fpv_emax-wyvern-link-alpha -DDEVOURER_JAGUAR3_8822C=ON "${off[@]}"
	"$OPENIPC_HOST_BIN/arm-openipc-linux-gnueabihf-strip" b-arm/drone/maburd -o out/maburd
	ls -l out/maburd ;;
test)
	usb usb; flock -u 9; export PKG_CONFIG_PATH=$WORK/usb/lib/pkgconfig CPATH=$WORK/usb/include
	bld b-air ""
	# ours: IP over the link
	I=$SRC/wyvern/ip; C=$SRC/common
	g++ -std=c++20 -g -O1 -fsanitize=address,undefined -Wall -Wextra -Werror -I"$C/include" "$I/ip_tunnel.cpp" "$I/ip_tunnel_test.cpp" \
		"$C"/src/{rc_proto,siphash,crc16,link_key}.cpp -o out/ip_tunnel_test
	out/ip_tunnel_test
	if [ "$(id -u)" = 0 ]; then bash "$I/ip_tunnel_test.sh" out/ip_tunnel_test
	else echo "NOT TESTED: the tunnel's real interfaces (needs root)"; fi
	# ours: the RTL8812CU's DPK on a pretended chip
	g++ -std=c++20 -g -O1 -fsanitize=address,undefined -Wall -Wextra -Werror -I"$WORK/devourer/src/jaguar3" \
		"$WORK/devourer/src/jaguar3/Dpk8822c.cpp" "$SRC/wyvern/devourer/dpk_test.cpp" -o out/dpk_test
	out/dpk_test | tail -n 1
	# ours: the RTL8812EU's receive gain bound, from devourer's own table
	A="-g -O1 -fsanitize=address,undefined -DDEVOURER_HAVE_JAGUAR3_8822E -I$WORK/devourer/src/jaguar3 -I$WORK/devourer/hal -I$WORK/devourer/hal/phydm/rtl8822e"
	gcc $A -c "$WORK/devourer/hal/phydm/rtl8822e/Hal8822e_PhyTables.c" -o out/agc_tab.o
	g++ -std=c++20 $A "$SRC/wyvern/devourer/agc_bound_test.cpp" "$WORK/devourer/src/jaguar3/PhyTableLoaderJaguar3.cpp" out/agc_tab.o -o out/agc_bound_test
	out/agc_bound_test
	# ours: the camera's settings, and sensor and detector on a pretended camera
	W=$SRC/wyvern; T=$WORK/out/cam; rm -rf "$T"; mkdir -p "$T"; SAN="-g -O1 -fsanitize=address,undefined -Wall -Wextra -Werror"
	g++ -std=c++20 $SAN "$W"/cam/cam.cpp "$W"/cam/cam_test.cpp -o "$T/cam_test"
	V="-DPLATFORM_STAR6E -DHAVE_BACKEND_STAR6E=1 -D_GNU_SOURCE -I$SRC/drone/venc -I$SRC/drone/vendor -I$W/cam -I$W/detect"
	gcc -shared -fPIC -DAS_SYS $V "$W/cam/cam_venc_test.c" -o "$T/libmi_sys.so"
	gcc -shared -fPIC -DAS_PLUGIN $V "$W/cam/cam_venc_test.c" -o "$T/plugin.so"
	for san in address,undefined thread; do
		gcc -g -O1 -fsanitize=$san -Wall -Wextra $V "$W"/cam/cam_venc{_test,}.c "$W"/detect/{detect_host,boxes_out}.c \
			"$SRC/drone/venc/sensor_cal.c" -lpthread -ldl -lm -o "$T/cam_venc_${san%%,*}"
	done
	gcc -g -O1 -fsanitize=address -Wall -Wextra $V -DWITHOUT_S=3 "$W"/cam/cam_venc{_test,}.c "$W"/detect/{detect_host,boxes_out}.c \
		"$SRC/drone/venc/sensor_cal.c" -lpthread -ldl -lm -o "$T/cam_venc_guard"
	"$T/cam_test" | grep -E '^(ok|FAIL)'
	for san in address thread; do
		mkdir -p "$T/$san"
		(cd "$T/$san"; ASAN_OPTIONS=detect_leaks=0 LD_LIBRARY_PATH=$T unshare -rn sh -c 'ip link set lo up; exec setarch -R "$@"' x "$T/cam_venc_$san" "$T/plugin.so" > log 2>&1) &
	done
	(mkdir -p "$T/guard"; cd "$T/guard"; ASAN_OPTIONS=detect_leaks=0 LD_LIBRARY_PATH=$T unshare -rn sh -c 'ip link set lo up; exec setarch -R "$@"' x "$T/cam_venc_guard" "$T/plugin.so" guard > log 2>&1) &
	wait -n && wait -n && wait -n || { tail -n 40 "$T"/*/log; exit 1; }
	grep -hE '^(ok|FAIL)' "$T/address/log"; grep -hE 'guard|a while|asked for' "$T/guard/log"
	# and in mabur's own agent, applier and maburd, as just built
	F="-std=c++20 -O1"
	OBJ=$(find b-air/drone/CMakeFiles/maburd.dir -name '*.o' ! -name main.cpp.o)
	CXX_INC=$(sed -n 's/^CXX_INCLUDES = //p' b-air/drone/CMakeFiles/maburd.dir/flags.make)
	CXX_DEF=$(sed -n 's/^CXX_DEFINES = //p' b-air/drone/CMakeFiles/maburd.dir/flags.make)
	LIBS=$(sed -e 's/.*-o maburd//' b-air/drone/CMakeFiles/maburd.dir/link.txt)
	(cd b-air/drone
	 g++ $F $CXX_DEF $CXX_INC "$W/cam/cam_thread_test.cpp" $(printf "$WORK/%s " $OBJ) $LIBS -o "$T/cam_thread_test" & a=$!
	 g++ $F $CXX_DEF $CXX_INC -I"$SRC/tests" "$W/cam/agent_test.cpp" $LIBS -o "$T/agent_test" & b=$!
	 wait $a && wait $b)
	"$T/agent_test" > "$T/agent.log" && echo "ok    agent: $(tail -n 1 "$T/agent.log"), ours: $(grep -c 'RUN  wyvern' "$T/agent.log")" || { grep FA "$T/agent.log"; exit 1; }
	printf '[radio]\nchannels = [149]\n[venc]\nsize = "1920x1080"\nfps = 90\nbinning = true\nsensor_bin = "/etc/x.bin"\n' > "$T/t.toml"; : > "$T/t.conf"
	"$T/cam_thread_test" "$T/t.toml" "$T/t.conf" 2> "$T/cam_thread.log" || { tail "$T/cam_thread.log"; exit 1; }
	# devourer's own selftests are left out, as upstream does
	ctest --test-dir b-air -j"$JOBS" --output-on-failure -R 'test_|host_e2e' | tail -25 ;;
*) echo "usage: $0 arm|test"; exit 1 ;;
esac
