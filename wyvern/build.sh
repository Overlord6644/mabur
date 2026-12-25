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
[ "$(git -C devourer rev-parse HEAD)" = "$PIN" ] || git -C devourer checkout -q "$PIN"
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
	# devourer's own selftests are left out, as upstream does
	ctest --test-dir b-air -j"$JOBS" --output-on-failure -R 'test_|host_e2e' | tail -25 ;;
*) echo "usage: $0 arm|test"; exit 1 ;;
esac
