#!/bin/bash
# The tunnel with real interfaces: a "camera" and a "VRX", each in a network of
# its own, a file copied over TCP both ways, 3 % of the frames lost. Root (it
# makes interfaces, all in namespaces of its own).
#   ip_tunnel_test.sh <ip_tunnel_test>
set -e
T=$(realpath "$1"); W=$(mktemp -d)
cleanup() { kill $(jobs -p) 2>/dev/null || true; ip netns del ipt-cam 2>/dev/null || true; ip netns del ipt-vrx 2>/dev/null || true; rm -rf "$W"; }
trap cleanup EXIT
[ -e /dev/net/tun ] || { mkdir -p /dev/net; mknod /dev/net/tun c 10 200; }
ip netns add ipt-cam; ip netns add ipt-vrx
"$T" 10.5.0.10/10.5.0.1 drone 47801 47802 3 >"$W/cam" & "$T" 10.5.0.1/10.5.0.10 ground 47802 47801 3 >"$W/vrx" &
for i in $(seq 50); do grep -qs up "$W/cam" && grep -qs up "$W/vrx" && break; sleep 0.05; done
cat "$W/cam" "$W/vrx"
# the interface goes into the namespace, and loses its address on the way
move() { ip link set "$1" netns "$2"; ip -n "$2" link set "$1" up; ip -n "$2" addr add "$3" peer "$4" dev "$1"; }
ip -br addr show ipt-drone | grep -q '10.5.0.10 peer 10.5.0.1/32' && ip link show ipt-drone | grep -q 'mtu 1280.*' || { echo "FAIL  the interface's settings"; exit 1; }
echo "ok    the interfaces come up with their addresses"
move ipt-drone ipt-cam 10.5.0.10 10.5.0.1; move ipt-ground ipt-vrx 10.5.0.1 10.5.0.10
ip netns exec ipt-vrx ping -c 20 -i 0.05 -W 1 10.5.0.10 | tail -2 || true
head -c 1000000 /dev/urandom >"$W/file"
copy() { # copy <from> <to> <address of to>
	ip netns exec "$2" python3 -c 'import socket,sys
s=socket.create_server(("",2222)); c,_=s.accept(); f=open(sys.argv[1],"wb")
while b:=c.recv(65536): f.write(b)' "$W/$1.out" & R=$!
	sleep 0.4; local t0=$(date +%s%N)
	ip netns exec "$1" timeout 60 python3 -c 'import socket,sys
s=socket.create_connection((sys.argv[1],2222)); s.sendall(open(sys.argv[2],"rb").read()); s.shutdown(1); s.recv(1)' "$3" "$W/file"
	wait $R; cmp "$W/file" "$W/$1.out"
	echo "ok    1 MB from $1, 3 % lost: $((1000000000 / (($(date +%s%N) - t0) / 1000000 + 1) / 1000)) kB/s"
}
copy ipt-vrx ipt-cam 10.5.0.10; copy ipt-cam ipt-vrx 10.5.0.1
