#!/usr/bin/env bash
# Fails when a DDS flavor binary needs ROS FastRTPS / rmw_fastrtps, or loads FastDDS / FastCDR from anywhere but the
# plain FastDDS 3 build: the two FastDDS builds must never share a process.
# usage: check_no_ros_fastrtps.sh <plain fastdds lib dir> <binary>...
set -u
FASTDDS_LIB_DIR=$(realpath "$1")
shift
status=0

fail() {
	echo "FAIL: $1"
	status=1
}

for binary in "$@"; do
	if [ ! -f "$binary" ]; then
		fail "$binary was not built"
		continue
	fi
	needed=$(readelf -d "$binary" | grep NEEDED)
	if grep -Ei 'fastrtps|rmw' <<<"$needed"; then
		fail "$binary links ROS FastRTPS / rmw directly"
	fi
	# Resolved in the environment the tests run in, which may have a ROS install on LD_LIBRARY_PATH.
	resolved=$(ldd "$binary")
	if grep -Ei 'fastrtps|rmw' <<<"$resolved"; then
		fail "$binary loads ROS FastRTPS / rmw"
	fi
	grep -q 'libfastdds\.so' <<<"$resolved" || fail "$binary does not load FastDDS"
	while read -r library path; do
		[ "$(dirname "$(realpath "$path")")" = "$FASTDDS_LIB_DIR" ] ||
			fail "$binary loads $library from $path, not from $FASTDDS_LIB_DIR"
	done < <(awk '/lib(fastdds|fastcdr)\.so/ { print $1, $3 }' <<<"$resolved")
done

[ "$status" -eq 0 ] && echo "PASS: no ROS FastRTPS / rmw; FastDDS and FastCDR from $FASTDDS_LIB_DIR"
exit "$status"
