#!/usr/bin/env bash
# Start the unpaused mujoco_server, send a signal and require a clean exit within a deadline.
# usage: signal_exit_test.sh <ros_version> <mujoco_server> <modelfile> <INT|TERM> [deadline_s]
set -u
ROS_VER=$1
NODE=$2
MODEL=$3
SIG=$4
DEADLINE=${5:-10}

source "$(dirname "$0")/server_test_env.sh"
server_command "$ROS_VER" "$NODE" headless:=true no_render:=true unpause:=true modelfile:="$MODEL"
"${SERVER_CMD[@]}" >/dev/null 2>&1 &
PID=$!
sleep 4
if ! kill -0 "$PID" 2>/dev/null; then
	echo "FAIL: mujoco_server died before the signal was sent"
	exit 1
fi

kill -"$SIG" "$PID"
for _ in $(seq 1 "$DEADLINE"); do
	if ! kill -0 "$PID" 2>/dev/null; then
		wait "$PID"
		echo "PASS: SIG$SIG exit"
		exit 0
	fi
	sleep 1
done

echo "FAIL: mujoco_server ignored SIG$SIG for ${DEADLINE}s"
kill -9 "$PID" 2>/dev/null
exit 1
