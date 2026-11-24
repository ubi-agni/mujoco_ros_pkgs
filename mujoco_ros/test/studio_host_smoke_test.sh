#!/usr/bin/env bash
# Launch the Studio host headless behind ROS 1 and ROS 2 arguments, wait until it has loaded the
# model and used the sim control port on the physics thread, then require a clean SIGINT exit.
# usage: studio_host_smoke_test.sh <mujoco_studio_host> <modelfile> [deadline_s]
set -u
HOST=$1
MODEL=$2
DEADLINE=${3:-20}
LOG=$(mktemp)
trap 'rm -f "$LOG"' EXIT

fail() {
	echo "FAIL: $1"
	echo "----- host output -----"
	cat "$LOG"
	exit 1
}

"$HOST" --ros-args -r __node:=studio_host_smoke -p use_sim_time:=true -- \
	__name:=studio_host_smoke --gfx=opengl_headless "$MODEL" >"$LOG" 2>&1 &
PID=$!

for _ in $(seq 1 "$((DEADLINE * 10))"); do
	if grep -q 'model loaded' "$LOG" && grep -q 'sim control port in use' "$LOG"; then
		break
	fi
	if ! kill -0 "$PID" 2>/dev/null; then
		wait "$PID"
		fail "host exited early with status $?"
	fi
	sleep 0.1
done
grep -q 'sim control port in use' "$LOG" || { kill -9 "$PID" 2>/dev/null; fail "no port use within ${DEADLINE}s"; }

kill -INT "$PID"
for _ in $(seq 1 "$((DEADLINE * 10))"); do
	if ! kill -0 "$PID" 2>/dev/null; then
		wait "$PID"
		STATUS=$?
		[ "$STATUS" -eq 0 ] || fail "host exited with status $STATUS after SIGINT"
		echo "PASS"
		exit 0
	fi
	sleep 0.1
done
kill -9 "$PID" 2>/dev/null
fail "host ignored SIGINT for ${DEADLINE}s"
