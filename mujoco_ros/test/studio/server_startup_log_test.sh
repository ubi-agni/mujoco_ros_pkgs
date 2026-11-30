#!/usr/bin/env bash
# Start mujoco_server, require "ready" and an expected startup line, then stop it with SIGINT.
# usage: server_startup_log_test.sh <ros_version> <mujoco_server> <expected line> <key:=value>...
set -u
ROS_VER=$1
NODE=$2
EXPECTED=$3
shift 3
DEADLINE=30

source "$(dirname "$0")/server_test_env.sh"
server_command "$ROS_VER" "$NODE" headless:=true no_render:=true "$@"
LOG=$(mktemp)
trap 'rm -f "$LOG"; [ -n "${PID:-}" ] && kill -9 "$PID" 2>/dev/null; [ -n "${MASTER_PID:-}" ] && kill "$MASTER_PID" 2>/dev/null' EXIT
"${SERVER_CMD[@]}" >"$LOG" 2>&1 &
PID=$!

fail() {
	echo "FAIL: $1"
	cat "$LOG"
	exit 1
}

for _ in $(seq 1 "$((DEADLINE * 10))"); do
	grep -qF "[mujoco_server] ready" "$LOG" && break
	kill -0 "$PID" 2>/dev/null || fail "exited before ready"
	sleep 0.1
done
grep -qF "[mujoco_server] ready" "$LOG" || fail "not ready within ${DEADLINE}s"
grep -qF -- "$EXPECTED" "$LOG" || fail "missing '$EXPECTED'"

kill -INT "$PID"
for _ in $(seq 1 "$((DEADLINE * 10))"); do
	if ! kill -0 "$PID" 2>/dev/null; then
		PID=""
		echo "PASS: logged '$EXPECTED'"
		exit 0
	fi
	sleep 0.1
done
fail "ignored SIGINT"
