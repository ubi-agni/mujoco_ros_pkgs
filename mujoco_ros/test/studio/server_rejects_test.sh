#!/usr/bin/env bash
# Start mujoco_server with a configuration it must refuse: it has to exit non-zero, never print "ready",
# and name the reason.
# usage: server_rejects_test.sh <ros_version> <mujoco_server> <expected message> <key:=value>...
set -u
ROS_VER=$1
NODE=$2
EXPECTED=$3
shift 3

source "$(dirname "$0")/server_test_env.sh"
server_command "$ROS_VER" "$NODE" headless:=true no_render:=true "$@"
LOG=$(mktemp)
trap 'rm -f "$LOG"; [ -n "${MASTER_PID:-}" ] && kill "$MASTER_PID" 2>/dev/null' EXIT
timeout 30 "${SERVER_CMD[@]}" >"$LOG" 2>&1
RC=$?

FAIL=""
[ "$RC" -eq 0 ] && FAIL="exited 0"
[ "$RC" -eq 124 ] && FAIL="still running after 30s"
grep -qF "[mujoco_server] ready" "$LOG" && FAIL="${FAIL:+$FAIL; }printed ready"
grep -qF -- "$EXPECTED" "$LOG" || FAIL="${FAIL:+$FAIL; }missing '$EXPECTED'"
if [ -n "$FAIL" ]; then
	echo "FAIL: $FAIL (exit $RC)"
	cat "$LOG"
	exit 1
fi
echo "PASS: rejected with exit $RC"
