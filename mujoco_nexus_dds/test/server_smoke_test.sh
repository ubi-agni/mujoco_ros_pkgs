#!/usr/bin/env bash
# Starts mujoco_nexus_dds_server headless, requires it to serve the Control API, then a clean SIGINT exit.
# usage: server_smoke_test.sh <mujoco_nexus_dds_server> <model_file> [deadline_s]
set -u
SERVER=$1
MODEL=$2
DEADLINE=${3:-30}
LOG=$(mktemp)
# DDS has no camera planes, so headless creates no renderer: it must start with no display and no Vulkan driver.
unset DISPLAY WAYLAND_DISPLAY
export VK_ICD_FILENAMES=/nonexistent/no_vulkan_icd.json VK_DRIVER_FILES=/nonexistent/no_vulkan_icd.json
trap 'rm -f "$LOG"' EXIT

fail() {
	echo "FAIL: $1"
	echo "----- server output -----"
	cat "$LOG"
	exit 1
}

"$SERVER" --headless --domain_id=$((150 + $$ % 50)) --sim_name=smoke_$$ "$MODEL" >"$LOG" 2>&1 &
pid=$!
for _ in $(seq 1 "$((DEADLINE * 10))"); do
	grep -q 'serving the Control API' "$LOG" && break
	kill -0 "$pid" 2>/dev/null || { wait "$pid"; fail "exited early with status $?"; }
	sleep 0.1
done
grep -q 'serving the Control API on domain [0-9]* under mujoco/smoke_[0-9]*/' "$LOG" ||
	{ kill -9 "$pid" 2>/dev/null; fail "not serving within ${DEADLINE}s"; }
grep -q 'FEngine' "$LOG" && { kill -9 "$pid" 2>/dev/null; fail "started Filament although headless needs no render backend"; }
kill -INT "$pid"
for _ in $(seq 1 "$((DEADLINE * 10))"); do
	if ! kill -0 "$pid" 2>/dev/null; then
		wait "$pid"
		rc=$?
		[ "$rc" -eq 0 ] || fail "exit status $rc after SIGINT"
		echo "PASS: served and exited cleanly"
		exit 0
	fi
	sleep 0.1
done
kill -9 "$pid" 2>/dev/null
fail "ignored SIGINT"
