#!/usr/bin/env bash
# Starts the plain mujoco_server headless for each initial load case and checks the outcome.
# usage: mujoco_server_smoke_test.sh <mujoco_server> <resources_dir> [deadline_s]
set -u
SERVER=$1
RES=$2
DEADLINE=${3:-20}
LOG=$(mktemp)
# Headless has no camera planes, so the host creates no renderer: it must start with no display and no Vulkan driver.
unset DISPLAY WAYLAND_DISPLAY
export VK_ICD_FILENAMES=/nonexistent/no_vulkan_icd.json VK_DRIVER_FILES=/nonexistent/no_vulkan_icd.json
trap 'rm -f "$LOG"' EXIT

fail() {
	echo "FAIL: $1"
	echo "----- server output -----"
	cat "$LOG"
	exit 1
}

# Runs the server with the given args; requires "ready" in its output, then a clean SIGINT exit.
expect_ready() {
	"$SERVER" --gfx=opengl_headless "$@" >"$LOG" 2>&1 &
	local pid=$!
	for _ in $(seq 1 "$((DEADLINE * 10))"); do
		grep -q 'ready' "$LOG" && break
		kill -0 "$pid" 2>/dev/null || { wait "$pid"; fail "[$*] exited early with status $?"; }
		sleep 0.1
	done
	grep -q 'ready' "$LOG" || { kill -9 "$pid" 2>/dev/null; fail "[$*] not ready within ${DEADLINE}s"; }
	grep -q 'FEngine' "$LOG" && { kill -9 "$pid" 2>/dev/null; fail "[$*] started Filament although headless needs no render backend"; }
	kill -INT "$pid"
	for _ in $(seq 1 "$((DEADLINE * 10))"); do
		if ! kill -0 "$pid" 2>/dev/null; then
			wait "$pid"
			[ $? -eq 0 ] || fail "[$*] non-zero exit after SIGINT"
			return 0
		fi
		sleep 0.1
	done
	kill -9 "$pid" 2>/dev/null
	fail "[$*] ignored SIGINT"
}

# Runs the server with the given args; requires a non-zero exit mentioning `needle`, and never "ready".
expect_failure() {
	local needle=$1
	shift
	timeout "$DEADLINE" "$SERVER" --gfx=opengl_headless "$@" >"$LOG" 2>&1
	local status=$?
	[ "$status" -ne 0 ] && [ "$status" -ne 124 ] || fail "[$*] expected a startup failure, got status $status"
	grep -q 'ready' "$LOG" && fail "[$*] reported ready despite failing"
	grep -q "$needle" "$LOG" || fail "[$*] failure output lacks '$needle'"
}

# Requires `needle` in the output of the last run.
expect_logged() {
	grep -qF -- "$1" "$LOG" || fail "output lacks '$1'"
}

# Studio persists an ini file under HOME; a stale HOME must not matter for any case.
expect_ready                                                                       # empty scene
expect_logged "sim_time_rewind disabled"
expect_ready --model_file="$RES/minimal_world.xml"                                 # file load
expect_ready --urdf="$RES/two_link_robot.urdf" --base_mode=fixed                   # bundle + default_world
expect_ready --urdf="$RES/two_link_robot.urdf" --base_mode=fixed \
	--model_file="$RES/minimal_world.xml"                                          # bundle + world
expect_ready --sim_time_rewind --model_file="$RES/minimal_world.xml"               # rewind enabled
expect_logged "WARN: sim_time_rewind enabled"
expect_failure "unexpected argument" --sim_time_rewind=true                        # the flag takes no value
expect_failure "does_not_exist" --model_file="$RES/does_not_exist.xml"             # Studio load failure
expect_failure "does_not_exist" --urdf="$RES/does_not_exist.urdf"                  # convert failure
echo PASS
