#!/usr/bin/env bash
# --num_steps runs that many steps of the paused simulation and ends the server on its own; --num_steps with
# --unpause and a bad --realtime fail the start.
# usage: num_steps_test.sh <mujoco_nexus_dds_server> <model_file> [deadline_s]
set -u
SERVER=$1
MODEL=$2
DEADLINE=${3:-60}
LOG=$(mktemp)
unset DISPLAY WAYLAND_DISPLAY
export VK_ICD_FILENAMES=/nonexistent/no_vulkan_icd.json VK_DRIVER_FILES=/nonexistent/no_vulkan_icd.json
trap 'rm -f "$LOG"' EXIT

fail() {
	echo "FAIL: $1"
	echo "----- server output -----"
	cat "$LOG"
	exit 1
}

domain=$((150 + $$ % 50))
"$SERVER" --headless --domain_id=$domain --sim_name=steps_$$ --realtime=-1 --num_steps=3 "$MODEL" >"$LOG" 2>&1 &
pid=$!
for _ in $(seq 1 "$((DEADLINE * 10))"); do
	if ! kill -0 "$pid" 2>/dev/null; then
		wait "$pid"
		rc=$?
		[ "$rc" -eq 0 ] || fail "exit status $rc after the steps"
		break
	fi
	sleep 0.1
done
if kill -0 "$pid" 2>/dev/null; then
	kill -9 "$pid" 2>/dev/null
	fail "still running ${DEADLINE}s after --num_steps=3"
fi

"$SERVER" --headless --domain_id=$domain --num_steps=3 --unpause "$MODEL" >"$LOG" 2>&1
[ $? -ne 0 ] && grep -q 'cannot be combined with unpause' "$LOG" || fail "--num_steps with --unpause was not refused"
"$SERVER" --headless --domain_id=$domain --num_steps=0 "$MODEL" >"$LOG" 2>&1
[ $? -eq 2 ] || fail "--num_steps=0 was accepted"
"$SERVER" --headless --domain_id=$domain --realtime=fast "$MODEL" >"$LOG" 2>&1
[ $? -eq 2 ] || fail "--realtime=fast was accepted"
echo "PASS: ended after the steps and refused the bad combinations"
