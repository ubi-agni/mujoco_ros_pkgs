#!/usr/bin/env bash
# Interop: the standalone FastDDS client (no ROS, no mujoco_nexus) queries a running mujoco_nexus_dds_server.
# usage: interop_client_test.sh <mujoco_nexus_dds_server> <mujoco_nexus_dds_client> <model_file> [deadline_s]
set -u
SERVER=$1
CLIENT=$2
MODEL=$3
DEADLINE=${4:-30}
DOMAIN=$((200 + $$ % 30))
NAME=interop_$$
LOG=$(mktemp)
OUT=$(mktemp)
pid=
cleanup() {
	[ -n "$pid" ] && kill -9 "$pid" 2>/dev/null
	rm -f "$LOG" "$OUT"
}
trap cleanup EXIT

fail() {
	echo "FAIL: $1"
	echo "----- client output -----"
	cat "$OUT"
	echo "----- server output -----"
	cat "$LOG"
	exit 1
}

# A client that needs the simulation libraries is not standalone.
if ldd "$CLIENT" | grep -Eq 'mujoco_nexus|mujoco_studio|libmujoco|rmw|fastrtps|librcl'; then
	ldd "$CLIENT"
	fail "$CLIENT links more than plain FastDDS"
fi

"$SERVER" --headless --domain_id=$DOMAIN --sim_name=$NAME "$MODEL" >"$LOG" 2>&1 &
pid=$!
for _ in $(seq 1 "$((DEADLINE * 10))"); do
	grep -q 'serving the Control API' "$LOG" && break
	kill -0 "$pid" 2>/dev/null || fail "the server exited early"
	sleep 0.1
done
grep -q 'serving the Control API' "$LOG" || fail "the server is not serving within ${DEADLINE}s"

"$CLIENT" --domain_id=$DOMAIN --sim_name=$NAME --timeout_s=10 get_sim_info >"$OUT" 2>&1
rc=$?
[ "$rc" -eq 0 ] || fail "the client exited with status $rc"
grep -q '^model_valid: true$' "$OUT" || fail "no valid model in the reply"
grep -q '^paused: true$' "$OUT" || fail "the server starts paused, the reply says otherwise"
grep -q "^model_path: .*$(basename "$MODEL")$" "$OUT" || fail "the reply names another model"

# No server on the namespace: the client must time out, not hang.
"$CLIENT" --domain_id=$DOMAIN --sim_name=nobody_$$ --timeout_s=1 get_sim_info >"$OUT" 2>&1
rc=$?
[ "$rc" -eq 1 ] || fail "a missing server gave status $rc, not 1"

kill -INT "$pid"
for _ in $(seq 1 "$((DEADLINE * 10))"); do
	if ! kill -0 "$pid" 2>/dev/null; then
		wait "$pid"
		rc=$?
		pid=
		[ "$rc" -eq 0 ] || fail "the server exit status was $rc after SIGINT"
		echo "PASS: the standalone client read the sim info"
		exit 0
	fi
	sleep 0.1
done
fail "the server ignored SIGINT"
