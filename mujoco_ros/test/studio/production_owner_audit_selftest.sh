#!/usr/bin/env bash
# The owner audit must see every owner type, including those in nested namespaces. Run it against the test-only
# library, which defines all of them: it has to fail and name each one.
# usage: production_owner_audit_selftest.sh <production_owner_audit.sh> <test-env include/mujoco_ros> <owner library>
set -u
AUDIT=$1
TEST_ENV_INCLUDE_DIR=$2
OWNER_LIB=$3

EMPTY_INCLUDE_DIR=$(mktemp -d)
trap 'rm -rf "$EMPTY_INCLUDE_DIR"' EXIT

OUT=$(bash "$AUDIT" "$EMPTY_INCLUDE_DIR" "$TEST_ENV_INCLUDE_DIR" "$OWNER_LIB" 2>&1)
STATUS=$?
echo "$OUT"

FAIL=0
if [ "$STATUS" -eq 0 ]; then
	echo "SELFTEST FAIL: the audit passed a library that defines every owner type"
	FAIL=1
fi
for owner in mujoco_ros::MujocoEnv mujoco_ros::Viewer mujoco_ros::RosAPI mujoco_ros::CameraPublicationTransport \
	mujoco_ros::rendering::OffscreenCamera mujoco_ros::detail::EnvControlBackend; do
	if ! grep -qxF "  $owner" <<<"$OUT"; then
		echo "SELFTEST FAIL: the audit did not report $owner"
		FAIL=1
	fi
done
exit "$FAIL"
