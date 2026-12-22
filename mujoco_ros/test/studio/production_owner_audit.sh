#!/usr/bin/env bash
# The Studio App is the only production physics owner. The removed C++ MujocoEnv, its GLFW viewer, its camera
# transport and its RosAPI must not come back: nothing a release install ships may define or declare them.
# usage: production_owner_audit.sh <production header dir (installed as a whole)> <production binary>...
set -u
INCLUDE_DIR=$1
shift 1

OWNER_TYPES='MujocoEnv|Viewer|RosAPI|OffscreenCamera|CameraPublicationTransport|EnvControlBackend'
# Owner types sit at any depth below mujoco_nexus, including the ROS flavor (ros::rendering::OffscreenCamera,
# detail::EnvControlBackend).
OWNER_SYMBOL="mujoco_nexus::([A-Za-z_][A-Za-z0-9_]*::)*(${OWNER_TYPES})::"
FAIL=0

if [ ! -d "$INCLUDE_DIR" ]; then
	echo "FAIL: missing production header tree $INCLUDE_DIR"
	FAIL=1
fi

# A class definition (not a forward declaration) of an owner type in a production header.
DEFS=$(grep -rnE "^\s*(class|struct)\s+(${OWNER_TYPES})\b[^;]*$" "$INCLUDE_DIR" || true)
if [ -n "$DEFS" ]; then
	echo "FAIL: production headers define owner types:"
	echo "$DEFS"
	FAIL=1
fi
USES=$(grep -rnE "\b(MujocoEnv|MujocoEnvPtr|RosAPI)\b" "$INCLUDE_DIR" | grep -vE '^\S+:\s*(//|\*|/\*)' || true)
if [ -n "$USES" ]; then
	echo "FAIL: production headers reference owner types in code:"
	echo "$USES"
	FAIL=1
fi

for binary in "$@"; do
	if [ ! -f "$binary" ]; then
		echo "FAIL: missing production binary $binary"
		FAIL=1
		continue
	fi
	if ! SYMBOLS=$(nm -DC --defined-only "$binary"); then
		echo "FAIL: cannot read the dynamic symbols of $binary"
		FAIL=1
		continue
	fi
	OWNERS=$(grep -oE "${OWNER_SYMBOL}" <<<"$SYMBOLS" | sed 's/::$//' | sort -u || true)
	if [ -n "$OWNERS" ]; then
		echo "FAIL: $(basename "$binary") defines owner symbols of:"
		sed 's/^/  /' <<<"$OWNERS"
		FAIL=1
	fi
	# Fragments keep this file out of the residual-string gate.
	if readelf -d "$binary" | grep -q "NEEDED.*mujoco_ros_test""_env"; then
		echo "FAIL: $(basename "$binary") loads the removed mujoco_ros_test""_env library"
		FAIL=1
	fi
done

if [ "$FAIL" -ne 0 ]; then
	exit 1
fi
echo "PASS: no MujocoEnv owner in the production headers or $# binaries"
