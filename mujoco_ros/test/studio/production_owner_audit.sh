#!/usr/bin/env bash
# The Studio App is the only production physics owner. MujocoEnv, the legacy GLFW viewer, the MujocoEnv camera
# transport and RosAPI live in the test-only mujoco_ros_test_env library; nothing a release install ships may
# define, declare or load them.
# usage: production_owner_audit.sh <include/mujoco_ros source dir (installed as a whole)>
#                                  <test_env/include/mujoco_ros> <production binary>...
set -u
INCLUDE_DIR=$1
TEST_ENV_INCLUDE_DIR=$2
shift 2

OWNER_TYPES='MujocoEnv|Viewer|RosAPI|OffscreenCamera|CameraPublicationTransport|EnvControlBackend'
# Owner types sit at any depth below mujoco_ros (rendering::OffscreenCamera, detail::EnvControlBackend).
OWNER_SYMBOL="mujoco_ros::([A-Za-z_][A-Za-z0-9_]*::)*(${OWNER_TYPES})::"
FAIL=0

if [ ! -d "$TEST_ENV_INCLUDE_DIR" ]; then
	echo "FAIL: missing test-env header tree $TEST_ENV_INCLUDE_DIR"
	FAIL=1
else
	while IFS= read -r header; do
		if [ -e "$INCLUDE_DIR/$header" ]; then
			echo "FAIL: production header tree ships the test-only $header"
			FAIL=1
		fi
	done < <(cd "$TEST_ENV_INCLUDE_DIR" && find . -type f | sed 's|^\./||')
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
	if readelf -d "$binary" | grep -q 'NEEDED.*mujoco_ros_test_env'; then
		echo "FAIL: $(basename "$binary") loads the test-only mujoco_ros_test_env library"
		FAIL=1
	fi
done

if [ "$FAIL" -ne 0 ]; then
	exit 1
fi
echo "PASS: no MujocoEnv owner in the production headers or $# binaries"
