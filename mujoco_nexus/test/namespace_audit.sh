#!/usr/bin/env bash
# C++ lives under namespace mujoco_nexus (Core, Studio host, Handle*) and mujoco_nexus::ros (the ROS flavor in package
# mujoco_ros and its plugins). Include roots are mujoco_nexus/... and mujoco_nexus/ros/.... This gate fails loudly
# when a source, header or plugin description still uses the old mujoco_ros namespace or include root, when the
# Core reaches into the ROS flavor, or when a middleware-neutral Core header carries "ros" in its path.
# usage: namespace_audit.sh <repo root>
set -u
ROOT=${1:-}

if [ -z "$ROOT" ] || [ ! -d "$ROOT" ]; then
	echo "FAIL: missing repo root '$ROOT'"
	exit 1
fi
ROOT=$(cd "$ROOT" && pwd -P)

PACKAGES="mujoco_nexus mujoco_ros mujoco_ros_sensors mujoco_ros_control mujoco_ros_laser mujoco_ros_mocap
mujoco_ros_testing_utils mujoco_nexus_sim mujoco_nexus_dds"
# Patterns are assembled from fragments so this file does not match itself.
OLD="mujoco""_ros"
FAIL=0

DIRS=""
for pkg in $PACKAGES; do
	if [ ! -d "$ROOT/$pkg" ]; then
		echo "FAIL: package directory $ROOT/$pkg is missing"
		FAIL=1
		continue
	fi
	DIRS="$DIRS $ROOT/$pkg"
done

scan() {
	# -R: free/DDS overlay workspaces symlink packages into src/; -r skips those trees.
	# shellcheck disable=SC2086
	grep -RnE "$1" $DIRS --exclude-dir=third_party --exclude-dir=build --exclude-dir=__pycache__ "${@:2}" || true
}
CXX_INCLUDES=(--include='*.cpp' --include='*.hpp' --include='*.h' --include='*.cc' --include='*.hpp.in'
	--include='*.h.in')

# shellcheck disable=SC2086
COUNT=$(find -L $DIRS -path '*/third_party' -prune -o -type f \( -name '*.cpp' -o -name '*.hpp' -o -name '*.h' \
	-o -name '*.cc' \) -print | wc -l)
if [ "$COUNT" -lt 100 ]; then
	echo "FAIL: scanned only $COUNT C++ files under $ROOT; the package list or root is wrong"
	FAIL=1
fi

HITS=$(scan "\\bnamespace ${OLD}\\b" "${CXX_INCLUDES[@]}")
if [ -n "$HITS" ]; then
	echo "FAIL: namespace ${OLD} is gone; use mujoco_nexus (Core, host) or mujoco_nexus::ros (ROS flavor):"
	echo "$HITS"
	FAIL=1
fi

# Plugin descriptions name the C++ types pluginlib loads.
HITS=$(scan "\\b${OLD}::" "${CXX_INCLUDES[@]}" --include='*.xml')
if [ -n "$HITS" ]; then
	echo "FAIL: qualified ${OLD}:: names remain:"
	echo "$HITS"
	FAIL=1
fi

# Audit scripts grep binaries and sources for C++ names. CMake exported targets keep the ${OLD}:: prefix.
HITS=$(scan "\\b${OLD}::" --include='*.sh' | grep -vE "\\b${OLD}::${OLD}_" || true)
if [ -n "$HITS" ]; then
	echo "FAIL: scripts still look for ${OLD}:: C++ names:"
	echo "$HITS"
	FAIL=1
fi

# ROS 1 dynamic_reconfigure generates <package>/<Name>Config.h from the package name.
HITS=$(scan "#[[:space:]]*include[[:space:]]*[<\"]${OLD}/" "${CXX_INCLUDES[@]}" |
	grep -vE "[<\"]${OLD}/[A-Za-z]+Config\\.h[>\"]" || true)
if [ -n "$HITS" ]; then
	echo "FAIL: includes still use the ${OLD}/ root; use mujoco_nexus/ or mujoco_nexus/ros/:"
	echo "$HITS"
	FAIL=1
fi

for dir in "$ROOT/mujoco_nexus/include/${OLD}" "$ROOT/mujoco_ros/include/${OLD}"; do
	if [ -e "$dir" ]; then
		echo "FAIL: header root $dir still exists"
		FAIL=1
	fi
done
if [ -e "$ROOT/mujoco_nexus/include/mujoco_nexus/ros" ]; then
	echo "FAIL: the ROS flavor headers belong to package mujoco_ros, not $ROOT/mujoco_nexus/include/mujoco_nexus/ros"
	FAIL=1
fi

# The Core never depends on a middleware flavor.
HITS=$(grep -rnE "#[[:space:]]*include[[:space:]]*[<\"]mujoco_nexus/ros/|namespace mujoco_nexus::ros\\b" \
	"$ROOT/mujoco_nexus" --exclude-dir=third_party "${CXX_INCLUDES[@]}" || true)
if [ -n "$HITS" ]; then
	echo "FAIL: mujoco_nexus reaches into the ROS flavor:"
	echo "$HITS"
	FAIL=1
fi

if [ -d "$ROOT/mujoco_nexus/include/mujoco_nexus" ]; then
	HITS=$(cd "$ROOT/mujoco_nexus/include/mujoco_nexus" && find . | sed 's|^\./||' | grep -E '(^|/|_)ros(_|/|\.|$)')
	if [ -n "$HITS" ]; then
		echo "FAIL: middleware-neutral Core headers carry 'ros' in their path:"
		echo "$HITS"
		FAIL=1
	fi
else
	echo "FAIL: Core header root $ROOT/mujoco_nexus/include/mujoco_nexus is missing"
	FAIL=1
fi

if [ "$FAIL" -ne 0 ]; then
	exit 1
fi
echo "PASS: $COUNT C++ files use the mujoco_nexus and mujoco_nexus::ros namespaces and include roots"
