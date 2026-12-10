#!/usr/bin/env bash
# The residual audit must pass a clean tree and fail, naming the file, on every removed MujocoEnv test-owner string.
# usage: env_residual_audit_selftest.sh <env_residual_audit.sh>
set -u
AUDIT=$1

WORK=$(mktemp -d)
trap 'rm -rf "$WORK"' EXIT
FAIL=0

mkdir -p "$WORK/clean/mujoco_ros/test" "$WORK/clean/docs"
echo 'target_link_libraries(t mujoco_ros_studio_test_support)' >"$WORK/clean/mujoco_ros/test/CMakeLists.txt"
# Docs may describe the removal; only build files and sources are gated.
echo 'removed library mujoco_ros_test''_env' >"$WORK/clean/docs/note.md"
if ! bash "$AUDIT" "$WORK/clean" >"$WORK/clean.out" 2>&1; then
	echo "SELFTEST FAIL: the audit rejected a clean tree"
	cat "$WORK/clean.out"
	FAIL=1
fi

if bash "$AUDIT" "$WORK/does-not-exist" >/dev/null 2>&1; then
	echo "SELFTEST FAIL: the audit passed a missing root"
	FAIL=1
fi

N=0
check_hit() {
	local name=$1 line=$2
	N=$((N + 1))
	local dir="$WORK/dirty$N"
	mkdir -p "$dir/mujoco_ros/test"
	printf '%s\n' "$line" >"$dir/mujoco_ros/test/$name"
	local out
	out=$(bash "$AUDIT" "$dir" 2>&1)
	local status=$?
	if [ "$status" -eq 0 ]; then
		echo "SELFTEST FAIL: the audit passed '$line' in $name"
		FAIL=1
	elif ! grep -qF "$name" <<<"$out"; then
		echo "SELFTEST FAIL: the audit did not name $name for '$line'"
		FAIL=1
	fi
}

check_hit CMakeLists.txt 'target_link_libraries(t mujoco_ros_test''_env)'
check_hit CMakeLists.txt 'add_subdirectory(test''_env)'
check_hit CMakeLists.txt 'include_directories(${PROJECT_SOURCE_DIR}/test''_env/include)'
check_hit uses_wrapper.cpp 'MujocoEnvTest''Wrapper env;'
check_hit uses_fixture.cpp '#include <mujoco_ros_testing_utils/mujoco_env''_fixture.hpp>'
check_hit uses_header.hpp '#include <mujoco_ros/mujoco_env''.hpp>'
check_hit uses_ros_header.hpp '#include <mujoco_nexus/ros/mujoco_env''.hpp>'
check_hit uses_core_header.hpp '#include <mujoco_nexus/mujoco_env''.hpp>'
check_hit rostest.test '<test pkg="x" test-name="t" args="mujoco_ros_test''_env"/>'
check_hit scene.launch '<node pkg="x" name="mujoco_ros_test''_env"/>'
check_hit scene.xml '<!-- mujoco_ros_test''_env -->'
check_hit extras.cmake 'add_library(mujoco_ros::mujoco_ros_test''_env SHARED IMPORTED)'

N=$((N + 1))
mkdir -p "$WORK/dirty$N/mujoco_ros/test""_env"
if bash "$AUDIT" "$WORK/dirty$N" >/dev/null 2>&1; then
	echo "SELFTEST FAIL: the audit passed a tree with the removed library directory"
	FAIL=1
fi

exit "$FAIL"
