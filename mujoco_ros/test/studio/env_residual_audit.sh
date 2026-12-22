#!/usr/bin/env bash
# The C++ MujocoEnv test owner and its test library are gone. Product e2e runs on StudioRosHarness. This gate fails
# loudly if a build file or test source links, includes or names the removed pieces again.
# usage: env_residual_audit.sh <repo root>
set -u
ROOT=${1:-}

if [ -z "$ROOT" ] || [ ! -d "$ROOT" ]; then
	echo "FAIL: missing repo root '$ROOT'"
	exit 1
fi
ROOT=$(cd "$ROOT" && pwd -P)

# Patterns are assembled from fragments so this file does not match itself.
LIB="mujoco_ros_test""_env"
WRAPPER="MujocoEnvTest""Wrapper"
FIXTURE="mujoco_env""_fixture"
HEADER="(mujoco_ros|mujoco_nexus(/ros)?)/mujoco_env""\\.hpp"
SUBDIR="add_subdirectory\\(test""_env\\)"
INCDIR="test""_env/include"
PATTERN="${LIB}|${WRAPPER}|${FIXTURE}|${HEADER}|${SUBDIR}|${INCDIR}"

FAIL=0

if [ -e "$ROOT/mujoco_ros/test""_env" ]; then
	echo "FAIL: the removed test-only library tree $ROOT/mujoco_ros/test""_env exists again"
	FAIL=1
fi

# Build files and sources only. Docs, specs and the changelog may describe the removal.
HITS=$(grep -rnE "$PATTERN" "$ROOT" \
	--exclude-dir=build --exclude-dir=log --exclude-dir=install --exclude-dir=.git --exclude-dir=.codegraph \
	--exclude-dir=.superpowers --exclude-dir=.pytest_cache --exclude-dir=__pycache__ --exclude-dir=specs \
	--exclude-dir=docs \
	--include=CMakeLists.txt --include='*.cmake' --include='*.in' --include='*.cpp' --include='*.hpp' \
	--include='*.h' --include='*.cc' --include='*.py' --include='*.sh' --include='*.yml' --include='*.yaml' \
	--include='package.xml' --include='*.test' --include='*.launch' --include='*.xml' || true)
if [ -n "$HITS" ]; then
	echo "FAIL: build files or sources reference the removed MujocoEnv test owner:"
	echo "$HITS"
	FAIL=1
fi

if [ "$FAIL" -ne 0 ]; then
	exit 1
fi
echo "PASS: no reference to the removed MujocoEnv test owner under $ROOT"
