#!/usr/bin/env bash
# Stage 0 of the ROS 2 CI: build and test the ROS-free core (mujoco_studio + mujoco_nexus) once per cell.
#
# Runs inside the CI image with --entrypoint bash, so the ROS distribution is NOT sourced: the build proves the
# core needs no ROS. The install space is then wrapped in an underlay (ROS + core) that the flavor jobs hand to
# industrial_ci as UNDERLAY, so they do not rebuild the core.
#
# Layout (the install prefix is baked into the binaries, so every job must mount it at the same path):
#   /root/core_ws/src/mujoco_ros_pkgs   the checkout (bind mount)
#   /root/core_ws/{build,install}       outputs, packed by the workflow
#   /root/core_ws/underlay/setup.bash   sources ROS, then the core install
#
# Inputs (env): MUJOCO_DIR, CORE_MUJOCO_VERSION (the matching pip `mujoco` wheel for the Python tests), CORE_BUILD_TYPE, CORE_CXX_FLAGS, CORE_GUI and CORE_OFFSCREEN (ON|OFF), CORE_CCOV (true|false).
set -euo pipefail

WS=/root/core_ws
: "${MUJOCO_DIR:?}" "${CORE_MUJOCO_VERSION:?}" "${CORE_BUILD_TYPE:?}" "${CORE_GUI:?}" "${CORE_OFFSCREEN:?}" "${CORE_CCOV:?}"

if [[ -n "${AMENT_PREFIX_PATH:-}" || -n "${CMAKE_PREFIX_PATH:-}" ]]; then
  echo "the core stage must run without a sourced ROS environment" >&2
  exit 1
fi

if ! command -v Xvfb >/dev/null; then
  apt-get -q update && DEBIAN_FRONTEND=noninteractive apt-get -q install -y xvfb
fi
export DISPLAY=:99
Xvfb "$DISPLAY" -screen 0 1280x1024x24 &
for _ in $(seq 100); do [[ -S /tmp/.X11-unix/X99 ]] && break; sleep 0.1; done
[[ -S /tmp/.X11-unix/X99 ]] || { echo "Xvfb failed to start" >&2; exit 1; }

# The ROS-free Python module (BUILD_PYTHON_BINDINGS) needs pybind11, the Python headers, numpy and the mujoco wheel.
# Missing packages must fail the stage, never skip the module silently.
apt-get -q update && DEBIAN_FRONTEND=noninteractive apt-get -q install -y \
  python3-dev python3-numpy python3-pip pybind11-dev
python3 -m pip install --break-system-packages "mujoco==${CORE_MUJOCO_VERSION}"

export LD_LIBRARY_PATH="${MUJOCO_DIR}/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
cd "$WS"

# Real copy install (no --symlink-install): the install space is shipped to other jobs.
colcon build --packages-select mujoco_studio mujoco_nexus \
  --base-paths src --build-base build --install-base install \
  --event-handlers console_cohesion+ \
  --cmake-args "-DCMAKE_BUILD_TYPE=${CORE_BUILD_TYPE}" "-DCMAKE_CXX_FLAGS=${CORE_CXX_FLAGS:-}" \
  "-DWITH_GUI=${CORE_GUI}" "-DOFFSCREEN=${CORE_OFFSCREEN}" -DBUILD_TESTING=ON \
  -DBUILD_PYTHON_BINDINGS=ON

# The point of the plain-CMake core: nothing in it may link ROS.
# That includes the Python extension.
python_ext=(install/mujoco_nexus/lib/python*/site-packages/_mujoco_nexus*.so)
[[ -e "${python_ext[0]}" ]] || { echo "the _mujoco_nexus extension was not built" >&2; exit 1; }
for lib in install/mujoco_nexus/lib/*.so "${python_ext[@]}"; do
  if ldd "$lib" | grep -Ei 'ament|rclcpp|roslib|/opt/ros'; then
    echo "$lib links ROS" >&2
    exit 1
  fi
done

colcon test --packages-select mujoco_studio mujoco_nexus \
  --base-paths src --build-base build --install-base install \
  --event-handlers console_direct+ --return-code-on-test-failure

if [[ "$CORE_CCOV" == "true" ]]; then
  apt-get -q update && DEBIAN_FRONTEND=noninteractive apt-get -q install -y lcov
  lcov --capture --directory build --output-file coverage-raw.info \
    --ignore-errors mismatch,gcov,negative,source,empty,unused
  lcov --extract coverage-raw.info '*/mujoco_nexus/*' '*/mujoco_studio/*' --output-file coverage-core.info \
    --ignore-errors mismatch,gcov,negative,source,empty,unused
  lcov --remove coverage-core.info '*/test/*' '*/third_party/*' '/usr/include/*' --output-file coverage-core.info \
    --ignore-errors mismatch,gcov,negative,source,empty,unused
  # Codecov wants paths relative to the repository root.
  sed -i "s|^SF:${WS}/src/mujoco_ros_pkgs/|SF:|" coverage-core.info
fi

# Underlay for industrial_ci: it needs a setup.bash, and must keep the ROS distribution on the path.
mkdir -p underlay
cat > underlay/setup.bash <<EOF
source /opt/ros/${ROS_DISTRO}/setup.bash
source ${WS}/install/setup.bash
# The core is plain CMake, so colcon adds no ament_prefix_path hook for it; the ROS flavors resolve mujoco_nexus and
# mujoco_studio through the ament index (the resource markers are installed), so put their prefixes on the path here.
for p in ${WS}/install/mujoco_studio ${WS}/install/mujoco_nexus; do
  AMENT_PREFIX_PATH="\${p}\${AMENT_PREFIX_PATH:+:\${AMENT_PREFIX_PATH}}"
done
export AMENT_PREFIX_PATH
EOF
