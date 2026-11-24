#!/usr/bin/env bash
# Build the patched MuJoCo Studio library and install it into an existing MuJoCo release prefix.
#
# usage: MUJOCO_DIR=<prefix> install_studio_library.sh [work_dir]
#
# <prefix> must hold the matching MuJoCo release (lib/libmujoco.so.<version>); the Studio library
# links against it. Installs lib/libmujoco_studio.so, lib/assets/, and the patched
# include/mujoco/studio/ headers. work_dir keeps the source and build tree for incremental
# rebuilds; without it a temporary directory is used and removed afterwards.
set -euo pipefail

MUJOCO_VERSION=4.0.1
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)

: "${MUJOCO_DIR:?MUJOCO_DIR must point to the MuJoCo ${MUJOCO_VERSION} release prefix}"
if [[ ! -f "${MUJOCO_DIR}/lib/libmujoco.so.${MUJOCO_VERSION}" ]]; then
	echo "error: ${MUJOCO_DIR}/lib/libmujoco.so.${MUJOCO_VERSION} not found" >&2
	exit 1
fi

if [[ $# -ge 1 ]]; then
	WORK_DIR=$1
	mkdir -p "${WORK_DIR}"
else
	WORK_DIR=$(mktemp -d)
	trap 'rm -rf "${WORK_DIR}"' EXIT
fi
SRC_DIR="${WORK_DIR}/mujoco-${MUJOCO_VERSION}"

if [[ ! -d "${SRC_DIR}/.git" ]]; then
	git clone --quiet --depth 1 --branch "${MUJOCO_VERSION}" \
		https://github.com/google-deepmind/mujoco "${SRC_DIR}"
fi
# Re-apply the series onto the pristine tag so edited patches take effect on reruns.
git -C "${SRC_DIR}" checkout --quiet --force "${MUJOCO_VERSION}"
git -C "${SRC_DIR}" clean --quiet -fd --exclude=build
while read -r patch; do
	[[ -z "${patch}" || "${patch}" == \#* ]] && continue
	git -C "${SRC_DIR}" apply --verbose "${HERE}/patches/${patch}"
done <"${HERE}/patches/series"

LAUNCHER_ARGS=()
if command -v ccache >/dev/null; then
	LAUNCHER_ARGS=(-DCMAKE_C_COMPILER_LAUNCHER=ccache -DCMAKE_CXX_COMPILER_LAUNCHER=ccache)
fi
GENERATOR_ARGS=()
if command -v ninja >/dev/null; then
	GENERATOR_ARGS=(-G Ninja)
fi

cmake -S "${SRC_DIR}" -B "${SRC_DIR}/build" "${GENERATOR_ARGS[@]}" "${LAUNCHER_ARGS[@]}" \
	-DCMAKE_BUILD_TYPE=Release \
	-DUSE_STATIC_LIBCXX=OFF \
	-DMUJOCO_USE_FILAMENT=ON \
	-DMUJOCO_BUILD_STUDIO=ON \
	-DMUJOCO_BUILD_STUDIO_LIBRARY=ON \
	-DMUJOCO_BUILD_EXAMPLES=OFF \
	-DMUJOCO_BUILD_SIMULATE=OFF \
	-DMUJOCO_BUILD_TESTS=OFF \
	-DMUJOCO_TEST_PYTHON_UTIL=OFF \
	-DMUJOCO_WITH_USD=OFF \
	-DFILAMENT_SKIP_SAMPLES=ON
cmake --build "${SRC_DIR}/build" --target mujoco_studio_library --parallel "${MUJOCO_STUDIO_JOBS:-$(nproc)}"
cmake --install "${SRC_DIR}/build" --component studio_library --prefix "${MUJOCO_DIR}"
