#!/usr/bin/env bash
# Build the MuJoCo Studio library from library/ and install it into an existing MuJoCo release prefix.
#
# usage: MUJOCO_DIR=<prefix> install_studio_library.sh [work_dir]
#
# <prefix> must hold the matching MuJoCo release (lib/libmujoco.so.<version>); the Studio library
# links against it and never replaces it. Installs lib/libmujoco_studio.so, lib/assets/, the
# include/mujoco/studio/ headers, and lib/mujoco_studio.stamp. work_dir keeps the build tree for
# incremental rebuilds; without it a temporary directory is used and removed afterwards.
set -euo pipefail

MUJOCO_VERSION=4.0.1
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
TREE="${HERE}/library"

: "${MUJOCO_DIR:?MUJOCO_DIR must point to the MuJoCo ${MUJOCO_VERSION} release prefix}"
if [[ ! -f "${MUJOCO_DIR}/lib/libmujoco.so.${MUJOCO_VERSION}" ]]; then
	echo "error: ${MUJOCO_DIR}/lib/libmujoco.so.${MUJOCO_VERSION} not found" >&2
	exit 1
fi

if [[ $# -ge 1 ]]; then
	BUILD_DIR=$1
	mkdir -p "${BUILD_DIR}"
else
	BUILD_DIR=$(mktemp -d)
	trap 'rm -rf "${BUILD_DIR}"' EXIT
fi

LAUNCHER_ARGS=()
if command -v ccache >/dev/null; then
	LAUNCHER_ARGS=(-DCMAKE_C_COMPILER_LAUNCHER=ccache -DCMAKE_CXX_COMPILER_LAUNCHER=ccache)
fi
GENERATOR_ARGS=()
if command -v ninja >/dev/null; then
	GENERATOR_ARGS=(-G Ninja)
fi

cmake -S "${TREE}" -B "${BUILD_DIR}" "${GENERATOR_ARGS[@]}" "${LAUNCHER_ARGS[@]}" \
	-DCMAKE_BUILD_TYPE=Release \
	-DMUJOCO_DIR="${MUJOCO_DIR}"
cmake --build "${BUILD_DIR}" --target mujoco_studio_library --parallel "${MUJOCO_STUDIO_JOBS:-$(nproc)}"
cmake --install "${BUILD_DIR}" --component studio_library --prefix "${MUJOCO_DIR}"

# Must match the source_hash command in cmake/ConfigureStudio.cmake byte for byte.
SOURCE_HASH=$(cd "${TREE}" && find . -type f ! -name 'README*' ! -name install_studio_library.sh ! -path './build/*' \
	| LC_ALL=C sort | xargs sha256sum | sha256sum | cut -d' ' -f1)
printf 'pin=%s\nsource_hash=%s\n' "${MUJOCO_VERSION}" "${SOURCE_HASH}" >"${MUJOCO_DIR}/lib/mujoco_studio.stamp"
echo "Installed MuJoCo Studio ${MUJOCO_VERSION} (source_hash=${SOURCE_HASH}) into ${MUJOCO_DIR}"
