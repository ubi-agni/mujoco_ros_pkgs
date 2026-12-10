#!/usr/bin/env bash
# The owner audit must see every owner type, including those in nested namespaces. Build a library that defines all of
# them plus a header that defines one: the audit has to fail and name each. A clean header tree and library must pass.
# usage: production_owner_audit_selftest.sh <production_owner_audit.sh>
set -u
AUDIT=$1
CXX_BIN=${CXX:-c++}

WORK=$(mktemp -d)
trap 'rm -rf "$WORK"' EXIT
FAIL=0

if ! command -v "$CXX_BIN" >/dev/null 2>&1; then
	echo "SELFTEST FAIL: no C++ compiler '$CXX_BIN' to build the owner fixture"
	exit 1
fi

mkdir -p "$WORK/include/mujoco_ros" "$WORK/empty"
cat >"$WORK/owners.cpp" <<'CPP'
namespace mujoco_ros {
struct MujocoEnv { void f(); };
struct Viewer { void f(); };
struct RosAPI { void f(); };
struct CameraPublicationTransport { void f(); };
void MujocoEnv::f() {}
void Viewer::f() {}
void RosAPI::f() {}
void CameraPublicationTransport::f() {}
namespace rendering {
struct OffscreenCamera { void f(); };
void OffscreenCamera::f() {}
} // namespace rendering
namespace detail {
struct EnvControlBackend { void f(); };
void EnvControlBackend::f() {}
} // namespace detail
} // namespace mujoco_ros
CPP
cat >"$WORK/clean.cpp" <<'CPP'
namespace mujoco_ros { int product_symbol() { return 1; } }
CPP
"$CXX_BIN" -shared -fPIC -o "$WORK/libowners.so" "$WORK/owners.cpp" || { echo "SELFTEST FAIL: cannot build owner fixture"; exit 1; }
"$CXX_BIN" -shared -fPIC -o "$WORK/libclean.so" "$WORK/clean.cpp" || { echo "SELFTEST FAIL: cannot build clean fixture"; exit 1; }

if ! OUT=$(bash "$AUDIT" "$WORK/include/mujoco_ros" "$WORK/libclean.so" 2>&1); then
	echo "$OUT"
	echo "SELFTEST FAIL: the audit rejected a clean header tree and library"
	FAIL=1
fi

OUT=$(bash "$AUDIT" "$WORK/include/mujoco_ros" "$WORK/libowners.so" 2>&1)
STATUS=$?
echo "$OUT"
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

printf 'class MujocoEnv {\n};\n' >"$WORK/include/mujoco_ros/owner.hpp"
if bash "$AUDIT" "$WORK/include/mujoco_ros" "$WORK/libclean.so" >/dev/null 2>&1; then
	echo "SELFTEST FAIL: the audit passed a production header that defines MujocoEnv"
	FAIL=1
fi
exit "$FAIL"
