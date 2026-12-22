#!/usr/bin/env bash
# The owner audit must see every owner type under mujoco_nexus and mujoco_nexus::ros, including nested namespaces.
# Build a library that defines all of them plus a header that defines one: the audit has to fail and name each. A clean
# header tree and library must pass. The old namespace is banned by cpp_namespace_audit, not by this symbol check.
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

mkdir -p "$WORK/include/mujoco_nexus/ros" "$WORK/empty"
cat >"$WORK/owners.cpp" <<'CPP'
namespace mujoco_nexus::ros {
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
} // namespace mujoco_nexus::ros
namespace mujoco_nexus::detail {
struct EnvControlBackend { void f(); };
void EnvControlBackend::f() {}
} // namespace mujoco_nexus::detail
CPP
cat >"$WORK/clean.cpp" <<'CPP'
namespace mujoco_nexus { int product_symbol() { return 1; } }
namespace mujoco_nexus::ros { int product_symbol() { return 2; } }
CPP
OLD_NS="mujoco""_ros"
printf 'namespace %s {\nstruct MujocoEnv { void f(); };\nvoid MujocoEnv::f() {}\n}\n' "$OLD_NS" >"$WORK/old_ns.cpp"
"$CXX_BIN" -shared -fPIC -o "$WORK/libowners.so" "$WORK/owners.cpp" || { echo "SELFTEST FAIL: cannot build owner fixture"; exit 1; }
"$CXX_BIN" -shared -fPIC -o "$WORK/libclean.so" "$WORK/clean.cpp" || { echo "SELFTEST FAIL: cannot build clean fixture"; exit 1; }
"$CXX_BIN" -shared -fPIC -o "$WORK/libold_ns.so" "$WORK/old_ns.cpp" || { echo "SELFTEST FAIL: cannot build old namespace fixture"; exit 1; }

if ! OUT=$(bash "$AUDIT" "$WORK/include/mujoco_nexus/ros" "$WORK/libclean.so" 2>&1); then
	echo "$OUT"
	echo "SELFTEST FAIL: the audit rejected a clean header tree and library"
	FAIL=1
fi

OUT=$(bash "$AUDIT" "$WORK/include/mujoco_nexus/ros" "$WORK/libowners.so" 2>&1)
STATUS=$?
echo "$OUT"
if [ "$STATUS" -eq 0 ]; then
	echo "SELFTEST FAIL: the audit passed a library that defines every owner type"
	FAIL=1
fi
for owner in mujoco_nexus::ros::MujocoEnv mujoco_nexus::ros::Viewer mujoco_nexus::ros::RosAPI \
	mujoco_nexus::ros::CameraPublicationTransport mujoco_nexus::ros::rendering::OffscreenCamera \
	mujoco_nexus::detail::EnvControlBackend; do
	if ! grep -qxF "  $owner" <<<"$OUT"; then
		echo "SELFTEST FAIL: the audit did not report $owner"
		FAIL=1
	fi
done

if ! OUT=$(bash "$AUDIT" "$WORK/include/mujoco_nexus/ros" "$WORK/libold_ns.so" 2>&1); then
	echo "$OUT"
	echo "SELFTEST FAIL: the symbol check matched ${OLD_NS}::MujocoEnv; it must look for mujoco_nexus owners only"
	FAIL=1
fi

printf 'class MujocoEnv {\n};\n' >"$WORK/include/mujoco_nexus/ros/owner.hpp"
if bash "$AUDIT" "$WORK/include/mujoco_nexus/ros" "$WORK/libclean.so" >/dev/null 2>&1; then
	echo "SELFTEST FAIL: the audit passed a production header that defines MujocoEnv"
	FAIL=1
fi
exit "$FAIL"
