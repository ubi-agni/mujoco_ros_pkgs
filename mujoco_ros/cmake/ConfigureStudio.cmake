include_guard()

# MuJoCo Studio host: links the libmujoco_studio.so that
# third_party/mujoco_studio/install_studio_library.sh installs into MUJOCO_DIR.
#
# Stamp contract: the install script writes ${MUJOCO_DIR}/lib/mujoco_studio.stamp with exactly
#   pin=<MuJoCo version>
#   source_hash=<hex>
# so a library built from another MuJoCo release or another vendored tree is rejected at configure.
# source_hash is produced by this exact command, run inside third_party/mujoco_studio
# (README*, install_studio_library.sh and build/ are excluded):
#   find . -type f ! -name 'README*' ! -name install_studio_library.sh ! -path './build/*' \
#     | LC_ALL=C sort | xargs sha256sum | sha256sum | cut -d' ' -f1
# Every package that finds the library verifies pin and hash, whether or not it stages the library.
set(MJR_MUJOCO_PIN "4.0.1")

# Exactly one package copies libmujoco_studio.so into the install space; two stagers would race.
if(PROJECT_NAME STREQUAL "mujoco_ros")
  set(_mjr_stage_default ON)
else()
  set(_mjr_stage_default OFF)
endif()
option(MJR_STAGE_STUDIO_LIBRARY "Install libmujoco_studio.so from MUJOCO_DIR" ${_mjr_stage_default})
if(NOT DEFINED MJR_STUDIO_SOURCE_DIR)
  set(MJR_STUDIO_SOURCE_DIR "${CMAKE_CURRENT_LIST_DIR}/../third_party/mujoco_studio")
endif()

set(WITH_STUDIO "AUTO" CACHE STRING "Build the MuJoCo Studio host")
set_property(CACHE WITH_STUDIO PROPERTY STRINGS "AUTO" "ON" "OFF")
if(NOT WITH_STUDIO MATCHES "^(AUTO|ON|OFF)$")
  message(FATAL_ERROR "Unknown WITH_STUDIO='${WITH_STUDIO}'. Choose AUTO, ON, or OFF.")
endif()

set(MJR_WITH_STUDIO OFF)
if(NOT WITH_STUDIO STREQUAL "OFF")
  if(NOT DEFINED MUJOCO_DIR AND DEFINED ENV{MUJOCO_DIR})
    set(MUJOCO_DIR "$ENV{MUJOCO_DIR}")
  endif()
  find_library(MUJOCO_STUDIO_LIBRARY NAMES mujoco_studio
    PATHS "${MUJOCO_DIR}/lib" NO_DEFAULT_PATH)
  find_path(MUJOCO_STUDIO_INCLUDE_DIR NAMES studio/sim/sim_control.h
    PATHS "${MUJOCO_DIR}/include/mujoco" NO_DEFAULT_PATH)

  if(MUJOCO_STUDIO_LIBRARY AND MUJOCO_STUDIO_INCLUDE_DIR)
    set(MJR_WITH_STUDIO ON)
  elseif(WITH_STUDIO STREQUAL "ON")
    message(FATAL_ERROR
      "WITH_STUDIO=ON but the patched MuJoCo Studio library is missing from "
      "MUJOCO_DIR='${MUJOCO_DIR}'. Run "
      "mujoco_ros/third_party/mujoco_studio/install_studio_library.sh first.")
  endif()
endif()
message(STATUS "MuJoCo Studio host: ${MJR_WITH_STUDIO} (WITH_STUDIO=${WITH_STUDIO})")

if(MJR_WITH_STUDIO)
  set(_mjr_stamp "${MUJOCO_DIR}/lib/mujoco_studio.stamp")
  set(_mjr_fix "Rebuild it with mujoco_ros/third_party/mujoco_studio/install_studio_library.sh.")
  if(NOT EXISTS "${_mjr_stamp}")
    message(FATAL_ERROR "${MUJOCO_STUDIO_LIBRARY} has no stamp at ${_mjr_stamp}. ${_mjr_fix}")
  endif()
  file(STRINGS "${_mjr_stamp}" _mjr_stamp_pin REGEX "^pin=")
  file(STRINGS "${_mjr_stamp}" _mjr_stamp_hash REGEX "^source_hash=")
  string(REGEX REPLACE "^pin=" "" _mjr_stamp_pin "${_mjr_stamp_pin}")
  string(REGEX REPLACE "^source_hash=" "" _mjr_stamp_hash "${_mjr_stamp_hash}")
  if(NOT _mjr_stamp_pin STREQUAL MJR_MUJOCO_PIN)
    message(FATAL_ERROR
      "Studio stamp pin '${_mjr_stamp_pin}' != required MuJoCo ${MJR_MUJOCO_PIN}. ${_mjr_fix}")
  endif()

  if(NOT IS_DIRECTORY "${MJR_STUDIO_SOURCE_DIR}")
    message(FATAL_ERROR "Vendored Studio tree not found at ${MJR_STUDIO_SOURCE_DIR}")
  endif()
  # Mirrors the shell command documented above byte for byte: "<sha256>  ./<path>" lines.
  file(GLOB_RECURSE _mjr_files LIST_DIRECTORIES false RELATIVE "${MJR_STUDIO_SOURCE_DIR}"
    "${MJR_STUDIO_SOURCE_DIR}/*")
  list(FILTER _mjr_files EXCLUDE REGEX "(^|/)README[^/]*$|^install_studio_library\\.sh$|^build/")
  list(SORT _mjr_files COMPARE STRING)
  set(_mjr_manifest "")
  foreach(_f IN LISTS _mjr_files)
    file(SHA256 "${MJR_STUDIO_SOURCE_DIR}/${_f}" _h)
    string(APPEND _mjr_manifest "${_h}  ./${_f}\n")
  endforeach()
  string(SHA256 _mjr_hash "${_mjr_manifest}")
  if(NOT _mjr_stamp_hash STREQUAL _mjr_hash)
    message(FATAL_ERROR
      "Studio stamp source_hash '${_mjr_stamp_hash}' != vendored tree hash '${_mjr_hash}'. ${_mjr_fix}")
  endif()
endif()

if(BUILD_PYTHON_BINDINGS AND NOT MJR_WITH_STUDIO)
  message(FATAL_ERROR
    "The Python bindings need the MuJoCo Studio host (a MujocoEnv runs on it), which is off "
    "(WITH_STUDIO=${WITH_STUDIO}, MUJOCO_DIR='${MUJOCO_DIR}'). Run "
    "mujoco_ros/third_party/mujoco_studio/install_studio_library.sh, or configure with "
    "-DBUILD_PYTHON_BINDINGS=OFF.")
endif()

if(MJR_WITH_STUDIO AND NOT TARGET mujoco::studio)
  add_library(mujoco::studio SHARED IMPORTED)
  set_target_properties(mujoco::studio PROPERTIES
    IMPORTED_LOCATION "${MUJOCO_STUDIO_LIBRARY}"
    INTERFACE_INCLUDE_DIRECTORIES "${MUJOCO_STUDIO_INCLUDE_DIR}"
    INTERFACE_LINK_LIBRARIES mujoco::mujoco
  )
endif()

if(MJR_WITH_STUDIO AND MJR_STAGE_STUDIO_LIBRARY)
  set(MJR_STUDIO_WILL_STAGE ON CACHE INTERNAL "")
else()
  set(MJR_STUDIO_WILL_STAGE OFF CACHE INTERNAL "")
endif()

if(MJR_STUDIO_WILL_STAGE)
  # Lands next to the libmujoco copy from InstallMujocoToWorkspace; Studio
  # resolves its assets relative to libmujoco_studio.so. install(CODE) for
  # the same symlink-install reason given there.
  install(CODE
    "
    file(COPY \"${MUJOCO_STUDIO_LIBRARY}\" \"${MUJOCO_DIR}/lib/assets\"
         DESTINATION \"\${CMAKE_INSTALL_PREFIX}/lib\")
    "
  )
endif()
