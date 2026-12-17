include_guard()

# MuJoCo Studio host: links libmujoco_studio.so, which this module builds from the package's
# library/ tree and installs into MUJOCO_DIR at configure time. Studio is always required; there
# is no opt-out.
#
# Stamp contract: ${MUJOCO_DIR}/lib/mujoco_studio.stamp holds exactly
#   pin=<MuJoCo version>
#   source_hash=<hex>
# The library is rebuilt only when the stamp, the library or its headers are missing, or the pin or
# the source hash differ; a matching stamp costs one hash and no compile. source_hash is produced
# by this exact command, run inside the package's library/ directory (README* and build/ are
# excluded):
#   find . -type f ! -name 'README*' ! -path './build/*' \
#     | LC_ALL=C sort | xargs sha256sum | sha256sum | cut -d' ' -f1
# Every package that includes this module verifies pin and hash, whether or not it stages the
# library.
set(MJR_MUJOCO_PIN "4.1.0")

include("${CMAKE_CURRENT_LIST_DIR}/BuildStudioLibrary.cmake")

# Exactly one package copies libmujoco_studio.so into the install space; two stagers would race.
if(PROJECT_NAME STREQUAL "mujoco_nexus")
  set(_mjr_stage_default ON)
else()
  set(_mjr_stage_default OFF)
endif()
option(MJR_STAGE_STUDIO_LIBRARY "Install libmujoco_studio.so from MUJOCO_DIR" ${_mjr_stage_default})
if(NOT DEFINED MJR_STUDIO_SOURCE_DIR)
  set(MJR_STUDIO_SOURCE_DIR "${CMAKE_CURRENT_LIST_DIR}/../library")
endif()

# A build tree configured earlier still caches WITH_STUDIO=ON, which stays valid.
if(DEFINED WITH_STUDIO AND NOT WITH_STUDIO STREQUAL "ON")
  message(FATAL_ERROR
    "WITH_STUDIO=${WITH_STUDIO} is not supported: the MuJoCo Studio host is always built. "
    "Remove the option (for a build tree configured earlier: -UWITH_STUDIO).")
endif()

if(NOT MUJOCO_DIR AND DEFINED ENV{MUJOCO_DIR})
  set(MUJOCO_DIR "$ENV{MUJOCO_DIR}")
endif()
if(NOT MUJOCO_DIR)
  message(FATAL_ERROR
    "MUJOCO_DIR is not set. Point it (CMake variable or environment variable) at the MuJoCo "
    "${MJR_MUJOCO_PIN} release prefix; the Studio library is built into it.")
endif()
if(NOT EXISTS "${MUJOCO_DIR}/lib/libmujoco.so.${MJR_MUJOCO_PIN}")
  message(FATAL_ERROR
    "MUJOCO_DIR='${MUJOCO_DIR}' has no lib/libmujoco.so.${MJR_MUJOCO_PIN}. The Studio library "
    "links against the MuJoCo ${MJR_MUJOCO_PIN} release in that prefix.")
endif()
if(NOT EXISTS "${MUJOCO_DIR}/include/mujoco/mujoco.h")
  message(FATAL_ERROR
    "MUJOCO_DIR='${MUJOCO_DIR}' has no include/mujoco/mujoco.h. The Studio library compiles "
    "against the MuJoCo ${MJR_MUJOCO_PIN} headers in that prefix.")
endif()

if(NOT IS_DIRECTORY "${MJR_STUDIO_SOURCE_DIR}")
  message(FATAL_ERROR "Studio source tree not found at ${MJR_STUDIO_SOURCE_DIR}")
endif()
# Mirrors the shell command documented above byte for byte: "<sha256>  ./<path>" lines.
file(GLOB_RECURSE _mjr_files LIST_DIRECTORIES false RELATIVE "${MJR_STUDIO_SOURCE_DIR}"
  "${MJR_STUDIO_SOURCE_DIR}/*")
list(FILTER _mjr_files EXCLUDE REGEX "(^|/)README[^/]*$|^build/")
list(SORT _mjr_files COMPARE STRING)
set(_mjr_manifest "")
foreach(_f IN LISTS _mjr_files)
  file(SHA256 "${MJR_STUDIO_SOURCE_DIR}/${_f}" _h)
  string(APPEND _mjr_manifest "${_h}  ./${_f}\n")
  if(NOT CMAKE_SCRIPT_MODE_FILE)
    # Editing a hashed file re-runs configure, which compares the new hash with the stamp.
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
      "${MJR_STUDIO_SOURCE_DIR}/${_f}")
  endif()
endforeach()
string(SHA256 _mjr_hash "${_mjr_manifest}")

set(_mjr_stamp "${MUJOCO_DIR}/lib/mujoco_studio.stamp")
set(_mjr_stamp_pin "")
set(_mjr_stamp_hash "")
if(EXISTS "${_mjr_stamp}")
  file(STRINGS "${_mjr_stamp}" _mjr_stamp_pin REGEX "^pin=")
  file(STRINGS "${_mjr_stamp}" _mjr_stamp_hash REGEX "^source_hash=")
  string(REGEX REPLACE "^pin=" "" _mjr_stamp_pin "${_mjr_stamp_pin}")
  string(REGEX REPLACE "^source_hash=" "" _mjr_stamp_hash "${_mjr_stamp_hash}")
endif()

if(EXISTS "${MUJOCO_DIR}/lib/libmujoco_studio.so"
    AND EXISTS "${MUJOCO_DIR}/include/mujoco/studio/sim/sim_control.h"
    AND _mjr_stamp_pin STREQUAL MJR_MUJOCO_PIN
    AND _mjr_stamp_hash STREQUAL _mjr_hash)
  message(STATUS "MuJoCo Studio library in ${MUJOCO_DIR} matches the Studio tree "
    "(source_hash=${_mjr_hash}); skipping the Studio build")
else()
  mjr_build_studio_library("${MUJOCO_DIR}" "${MJR_STUDIO_SOURCE_DIR}" "${MJR_MUJOCO_PIN}"
    "${_mjr_hash}")
endif()

find_library(MUJOCO_STUDIO_LIBRARY NAMES mujoco_studio
  PATHS "${MUJOCO_DIR}/lib" NO_DEFAULT_PATH)
find_path(MUJOCO_STUDIO_INCLUDE_DIR NAMES studio/sim/sim_control.h
  PATHS "${MUJOCO_DIR}/include/mujoco" NO_DEFAULT_PATH)
if(NOT MUJOCO_STUDIO_LIBRARY OR NOT MUJOCO_STUDIO_INCLUDE_DIR)
  message(FATAL_ERROR
    "The Studio library build left no libmujoco_studio.so or studio headers in "
    "MUJOCO_DIR='${MUJOCO_DIR}'.")
endif()

if(NOT TARGET mujoco::studio)
  add_library(mujoco::studio SHARED IMPORTED)
  set_target_properties(mujoco::studio PROPERTIES
    IMPORTED_LOCATION "${MUJOCO_STUDIO_LIBRARY}"
    INTERFACE_INCLUDE_DIRECTORIES "${MUJOCO_STUDIO_INCLUDE_DIR}"
    INTERFACE_LINK_LIBRARIES mujoco::mujoco
  )
endif()

if(MJR_STAGE_STUDIO_LIBRARY)
  set(MJR_STUDIO_WILL_STAGE ON CACHE INTERNAL "")
  # Lands next to the stager's libraries, which resolve it through RUNPATH $ORIGIN; Studio resolves its assets
  # relative to libmujoco_studio.so. install(CODE) because ament symlink-install rewrites install(FILES) to the
  # package's original install prefix and ignores `cmake --install --prefix`.
  # The MuJoCo runtime it links goes next to it, so an install of the stager alone loads without LD_LIBRARY_PATH.
  install(CODE
    "
    file(COPY \"${MUJOCO_STUDIO_LIBRARY}\" \"${MUJOCO_DIR}/lib/assets\"
         DESTINATION \"\${CMAKE_INSTALL_PREFIX}/lib\")
    file(COPY \"${MUJOCO_DIR}/lib/libmujoco.so.${MJR_MUJOCO_PIN}\"
         DESTINATION \"\${CMAKE_INSTALL_PREFIX}/lib\")
    "
  )
  # Catkin linked-devel: NexusStagesStudioLibrary reads TARGET_FILE_DIR (private devel lib), not install/.
  if(DEFINED CATKIN_DEVEL_PREFIX)
    file(COPY "${MUJOCO_STUDIO_LIBRARY}" "${MUJOCO_DIR}/lib/assets"
         DESTINATION "${CATKIN_DEVEL_PREFIX}/lib")
    file(COPY "${MUJOCO_DIR}/lib/libmujoco.so.${MJR_MUJOCO_PIN}"
         DESTINATION "${CATKIN_DEVEL_PREFIX}/lib")
  endif()
else()
  set(MJR_STUDIO_WILL_STAGE OFF CACHE INTERNAL "")
endif()
