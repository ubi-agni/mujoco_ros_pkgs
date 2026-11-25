include_guard()

# MuJoCo Studio host: links the patched libmujoco_studio.so that
# third_party/mujoco_studio/install_studio_library.sh installs into MUJOCO_DIR.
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

if(MJR_WITH_STUDIO)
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
