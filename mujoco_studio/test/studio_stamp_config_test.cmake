# ConfigureStudio builds and installs the Studio library into MUJOCO_DIR at configure time, but only
# when the stamp is missing, pinned to another MuJoCo, or written for a different Studio tree. A
# matching stamp skips the child build. The Studio tree here is a stand-in whose build counts its
# runs, so no real Filament compile happens. The expected hash comes from the shell command
# documented in ConfigureStudio.cmake.
# usage: cmake -DOUT_DIR=<scratch dir> -P studio_stamp_config_test.cmake
if(NOT OUT_DIR)
  message(FATAL_ERROR "OUT_DIR is required")
endif()
set(_root "${OUT_DIR}/studio_stamp_config_test")
if(EXISTS "${_root}")
  execute_process(COMMAND chmod -R u+w "${_root}")
endif()
file(REMOVE_RECURSE "${_root}")
set(_mj "${_root}/mujoco")
set(_src "${_root}/tree")
set(_src_fail "${_root}/tree_fail")
set(_counter "${_root}/builds.txt")
set(_seen "${_root}/child_seen.txt")
set(_child_build "${_root}/child_build")
file(MAKE_DIRECTORY "${_mj}/lib" "${_mj}/include/mujoco" "${_src}/build" "${_src_fail}")
file(WRITE "${_mj}/lib/libmujoco.so.4.1.0" "")
file(WRITE "${_mj}/include/mujoco/mujoco.h" "")

# Appends one line per child build to the counter file.
file(WRITE "${_root}/count.cmake" "file(APPEND \"\${COUNTER}\" \"built\\n\")\n")

file(WRITE "${_src}/CMakeLists.txt" "
cmake_minimum_required(VERSION 3.16)
project(stand_in_studio LANGUAGES NONE)
set(MUJOCO_DIR \"\" CACHE PATH \"\")
file(APPEND \"${_seen}\" \"abseil=\${FETCHCONTENT_SOURCE_DIR_ABSEIL-CPP}\\n\")
file(APPEND \"${_seen}\" \"font=\${FETCHCONTENT_SOURCE_DIR_FONT_AWESOME}\\n\")
file(APPEND \"${_seen}\" \"mujoco_dir=\${MUJOCO_DIR}\\n\")
file(WRITE \"\${CMAKE_BINARY_DIR}/stage/libmujoco_studio.so\" \"\")
file(WRITE \"\${CMAKE_BINARY_DIR}/stage/sim_control.h\" \"\")
file(WRITE \"\${CMAKE_BINARY_DIR}/stage/assets/font.ttf\" \"\")
add_custom_target(mujoco_studio_library
  COMMAND \${CMAKE_COMMAND} -DCOUNTER=${_counter} -P ${_root}/count.cmake)
install(FILES \${CMAKE_BINARY_DIR}/stage/libmujoco_studio.so DESTINATION lib
  COMPONENT studio_library)
install(DIRECTORY \${CMAKE_BINARY_DIR}/stage/assets DESTINATION lib COMPONENT studio_library)
install(FILES \${CMAKE_BINARY_DIR}/stage/sim_control.h DESTINATION include/mujoco/studio/sim
  COMPONENT studio_library)
")
file(WRITE "${_src}/b.cc" "beta\n")
# Excluded from the hash: must not change it.
file(WRITE "${_src}/README.md" "ignored\n")
file(WRITE "${_src}/build/obj.o" "ignored\n")
# A failing fetch at child configure time.
file(WRITE "${_src_fail}/CMakeLists.txt" "
cmake_minimum_required(VERSION 3.16)
project(failing_studio LANGUAGES NONE)
message(FATAL_ERROR \"simulated offline fetch failure\")
")

function(reference_hash OUT)
  execute_process(
    COMMAND bash -c "find . -type f ! -name 'README*' ! -path './build/*' | LC_ALL=C sort | xargs sha256sum | sha256sum | cut -d' ' -f1"
    WORKING_DIRECTORY "${_src}" OUTPUT_VARIABLE _hash OUTPUT_STRIP_TRAILING_WHITESPACE RESULT_VARIABLE _rc)
  if(NOT _rc EQUAL 0 OR _hash STREQUAL "")
    message(FATAL_ERROR "could not compute reference hash")
  endif()
  set(${OUT} "${_hash}" PARENT_SCOPE)
endfunction()

file(MAKE_DIRECTORY "${_root}/fixture")
file(WRITE "${_root}/fixture/CMakeLists.txt" "
cmake_minimum_required(VERSION 3.16)
project(mujoco_ros LANGUAGES NONE)
add_library(mujoco::mujoco INTERFACE IMPORTED)
list(APPEND CMAKE_MODULE_PATH \"${CMAKE_CURRENT_LIST_DIR}/../cmake\")
include(ConfigureStudio)
get_property(_deps DIRECTORY PROPERTY CMAKE_CONFIGURE_DEPENDS)
file(WRITE \"\${CMAKE_BINARY_DIR}/configure_depends.txt\" \"\${_deps}\")
")

function(build_count OUT)
  if(EXISTS "${_counter}")
    file(STRINGS "${_counter}" _lines)
    list(LENGTH _lines _n)
  else()
    set(_n 0)
  endif()
  set(${OUT} ${_n} PARENT_SCOPE)
endfunction()

function(configure NAME OUT_RC OUT_LOG)
  execute_process(
    COMMAND ${CMAKE_COMMAND} -E env --unset=MUJOCO_DIR --unset=MJR_STUDIO_BUILD_DIR
      --unset=MJR_STUDIO_DEPS_DIR ${CMAKE_COMMAND} -S "${_root}/fixture" -B "${_root}/${NAME}"
      -DMJR_STUDIO_SOURCE_DIR=${_src} ${ARGN}
    RESULT_VARIABLE _rc OUTPUT_VARIABLE _out ERROR_VARIABLE _err)
  set(${OUT_RC} ${_rc} PARENT_SCOPE)
  set(${OUT_LOG} "${_out}${_err}" PARENT_SCOPE)
endfunction()

function(expect_ok NAME EXPECT_BUILDS)
  configure(${NAME} _rc _log -DMUJOCO_DIR=${_mj} -DMJR_STUDIO_BUILD_DIR=${_child_build} ${ARGN})
  if(NOT _rc EQUAL 0)
    message(FATAL_ERROR "${NAME}: configure failed\n${_log}")
  endif()
  build_count(_n)
  if(NOT _n EQUAL EXPECT_BUILDS)
    message(FATAL_ERROR "${NAME}: expected ${EXPECT_BUILDS} child builds, got ${_n}\n${_log}")
  endif()
  set(_log "${_log}" PARENT_SCOPE)
endfunction()

function(expect_stamp NAME)
  reference_hash(_hash)
  file(READ "${_mj}/lib/mujoco_studio.stamp" _stamp)
  if(NOT _stamp STREQUAL "pin=4.1.0\nsource_hash=${_hash}\n")
    message(FATAL_ERROR "${NAME}: stamp is not pin=4.1.0 plus the tree hash ${_hash}:\n${_stamp}")
  endif()
  foreach(_installed lib/libmujoco_studio.so lib/assets/font.ttf
      include/mujoco/studio/sim/sim_control.h)
    if(NOT EXISTS "${_mj}/${_installed}")
      message(FATAL_ERROR "${NAME}: ${_installed} was not installed into MUJOCO_DIR")
    endif()
  endforeach()
endfunction()

function(expect_fail NAME PATTERN)
  configure(${NAME} _rc _log ${ARGN})
  if(_rc EQUAL 0)
    message(FATAL_ERROR "${NAME}: configure succeeded; it must fail\n${_log}")
  endif()
  if(NOT _log MATCHES "${PATTERN}")
    message(FATAL_ERROR "${NAME}: failed for another reason (wanted '${PATTERN}')\n${_log}")
  endif()
endfunction()

# Cold: nothing installed yet. The default child build dir lives in the outer build dir.
configure(cold _rc _log -DMUJOCO_DIR=${_mj})
if(NOT _rc EQUAL 0)
  message(FATAL_ERROR "cold: configure failed\n${_log}")
endif()
build_count(_n)
if(NOT _n EQUAL 1)
  message(FATAL_ERROR "cold: expected 1 child build, got ${_n}\n${_log}")
endif()
if(NOT EXISTS "${_root}/cold/mujoco_studio_build/CMakeCache.txt")
  message(FATAL_ERROR "cold: child build did not default to <build>/mujoco_studio_build")
endif()
expect_stamp(cold)

# Editing a hashed file must re-run configure; README and build/ are not hashed.
file(READ "${_root}/cold/configure_depends.txt" _depends)
string(FIND "${_depends}" "${_src}/b.cc" _pos)
if(_pos EQUAL -1)
  message(FATAL_ERROR "cold: ${_src}/b.cc is not a configure dependency:\n${_depends}")
endif()
foreach(_unhashed README.md build/obj.o)
  string(FIND "${_depends}" "${_src}/${_unhashed}" _pos)
  if(NOT _pos EQUAL -1)
    message(FATAL_ERROR "cold: unhashed ${_unhashed} is a configure dependency:\n${_depends}")
  endif()
endforeach()

# Warm: matching stamp and tree; the child build must not run again, from any consumer.
expect_ok(warm 1)
if(NOT _log MATCHES "[Ss]kipping")
  message(FATAL_ERROR "warm: configure log does not say the Studio build is skipped\n${_log}")
endif()
expect_ok(warm_consumer 1 -DMJR_STAGE_STUDIO_LIBRARY=OFF)

# Editing the tree after install invalidates the stamp.
file(APPEND "${_src}/b.cc" "changed\n")
expect_ok(tree_changed 2)
expect_stamp(tree_changed)
expect_ok(tree_changed_warm 2)

# README and build/ do not take part in the hash.
file(APPEND "${_src}/README.md" "edited\n")
file(APPEND "${_src}/build/obj.o" "edited\n")
expect_ok(ignored_files 2)

# A stamp pinned to another MuJoCo is rejected.
file(WRITE "${_mj}/lib/mujoco_studio.stamp" "pin=0.0.0\nsource_hash=anything\n")
expect_ok(wrong_pin 3)
expect_stamp(wrong_pin)

# A stamp without the tree hash is rejected.
file(WRITE "${_mj}/lib/mujoco_studio.stamp" "pin=4.1.0\n")
expect_ok(missing_hash 4)
expect_stamp(missing_hash)

# A matching stamp does not vouch for a library file that is gone.
file(REMOVE "${_mj}/lib/libmujoco_studio.so")
expect_ok(missing_library 5)
expect_stamp(missing_library)

# Pre-seeded dependency trees are forwarded to the child as FetchContent source dirs.
file(MAKE_DIRECTORY "${_root}/deps/abseil-cpp-src" "${_root}/deps/font_awesome-src")
file(REMOVE "${_mj}/lib/mujoco_studio.stamp" "${_seen}")
expect_ok(deps_dir 6 -DMJR_STUDIO_DEPS_DIR=${_root}/deps)
file(READ "${_seen}" _child_saw)
foreach(_expected "abseil=${_root}/deps/abseil-cpp-src" "font=${_root}/deps/font_awesome-src"
    "mujoco_dir=${_mj}")
  string(FIND "${_child_saw}" "${_expected}" _pos)
  if(_pos EQUAL -1)
    message(FATAL_ERROR "deps_dir: child configure did not see '${_expected}':\n${_child_saw}")
  endif()
endforeach()

# Read-only MUJOCO_DIR: fine while the stamp matches, a loud error once a rebuild is needed.
execute_process(COMMAND id -u OUTPUT_VARIABLE _uid OUTPUT_STRIP_TRAILING_WHITESPACE)
if(_uid STREQUAL "0")
  message(STATUS "running as root: skipping the read-only MUJOCO_DIR cases")
else()
  execute_process(COMMAND chmod -R a-w "${_mj}")
  expect_ok(readonly_warm 6)
  file(APPEND "${_src}/b.cc" "changed again\n")
  expect_fail(readonly_stale "not writable"
    -DMUJOCO_DIR=${_mj} -DMJR_STUDIO_BUILD_DIR=${_child_build})
  execute_process(COMMAND chmod -R u+w "${_mj}")
  build_count(_n)
  if(NOT _n EQUAL 6)
    message(FATAL_ERROR "readonly_stale: a build ran although MUJOCO_DIR is not writable")
  endif()
endif()

# MUJOCO_DIR missing or without the pinned libmujoco.
expect_fail(no_mujoco_dir "MUJOCO_DIR")
expect_fail(missing_dir "libmujoco\\.so\\.4\\.1\\.0" -DMUJOCO_DIR=${_root}/does_not_exist)
file(REMOVE "${_mj}/lib/libmujoco.so.4.1.0")
expect_fail(no_libmujoco "libmujoco\\.so\\.4\\.1\\.0" -DMUJOCO_DIR=${_mj})
file(WRITE "${_mj}/lib/libmujoco.so.4.1.0" "")
file(REMOVE "${_mj}/include/mujoco/mujoco.h")
expect_fail(no_header "mujoco\\.h" -DMUJOCO_DIR=${_mj})
file(WRITE "${_mj}/include/mujoco/mujoco.h" "")

# MUJOCO_DIR can come from the environment.
file(REMOVE "${_mj}/lib/mujoco_studio.stamp")
execute_process(
  COMMAND ${CMAKE_COMMAND} -E env MUJOCO_DIR=${_mj} MJR_STUDIO_BUILD_DIR=${_child_build}
    ${CMAKE_COMMAND} -S "${_root}/fixture" -B "${_root}/env_dir" -DMJR_STUDIO_SOURCE_DIR=${_src}
  RESULT_VARIABLE _rc OUTPUT_VARIABLE _out ERROR_VARIABLE _err)
if(NOT _rc EQUAL 0)
  message(FATAL_ERROR "env_dir: configure failed\n${_out}${_err}")
endif()
build_count(_n)
if(NOT _n EQUAL 7)
  message(FATAL_ERROR "env_dir: expected 7 child builds, got ${_n}")
endif()
expect_stamp(env_dir)

# A failing child build stops the configure and removes the stale stamp, so a half-installed
# library is never trusted.
file(WRITE "${_mj}/lib/mujoco_studio.stamp" "pin=4.1.0\nsource_hash=stale\n")
expect_fail(child_fails "simulated offline fetch failure"
  -DMUJOCO_DIR=${_mj} -DMJR_STUDIO_BUILD_DIR=${_root}/child_build_fail
  -DMJR_STUDIO_SOURCE_DIR=${_src_fail})
if(EXISTS "${_mj}/lib/mujoco_studio.stamp")
  message(FATAL_ERROR "child_fails: a stamp survived a failed rebuild")
endif()
