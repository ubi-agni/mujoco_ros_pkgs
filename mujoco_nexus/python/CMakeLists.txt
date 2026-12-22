# The ROS-free Python module `mujoco_nexus`. The package files are always installed (flavors subclass its base env);
# the `_mujoco_nexus` extension needs pybind11 and Python and is built only with BUILD_PYTHON_BINDINGS=ON.

# Where colcon's PYTHONPATH hook looks: <prefix>/lib/pythonX.Y/site-packages.
find_package(Python3 REQUIRED COMPONENTS Interpreter)
execute_process(
  COMMAND ${Python3_EXECUTABLE} -c
    "import sysconfig; print(sysconfig.get_path('platlib', scheme='posix_prefix', vars={'base': '', 'platbase': ''}).lstrip('/'))"
  OUTPUT_VARIABLE MJR_NEXUS_PYTHON_INSTALL_DIR
  OUTPUT_STRIP_TRAILING_WHITESPACE
)

install(DIRECTORY mujoco_nexus DESTINATION ${MJR_NEXUS_PYTHON_INSTALL_DIR} FILES_MATCHING PATTERN "*.py")

if(BUILD_PYTHON_BINDINGS)
  find_package(Python3 REQUIRED COMPONENTS Interpreter Development.Module)
  find_package(pybind11 CONFIG REQUIRED)

  file(GLOB MJR_NEXUS_PYTHON_LAYER_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp)
  pybind11_add_module(_mujoco_nexus MODULE module/bare_host.cpp ${MJR_NEXUS_PYTHON_LAYER_SOURCES})
  target_include_directories(_mujoco_nexus PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_link_libraries(_mujoco_nexus PRIVATE mujoco_nexus_studio)
  target_compile_options(_mujoco_nexus PRIVATE ${MJR_NEXUS_WARNINGS})
  # The host libraries and the libmujoco.so staged beside them sit in <prefix>/lib.
  set_target_properties(_mujoco_nexus PROPERTIES
    INSTALL_RPATH "$ORIGIN/../.."
  )
  install(TARGETS _mujoco_nexus LIBRARY DESTINATION ${MJR_NEXUS_PYTHON_INSTALL_DIR})
endif()

if(BUILD_PYTHON_BINDINGS AND BUILD_TESTING)
  # Plain unittest, no ROS: the module and its package are used straight from the build and source trees.
  add_test(NAME mujoco_nexus_python_host_test
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/python_host_test.py -v
  )
  set_tests_properties(mujoco_nexus_python_host_test PROPERTIES
    TIMEOUT 120
    ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}:$<TARGET_FILE_DIR:_mujoco_nexus>:$ENV{PYTHONPATH}"
  )
endif()
