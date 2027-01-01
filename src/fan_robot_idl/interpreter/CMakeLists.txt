cmake_minimum_required(VERSION 3.22)
project(fan_robot_idl_interpreter VERSION 0.1.0 LANGUAGES C)

include(CTest)
include(GNUInstallDirs)

option(FAN_ROBOT_IDL_BUILD_PYTHON "Build the PyO3 Python module" ON)

find_package(ament_cmake QUIET)
if(ament_cmake_FOUND)
  find_package(ament_cmake_python REQUIRED)
endif()

find_package(Python 3.10 REQUIRED COMPONENTS Interpreter)
find_program(CARGO_EXECUTABLE cargo REQUIRED)
find_program(RUSTC_EXECUTABLE rustc REQUIRED)

if(NOT UNIX OR APPLE)
  message(FATAL_ERROR "The current Cargo/CMake integration supports Linux only")
endif()

if(CMAKE_BUILD_TYPE STREQUAL "Debug")
  set(rust_profile debug)
  set(cargo_profile_args)
else()
  set(rust_profile release)
  set(cargo_profile_args --release)
endif()

set(cargo_target_dir "${CMAKE_CURRENT_BINARY_DIR}/cargo-target")
set(rust_profile_dir "${cargo_target_dir}/${rust_profile}")
set(rust_c_library
    "${rust_profile_dir}/${CMAKE_SHARED_LIBRARY_PREFIX}fan_robot_idl_interpreter${CMAKE_SHARED_LIBRARY_SUFFIX}")
set(rust_python_library
    "${rust_profile_dir}/${CMAKE_SHARED_LIBRARY_PREFIX}interpreter${CMAKE_SHARED_LIBRARY_SUFFIX}")
set(generated_include_dir "${CMAKE_CURRENT_BINARY_DIR}/generated/include")
set(generated_c_header "${generated_include_dir}/fan_robot_idl/interpreter.h")
set(rust_build_stamp "${CMAKE_CURRENT_BINARY_DIR}/rust-build.stamp")

file(GLOB_RECURSE rust_sources CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/rust/*.rs"
  "${CMAKE_CURRENT_SOURCE_DIR}/rust/*/Cargo.toml"
  "${CMAKE_CURRENT_SOURCE_DIR}/rust/*/cbindgen.toml"
)

add_custom_command(
  OUTPUT "${rust_build_stamp}"
  COMMAND
    "${CMAKE_COMMAND}" -E env
      "PYO3_PYTHON=${Python_EXECUTABLE}"
      "FAN_ROBOT_IDL_C_HEADER=${generated_c_header}"
      "CARGO_TARGET_DIR=${cargo_target_dir}"
      "${CARGO_EXECUTABLE}" build --workspace ${cargo_profile_args}
  COMMAND "${CMAKE_COMMAND}" -E touch "${rust_build_stamp}"
  BYPRODUCTS
    "${rust_c_library}"
    "${rust_python_library}"
    "${generated_c_header}"
  DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/Cargo.toml"
    "${CMAKE_CURRENT_SOURCE_DIR}/Cargo.lock"
    ${rust_sources}
  WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
  COMMENT "Building Rust parser, generated C API, and PyO3 abi3 module"
  VERBATIM
)
add_custom_target(fan_robot_idl_rust_artifacts ALL
  DEPENDS "${rust_build_stamp}"
)

add_library(fan_robot_idl_interpreter_native SHARED IMPORTED GLOBAL)
set_target_properties(fan_robot_idl_interpreter_native PROPERTIES
  IMPORTED_LOCATION "${rust_c_library}"
)
add_dependencies(fan_robot_idl_interpreter_native fan_robot_idl_rust_artifacts)

install(FILES "${rust_c_library}" DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(FILES "${generated_c_header}"
  DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/fan_robot_idl
)

if(FAN_ROBOT_IDL_BUILD_PYTHON)
  set(python_build_dir "${CMAKE_CURRENT_BINARY_DIR}/python/fan_robot_idl")
  set(python_build_module "${python_build_dir}/interpreter.abi3${CMAKE_SHARED_MODULE_SUFFIX}")
  add_custom_command(
    OUTPUT "${python_build_module}"
    COMMAND "${CMAKE_COMMAND}" -E make_directory "${python_build_dir}"
    COMMAND "${CMAKE_COMMAND}" -E copy_if_different
            "${rust_python_library}" "${python_build_module}"
    COMMAND "${CMAKE_COMMAND}" -E copy_if_different
            "${CMAKE_CURRENT_SOURCE_DIR}/python/fan_robot_idl/__init__.py"
            "${python_build_dir}/__init__.py"
    DEPENDS
      fan_robot_idl_rust_artifacts
      "${CMAKE_CURRENT_SOURCE_DIR}/python/fan_robot_idl/__init__.py"
    COMMENT "Preparing fan_robot_idl.interpreter abi3 module"
    VERBATIM
  )
  add_custom_target(fan_robot_idl_python_module ALL
    DEPENDS "${python_build_module}"
  )

  if(ament_cmake_FOUND)
    ament_get_python_install_dir(python_install_dir)
    ament_python_install_package(
      fan_robot_idl
      PACKAGE_DIR python/fan_robot_idl
    )
  else()
    set(python_install_dir
        "${CMAKE_INSTALL_LIBDIR}/python${Python_VERSION_MAJOR}.${Python_VERSION_MINOR}/site-packages")
    install(
      FILES python/fan_robot_idl/__init__.py
      DESTINATION "${python_install_dir}/fan_robot_idl"
    )
  endif()

  install(
    FILES "${python_build_module}"
    DESTINATION "${python_install_dir}/fan_robot_idl"
  )
endif()

if(BUILD_TESTING)
  enable_language(CXX)

  add_executable(test_interpreter test/test_interpreter.c)
  add_dependencies(test_interpreter fan_robot_idl_rust_artifacts)
  target_include_directories(test_interpreter PRIVATE "${generated_include_dir}")
  target_link_libraries(test_interpreter PRIVATE fan_robot_idl_interpreter_native)
  set_target_properties(test_interpreter PROPERTIES
    BUILD_RPATH "${rust_profile_dir}"
  )
  add_test(NAME interpreter_c COMMAND test_interpreter)

  add_executable(test_interpreter_cpp test/test_interpreter_cpp.cpp)
  add_dependencies(test_interpreter_cpp fan_robot_idl_rust_artifacts)
  target_include_directories(test_interpreter_cpp PRIVATE "${generated_include_dir}")
  target_link_libraries(test_interpreter_cpp PRIVATE fan_robot_idl_interpreter_native)
  set_target_properties(test_interpreter_cpp PROPERTIES
    BUILD_RPATH "${rust_profile_dir}"
    CXX_STANDARD 17
    CXX_STANDARD_REQUIRED ON
  )
  add_test(NAME interpreter_cpp COMMAND test_interpreter_cpp)

  add_test(
    NAME interpreter_rust
    COMMAND "${CMAKE_COMMAND}" -E env
      "CARGO_TARGET_DIR=${cargo_target_dir}"
      "${CARGO_EXECUTABLE}" test -p fan_robot_idl_core ${cargo_profile_args}
  )
  set_tests_properties(interpreter_rust PROPERTIES
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
  )

  if(FAN_ROBOT_IDL_BUILD_PYTHON)
    add_test(
      NAME interpreter_python
      COMMAND "${CMAKE_COMMAND}" -E env
        "PYTHONPATH=${CMAKE_CURRENT_BINARY_DIR}/python"
        "${Python_EXECUTABLE}" -m pytest -q
        "${CMAKE_CURRENT_SOURCE_DIR}/test/test_python.py"
    )
  endif()
endif()

if(ament_cmake_FOUND)
  ament_export_include_directories(include)
  ament_export_libraries(fan_robot_idl_interpreter)
  ament_package()
else()
  message(STATUS "ament_cmake not found; configuring standalone CMake build")
endif()
