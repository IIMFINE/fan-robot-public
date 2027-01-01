cmake_minimum_required(VERSION 3.22)
project(fan_robot_hal VERSION 0.1.0 LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
include(FetchContent)
find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(fan_robot_idl_interpreter REQUIRED)
find_package(fan_robot_msg REQUIRED)
find_package(tomlplusplus 3.3 CONFIG REQUIRED)
find_package(nlohmann_json 3.10 REQUIRED)
find_package(zenohc 1.8 CONFIG REQUIRED)
find_package(zenohcxx 1.8 CONFIG REQUIRED)

add_library(fan_robot_hal_core src/communication.cpp src/config.cpp src/device_registry.cpp
  src/controller.cpp src/mock_devices.cpp src/zero_calibration.cpp
  src/servo_command.cpp src/feetech_servo.cpp src/mock_servo.cpp)
target_include_directories(fan_robot_hal_core PUBLIC include)
target_include_directories(fan_robot_hal_core PRIVATE ${fan_robot_idl_interpreter_INCLUDE_DIRS})
target_link_libraries(fan_robot_hal_core PUBLIC nlohmann_json::nlohmann_json
  PRIVATE tomlplusplus::tomlplusplus ament_index_cpp::ament_index_cpp ${fan_robot_idl_interpreter_LIBRARIES}
  zenohcxx zenohc::static)
target_compile_definitions(fan_robot_hal_core PRIVATE ZENOHCXX_ZENOHC)
target_compile_options(fan_robot_hal_core PRIVATE -Wall -Wextra -Wpedantic)

# Both backends are always available; the HAL configuration selects one at runtime.
FetchContent_Declare(scservo
  GIT_REPOSITORY https://github.com/adityakamath/SCServo_Linux.git
  GIT_TAG 2933249d6965ff705e8da30c3777b429524b0413)
FetchContent_MakeAvailable(scservo)
add_library(fan_robot_hal_hardware src/hardware.cpp src/serial.cpp src/scservo_bus.cpp
  src/servo_registry.cpp
  src/feetech_sdk_thread.cpp src/feetech_sdk_adapter.cpp
  src/esp32_fan_output.cpp ../fan_robot_esp32/components/fan_protocol/fan_protocol.c)
target_include_directories(fan_robot_hal_hardware PUBLIC include
  PRIVATE ../fan_robot_esp32/components/fan_protocol/include)
target_link_libraries(fan_robot_hal_hardware PUBLIC fan_robot_hal_core PRIVATE SCServo)
target_compile_options(fan_robot_hal_hardware PRIVATE -Wall -Wextra -Wpedantic)

add_executable(fan_robot_hal src/main.cpp)
target_link_libraries(fan_robot_hal PRIVATE fan_robot_hal_hardware)
add_executable(fan_robot_hal_calibrate_zero src/calibrate_zero_main.cpp)
target_link_libraries(fan_robot_hal_calibrate_zero PRIVATE fan_robot_hal_hardware)
target_compile_options(fan_robot_hal_calibrate_zero PRIVATE -Wall -Wextra -Wpedantic)
install(TARGETS fan_robot_hal fan_robot_hal_calibrate_zero RUNTIME DESTINATION bin)
# Machine-specific files written under config/calibration must not be packaged.
install(FILES config/default.toml config/mock.toml DESTINATION share/${PROJECT_NAME}/config)
if(BUILD_TESTING)
  enable_testing()
  add_executable(fan_robot_hal_tests test/test_controller.cpp)
  target_link_libraries(fan_robot_hal_tests PRIVATE fan_robot_hal_core)
  add_test(NAME fan_robot_hal_tests COMMAND fan_robot_hal_tests)
  set_tests_properties(fan_robot_hal_tests PROPERTIES TIMEOUT 30)
  add_executable(fan_robot_hal_zero_calibration_tests test/test_zero_calibration.cpp)
  target_link_libraries(fan_robot_hal_zero_calibration_tests PRIVATE fan_robot_hal_core tomlplusplus::tomlplusplus)
  add_test(NAME fan_robot_hal_zero_calibration_tests COMMAND fan_robot_hal_zero_calibration_tests)
  set_tests_properties(fan_robot_hal_zero_calibration_tests PROPERTIES TIMEOUT 30)
  add_executable(fan_robot_hal_hardware_tests test/test_hardware.cpp)
  target_link_libraries(fan_robot_hal_hardware_tests PRIVATE fan_robot_hal_hardware)
  add_test(NAME fan_robot_hal_hardware_tests COMMAND fan_robot_hal_hardware_tests)
  set_tests_properties(fan_robot_hal_hardware_tests PROPERTIES TIMEOUT 30)
  add_executable(fan_robot_hal_serial_tests test/test_serial.cpp)
  target_link_libraries(fan_robot_hal_serial_tests PRIVATE fan_robot_hal_hardware util)
  add_test(NAME fan_robot_hal_serial_tests COMMAND fan_robot_hal_serial_tests)
  set_tests_properties(fan_robot_hal_serial_tests PROPERTIES TIMEOUT 30)
  add_executable(fan_robot_hal_scservo_bus_tests test/test_scservo_bus.cpp)
  target_link_libraries(fan_robot_hal_scservo_bus_tests PRIVATE fan_robot_hal_hardware util)
  add_test(NAME fan_robot_hal_scservo_bus_tests COMMAND fan_robot_hal_scservo_bus_tests)
  set_tests_properties(fan_robot_hal_scservo_bus_tests PROPERTIES TIMEOUT 30)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(NAME fan_robot_hal_zero_calibration_cli_tests
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_zero_calibration_cli.py
    $<TARGET_FILE:fan_robot_hal_calibrate_zero> $<TARGET_FILE:fan_robot_hal>
    ${CMAKE_CURRENT_SOURCE_DIR}/config/default.toml)
  set_tests_properties(fan_robot_hal_zero_calibration_cli_tests PROPERTIES TIMEOUT 90)
endif()
ament_package()
