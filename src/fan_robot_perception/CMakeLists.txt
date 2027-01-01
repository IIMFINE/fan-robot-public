cmake_minimum_required(VERSION 3.22)

project(fan_robot_perception VERSION 0.1.0 LANGUAGES C CXX)

include(FetchContent)
include(GNUInstallDirs)

option(FAN_ROBOT_PERCEPTION_BUILD_RUNTIME "Build camera and Zenoh runtime" ON)
option(FAN_ROBOT_PERCEPTION_FETCH_DEPS "Fetch missing lightweight dependencies" ON)
option(FAN_ROBOT_PERCEPTION_BUILD_TESTS "Build host-side tests" ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp CONFIG REQUIRED)
find_package(fan_robot_idl_interpreter CONFIG REQUIRED)
find_package(fan_robot_msg CONFIG REQUIRED)
find_package(tomlplusplus 3.3 CONFIG REQUIRED)

find_package(OpenCV 4.7 REQUIRED COMPONENTS
    core
    imgproc
    imgcodecs
    calib3d
    aruco
    video
    videoio
)

find_package(nlohmann_json 3.10 QUIET)
if(NOT nlohmann_json_FOUND)
    if(NOT FAN_ROBOT_PERCEPTION_FETCH_DEPS)
        message(FATAL_ERROR "nlohmann_json was not found")
    endif()
    set(JSON_BuildTests OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(
        nlohmann_json
        GIT_REPOSITORY https://github.com/nlohmann/json.git
        GIT_TAG v3.11.3
        GIT_SHALLOW TRUE
    )
    FetchContent_MakeAvailable(nlohmann_json)
endif()

find_package(httplib CONFIG QUIET)
if(NOT TARGET httplib::httplib)
    find_package(PkgConfig QUIET)
    if(PkgConfig_FOUND)
        pkg_check_modules(CPP_HTTPLIB QUIET IMPORTED_TARGET cpp-httplib)
        if(TARGET PkgConfig::CPP_HTTPLIB)
            add_library(httplib::httplib ALIAS PkgConfig::CPP_HTTPLIB)
        endif()
    endif()
endif()
if(NOT TARGET httplib::httplib)
    if(NOT FAN_ROBOT_PERCEPTION_FETCH_DEPS)
        message(FATAL_ERROR "cpp-httplib was not found")
    endif()
    set(HTTPLIB_COMPILE OFF CACHE BOOL "" FORCE)
    set(HTTPLIB_TEST OFF CACHE BOOL "" FORCE)
    set(HTTPLIB_EXAMPLES OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(
        cpp_httplib
        GIT_REPOSITORY https://github.com/yhirose/cpp-httplib.git
        GIT_TAG v0.52.0
        GIT_SHALLOW TRUE
    )
    FetchContent_MakeAvailable(cpp_httplib)
endif()

add_library(fan_robot_perception_core
    src/camera.cpp
    src/checkerboard.cpp
    src/config.cpp
    src/ball_calibration.cpp
    src/ball_detector.cpp
    src/observation.cpp
    src/pose_estimator.cpp
    src/apriltag_detector.cpp
    src/perception_source.cpp
    src/tracker.cpp
    src/transforms.cpp
)
target_include_directories(fan_robot_perception_core
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
        ${OpenCV_INCLUDE_DIRS}
)
target_include_directories(fan_robot_perception_core
    PRIVATE ${fan_robot_idl_interpreter_INCLUDE_DIRS}
)
target_link_libraries(fan_robot_perception_core
    PUBLIC ${OpenCV_LIBS} nlohmann_json::nlohmann_json
    PRIVATE
        tomlplusplus::tomlplusplus
        ament_index_cpp::ament_index_cpp
        ${fan_robot_idl_interpreter_LIBRARIES}
)
target_compile_options(fan_robot_perception_core PRIVATE -Wall -Wextra -Wpedantic)

add_executable(fan_robot_camera_calibration src/calibrate_camera_main.cpp)
target_link_libraries(fan_robot_camera_calibration
    PRIVATE fan_robot_perception_core ament_index_cpp::ament_index_cpp
)
target_compile_options(fan_robot_camera_calibration PRIVATE -Wall -Wextra -Wpedantic)

add_library(fan_robot_capture_monitor
    src/capture_monitor.cpp
)
target_include_directories(fan_robot_capture_monitor
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
target_link_libraries(fan_robot_capture_monitor
    PUBLIC nlohmann_json::nlohmann_json
    PRIVATE httplib::httplib
)
target_compile_options(fan_robot_capture_monitor PRIVATE -Wall -Wextra -Wpedantic)

add_executable(fan_robot_capture_board src/capture_board_main.cpp)
target_link_libraries(fan_robot_capture_board
    PRIVATE fan_robot_perception_core fan_robot_capture_monitor
            ament_index_cpp::ament_index_cpp
)
target_compile_options(fan_robot_capture_board PRIVATE -Wall -Wextra -Wpedantic)

add_executable(fan_robot_world_calibration src/calibrate_world.cpp)
target_link_libraries(fan_robot_world_calibration PRIVATE fan_robot_perception_core)
target_compile_options(fan_robot_world_calibration PRIVATE -Wall -Wextra -Wpedantic)

add_executable(fan_robot_ball_calibration src/calibrate_ball_main.cpp)
add_executable(fan_robot_ball_capture src/capture_ball_main.cpp)
target_link_libraries(fan_robot_ball_capture
    PRIVATE fan_robot_perception_core fan_robot_capture_monitor
            ament_index_cpp::ament_index_cpp
)
target_compile_options(fan_robot_ball_capture PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(fan_robot_ball_calibration
    PRIVATE fan_robot_perception_core ament_index_cpp::ament_index_cpp
)
target_compile_options(fan_robot_ball_calibration PRIVATE -Wall -Wextra -Wpedantic)

if(FAN_ROBOT_PERCEPTION_BUILD_RUNTIME)
    find_package(zenohc 1.8 CONFIG REQUIRED)
    find_package(zenohcxx 1.8 CONFIG REQUIRED)

    add_library(fan_robot_perception_transport src/publisher.cpp)
    target_include_directories(fan_robot_perception_transport PUBLIC include)
    target_link_libraries(fan_robot_perception_transport
        PUBLIC fan_robot_perception_core
        PRIVATE zenohcxx zenohc::static
    )
    target_compile_definitions(fan_robot_perception_transport PRIVATE ZENOHCXX_ZENOHC)
    target_compile_options(fan_robot_perception_transport
        PRIVATE -Wall -Wextra -Wno-pedantic -Wno-missing-field-initializers
    )

    add_executable(fan_robot_perception src/main.cpp)
    target_link_libraries(fan_robot_perception
        PRIVATE
            fan_robot_perception_core
            fan_robot_perception_transport
            ament_index_cpp::ament_index_cpp
    )
    target_compile_options(fan_robot_perception PRIVATE -Wall -Wextra -Wpedantic)

    install(TARGETS fan_robot_perception RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
endif()

install(TARGETS fan_robot_capture_monitor
    EXPORT fan_robot_capture_monitor_targets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
)
install(TARGETS fan_robot_capture_board fan_robot_camera_calibration
    fan_robot_world_calibration fan_robot_ball_calibration fan_robot_ball_capture
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(FILES config/default.toml config/camera_calibration.toml
    config/ball_calibration_preset.toml
    DESTINATION ${CMAKE_INSTALL_DATADIR}/fan_robot_perception/config
)

if(FAN_ROBOT_PERCEPTION_BUILD_TESTS)
    enable_testing()
    add_executable(fan_robot_perception_tests test/test_main.cpp)
    target_link_libraries(fan_robot_perception_tests PRIVATE fan_robot_perception_core tomlplusplus::tomlplusplus)
    target_compile_definitions(fan_robot_perception_tests PRIVATE
        FAN_ROBOT_PERCEPTION_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
    )
    target_compile_options(fan_robot_perception_tests PRIVATE -Wall -Wextra -Wpedantic)
    add_test(NAME fan_robot_perception_tests COMMAND fan_robot_perception_tests)

    add_executable(fan_robot_checkerboard_tests test/test_checkerboard.cpp)
    target_link_libraries(fan_robot_checkerboard_tests
        PRIVATE fan_robot_perception_core
    )
    target_compile_options(fan_robot_checkerboard_tests
        PRIVATE -Wall -Wextra -Wpedantic
    )
    add_test(NAME fan_robot_checkerboard_tests
             COMMAND fan_robot_checkerboard_tests)

    if(FAN_ROBOT_PERCEPTION_BUILD_RUNTIME)
        add_executable(fan_robot_perception_image_service_tests
            test/test_image_service.cpp
        )
        target_link_libraries(fan_robot_perception_image_service_tests
            PRIVATE fan_robot_perception_transport zenohcxx zenohc::static
        )
        target_compile_definitions(fan_robot_perception_image_service_tests
            PRIVATE ZENOHCXX_ZENOHC
        )
        target_compile_options(fan_robot_perception_image_service_tests
            PRIVATE -Wall -Wextra -Wno-pedantic -Wno-missing-field-initializers
        )
        add_test(NAME fan_robot_perception_image_service_tests
                 COMMAND fan_robot_perception_image_service_tests)
    endif()
endif()

ament_package()
