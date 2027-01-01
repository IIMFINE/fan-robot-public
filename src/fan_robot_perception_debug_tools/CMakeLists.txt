cmake_minimum_required(VERSION 3.22)

project(fan_robot_perception_debug_tools VERSION 0.1.0 LANGUAGES C CXX)

include(FetchContent)
include(GNUInstallDirs)

option(FAN_ROBOT_PERCEPTION_DEBUG_TOOLS_BUILD_RUNTIME
       "Build the Zenoh subscriber and HTTP viewer" ON)
option(FAN_ROBOT_PERCEPTION_DEBUG_TOOLS_FETCH_DEPS
       "Fetch missing third-party dependencies" ON)
option(FAN_ROBOT_PERCEPTION_DEBUG_TOOLS_BUILD_TESTS "Build host-side tests" ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp CONFIG REQUIRED)
find_package(fan_robot_idl_interpreter CONFIG REQUIRED)
find_package(fan_robot_msg CONFIG REQUIRED)
find_package(nlohmann_json 3.10 QUIET)
if(NOT nlohmann_json_FOUND)
    if(NOT FAN_ROBOT_PERCEPTION_DEBUG_TOOLS_FETCH_DEPS)
        message(FATAL_ERROR "nlohmann_json was not found")
    endif()
    set(JSON_BuildTests OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(
        nlohmann_json
        GIT_REPOSITORY https://github.com/nlohmann/json.git
        GIT_TAG v3.11.3
        GIT_SHALLOW TRUE
        UPDATE_DISCONNECTED TRUE
    )
    FetchContent_MakeAvailable(nlohmann_json)
endif()

add_library(fan_robot_perception_debug_core
    src/camera_image_store.cpp
    src/observation_store.cpp
    src/zenoh_messages.cpp
)
target_include_directories(fan_robot_perception_debug_core
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
target_include_directories(fan_robot_perception_debug_core
    PRIVATE ${fan_robot_idl_interpreter_INCLUDE_DIRS}
)
target_link_libraries(fan_robot_perception_debug_core
    PUBLIC nlohmann_json::nlohmann_json
    PRIVATE
        ament_index_cpp::ament_index_cpp
        ${fan_robot_idl_interpreter_LIBRARIES}
)
target_compile_options(fan_robot_perception_debug_core
    PRIVATE -Wall -Wextra -Wpedantic
)

if(FAN_ROBOT_PERCEPTION_DEBUG_TOOLS_BUILD_RUNTIME)
    find_package(OpenCV 4.7 REQUIRED COMPONENTS core imgcodecs imgproc)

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
        if(NOT FAN_ROBOT_PERCEPTION_DEBUG_TOOLS_FETCH_DEPS)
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
            UPDATE_DISCONNECTED TRUE
        )
        FetchContent_MakeAvailable(cpp_httplib)
    endif()

    find_package(zenohc 1.8 CONFIG REQUIRED)
    find_package(zenohcxx 1.8 CONFIG REQUIRED)

    add_executable(fan_robot_perception_debug_tools
        src/debug_server.cpp
        src/main.cpp
    )
    target_link_libraries(fan_robot_perception_debug_tools
        PRIVATE
            fan_robot_perception_debug_core
            ament_index_cpp::ament_index_cpp
            httplib::httplib
            zenohcxx
            zenohc::static
            ${OpenCV_LIBS}
    )
    target_include_directories(fan_robot_perception_debug_tools
        PRIVATE ${OpenCV_INCLUDE_DIRS}
    )
    target_compile_definitions(fan_robot_perception_debug_tools
        PRIVATE ZENOHCXX_ZENOHC
    )
    target_compile_options(fan_robot_perception_debug_tools
        PRIVATE -Wall -Wextra -Wno-pedantic -Wno-missing-field-initializers
    )
    install(TARGETS fan_robot_perception_debug_tools
        RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    )
endif()

install(DIRECTORY web DESTINATION
    ${CMAKE_INSTALL_DATADIR}/fan_robot_perception_debug_tools
)

if(FAN_ROBOT_PERCEPTION_DEBUG_TOOLS_BUILD_TESTS)
    enable_testing()
    add_executable(fan_robot_perception_debug_tools_tests test/test_main.cpp)
    target_link_libraries(fan_robot_perception_debug_tools_tests
        PRIVATE fan_robot_perception_debug_core
    )
    target_compile_options(fan_robot_perception_debug_tools_tests
        PRIVATE -Wall -Wextra -Wpedantic
    )
    add_test(NAME fan_robot_perception_debug_tools_tests
             COMMAND fan_robot_perception_debug_tools_tests)
endif()

ament_package()
