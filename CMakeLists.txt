cmake_minimum_required(VERSION 3.12)
project(plugin_example VERSION 1.0 LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if (WIN32)
    set(XPLANE_PATH "C:\\X-Plane\\X-Plane 12 - Testing (Experimental)")
elseif (APPLE)
    set(CMAKE_OSX_ARCHITECTURES "x86_64;arm64" CACHE STRING "Build architectures for Mac OS X" FORCE)
    set(CMAKE_OSX_DEPLOYMENT_TARGET "10.13" CACHE STRING "Minimum macOS version" FORCE)
    set(XPLANE_PATH "$ENV{HOME}/X-Plane 12")
elseif (UNIX)
    set(XPLANE_PATH "$ENV{HOME}/X-Plane 12")
endif ()

# Set to where the X-Plane SDK is
set(SDK_ROOT "${PROJECT_SOURCE_DIR}/SDK")
include(xplm.cmake)

use_static_libc() # Force linking against static runtime libs, this function comes from xplm.cmake
find_xplane_sdk(${SDK_ROOT} 410) # Also from xplm.cmake

find_package(OpenGL REQUIRED)

# add_xplane_plugin is another function from xplm.cmake that sets up a library target that produces an X-Plane plugin
add_xplane_plugin(${PROJECT_NAME}
        src/main.cpp
        src/PID.h
        src/RateLimiter.h
)

target_link_libraries(${PROJECT_NAME} PUBLIC xplm ${CMAKE_DL_LIBS} ${OPENGL_LIBRARIES})

string(TOUPPER ${CMAKE_BUILD_TYPE} BUILD_TYPE_UPPER)
if (BUILD_TYPE_UPPER STREQUAL "DEBUG")
    message(STATUS "Copying plugin to X-Plane path ${XPLANE_PATH}")
    set(PLUGIN_TARGET_PATH "${XPLANE_PATH}/Resources/plugins/${PROJECT_NAME}")

    add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E rm -rf "${PLUGIN_TARGET_PATH}"
            COMMAND ${CMAKE_COMMAND} -E copy_directory "${PROJECT_SOURCE_DIR}/build/${PROJECT_NAME}" "${PLUGIN_TARGET_PATH}"
            COMMENT "Creating directory structure and copying plugin to ${PLUGIN_TARGET_PATH}"
    )
endif ()