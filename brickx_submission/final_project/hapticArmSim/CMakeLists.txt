cmake_minimum_required(VERSION 3.16)
project(moteus_haptics LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# CHAI3D_ROOT is also used as a search prefix by find_package (harmless here)
if(POLICY CMP0144)
  cmake_policy(SET CMP0144 NEW)
endif()

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

# ------------------------------------------------------------------------------
# User-configurable locations
#   -DCHAI3D_ROOT=/path/to/chai3d        (source tree, already built in <root>/build)
#   -DMOTEUS_ROOT=/path/to/moteus        (mjbots/moteus clone; downloaded if unset)
# ------------------------------------------------------------------------------
set(CHAI3D_ROOT "" CACHE PATH "CHAI3D source tree (built in <CHAI3D_ROOT>/build, or set CHAI3D_BUILD_DIR)")
set(CHAI3D_BUILD_DIR "" CACHE PATH "CHAI3D build directory (defaults to <CHAI3D_ROOT>/build)")
set(MOTEUS_ROOT "" CACHE PATH "mjbots/moteus clone; leave empty to download it automatically")
option(USE_CHAI3D_GLFW "Use the GLFW bundled with CHAI3D instead of the system GLFW" OFF)

if(CHAI3D_ROOT AND NOT CHAI3D_BUILD_DIR)
  set(CHAI3D_BUILD_DIR "${CHAI3D_ROOT}/build")
endif()

# ------------------------------------------------------------------------------
# 1) Hardware I/O layer: serial port, fdcanusb, Arduino.
#    No CHAI3D / OpenGL dependency, no <windows.h> in any header.
# ------------------------------------------------------------------------------
set(HAPTICS_IO_SOURCES
  src/Platform.cpp
  src/Fdcanusb.cpp
  src/ArduinoHaptic.cpp
)
if(WIN32)
  list(APPEND HAPTICS_IO_SOURCES src/SerialPortWin32.cpp)
else()
  list(APPEND HAPTICS_IO_SOURCES src/SerialPortPosix.cpp)
endif()

add_library(haptics_io STATIC ${HAPTICS_IO_SOURCES})
target_include_directories(haptics_io PUBLIC src)
if(WIN32)
  target_link_libraries(haptics_io PUBLIC winmm)
else()
  find_package(Threads REQUIRED)
  target_link_libraries(haptics_io PUBLIC Threads::Threads)
endif()

# ------------------------------------------------------------------------------
# 2) moteus protocol header (header-only)
# ------------------------------------------------------------------------------
if(NOT MOTEUS_ROOT)
  include(FetchContent)
  message(STATUS "MOTEUS_ROOT not set - downloading mjbots/moteus (set -DMOTEUS_ROOT=... to use a local copy)")
  FetchContent_Declare(moteus_src
    GIT_REPOSITORY https://github.com/mjbots/moteus.git
    GIT_TAG        main
    GIT_SHALLOW    TRUE)
  FetchContent_MakeAvailable(moteus_src)
  set(MOTEUS_ROOT "${moteus_src_SOURCE_DIR}")
endif()

set(MOTEUS_CPP_DIR "${MOTEUS_ROOT}/lib/cpp")
if(NOT EXISTS "${MOTEUS_CPP_DIR}/mjbots/moteus/moteus_protocol.h")
  message(FATAL_ERROR "moteus_protocol.h not found under ${MOTEUS_CPP_DIR}/mjbots/moteus. "
                      "Set -DMOTEUS_ROOT to the root of the mjbots/moteus repository.")
endif()

# ------------------------------------------------------------------------------
# 3) CHAI3D
# ------------------------------------------------------------------------------
add_library(chai3d_dep INTERFACE)

set(_chai3d_found FALSE)
if(CHAI3D_BUILD_DIR)
  # CHAI3D's own build exports chai3dConfig.cmake into its build directory
  find_package(chai3d CONFIG QUIET HINTS "${CHAI3D_BUILD_DIR}" NO_DEFAULT_PATH)
  if(chai3d_FOUND)
    set(_chai3d_found TRUE)
    target_include_directories(chai3d_dep INTERFACE ${CHAI3D_INCLUDE_DIRS})
    target_link_directories(chai3d_dep INTERFACE ${CHAI3D_LIBRARY_DIRS})
    target_link_libraries(chai3d_dep INTERFACE ${CHAI3D_LIBRARIES})
  endif()
endif()

if(NOT _chai3d_found)
  # Manual fallback: point straight at the source tree + built static library
  if(NOT CHAI3D_ROOT)
    message(FATAL_ERROR "CHAI3D not found. Build CHAI3D first, then configure with -DCHAI3D_ROOT=/path/to/chai3d")
  endif()
  find_library(CHAI3D_LIB chai3d
    HINTS "${CHAI3D_BUILD_DIR}" "${CHAI3D_ROOT}/lib/lin-${CMAKE_SYSTEM_PROCESSOR}" "${CHAI3D_ROOT}/lib"
    NO_DEFAULT_PATH)
  if(NOT CHAI3D_LIB)
    message(FATAL_ERROR "libchai3d not found. Build it (cd ${CHAI3D_ROOT} && mkdir build && cd build && cmake .. && make -j) "
                        "or set -DCHAI3D_BUILD_DIR.")
  endif()
  find_package(OpenGL REQUIRED)
  target_include_directories(chai3d_dep INTERFACE
    "${CHAI3D_ROOT}/src" "${CHAI3D_ROOT}/externals/Eigen" "${CHAI3D_ROOT}/externals/glew/include")
  target_link_libraries(chai3d_dep INTERFACE ${CHAI3D_LIB} ${OPENGL_LIBRARIES})
  if(UNIX AND NOT APPLE)
    # CHAI3D bundles Force Dimension (DHD/DRD) libraries on Linux
    target_link_directories(chai3d_dep INTERFACE "${CHAI3D_ROOT}/externals/DHD/lib/lin-${CMAKE_SYSTEM_PROCESSOR}")
    target_link_libraries(chai3d_dep INTERFACE drd usb-1.0 rt pthread dl asound)
  elseif(WIN32)
    target_link_libraries(chai3d_dep INTERFACE winmm)
  endif()
endif()

# Preprocessor platform switches that CHAI3D's headers expect
if(UNIX AND NOT APPLE)
  target_compile_definitions(chai3d_dep INTERFACE LINUX GLEW_STATIC)
elseif(WIN32)
  target_compile_definitions(chai3d_dep INTERFACE GLEW_STATIC _CRT_SECURE_NO_DEPRECATE)
  if(CMAKE_SIZEOF_VOID_P EQUAL 8)
    target_compile_definitions(chai3d_dep INTERFACE WIN64)
  else()
    target_compile_definitions(chai3d_dep INTERFACE WIN32)
  endif()
endif()

# ------------------------------------------------------------------------------
# 4) GLFW
# ------------------------------------------------------------------------------
add_library(glfw_dep INTERFACE)
if(USE_CHAI3D_GLFW)
  find_library(CHAI3D_GLFW_LIB glfw
    HINTS "${CHAI3D_BUILD_DIR}/extras/GLFW" "${CHAI3D_BUILD_DIR}" NO_DEFAULT_PATH)
  if(NOT CHAI3D_GLFW_LIB OR NOT EXISTS "${CHAI3D_ROOT}/extras/GLFW/include/GLFW/glfw3.h")
    message(FATAL_ERROR "CHAI3D's bundled GLFW was not found under ${CHAI3D_BUILD_DIR}/extras/GLFW")
  endif()
  target_include_directories(glfw_dep INTERFACE "${CHAI3D_ROOT}/extras/GLFW/include")
  target_link_libraries(glfw_dep INTERFACE ${CHAI3D_GLFW_LIB})
  if(UNIX AND NOT APPLE)
    target_link_libraries(glfw_dep INTERFACE X11 Xcursor Xrandr Xinerama)
  endif()
else()
  find_package(glfw3 3.3 REQUIRED)   # Ubuntu: sudo apt install libglfw3-dev
  target_link_libraries(glfw_dep INTERFACE glfw)
endif()

# ------------------------------------------------------------------------------
# 5) CHAI3D haptic device wrapping the three moteus motors
# ------------------------------------------------------------------------------
add_library(moteus_arm_device STATIC src/cMoteusArmDevice.cpp)
target_include_directories(moteus_arm_device PUBLIC src "${MOTEUS_CPP_DIR}")
target_link_libraries(moteus_arm_device PUBLIC haptics_io chai3d_dep)

# ------------------------------------------------------------------------------
# 6) The application
# ------------------------------------------------------------------------------
add_executable(haptic_scene src/main.cpp)
target_link_libraries(haptic_scene PRIVATE moteus_arm_device haptics_io chai3d_dep glfw_dep)

if(MSVC)
  target_compile_options(haptic_scene PRIVATE /EHsc)
  target_compile_options(moteus_arm_device PRIVATE /EHsc)
else()
  foreach(t haptics_io moteus_arm_device haptic_scene)
    target_compile_options(${t} PRIVATE -Wall -Wno-deprecated -Wno-unused-variable)
  endforeach()
endif()
