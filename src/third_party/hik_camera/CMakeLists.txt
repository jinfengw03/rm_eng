cmake_minimum_required(VERSION 3.8)
project(hik_camera)

## Use C++17 for ROS 2 Humble compatibility
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

## By adding -Wall and -Werror, the compiler does not ignore warnings anymore,
## enforcing cleaner code.
add_definitions(-Wall -Werror)

## Export compile commands for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Proprietary Hikvision MVS SDK binaries are not redistributed in this repository.
# Install the official Hikvision / Hikrobot MVS SDK (default: /opt/MVS) or pass
# -DHIK_MVS_ROOT=/path/to/MVS (or set HIK_MVS_ROOT in the environment).
if(NOT DEFINED HIK_MVS_ROOT)
  if(DEFINED ENV{HIK_MVS_ROOT})
    set(HIK_MVS_ROOT "$ENV{HIK_MVS_ROOT}")
  else()
    set(HIK_MVS_ROOT "/opt/MVS")
  endif()
endif()

if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64")
  set(HIK_MVS_LIB_SUBDIRS "lib/64" "lib/amd64")
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
  set(HIK_MVS_LIB_SUBDIRS "lib/aarch64" "lib/arm64")
else()
  message(FATAL_ERROR "Unsupported host system architecture: ${CMAKE_SYSTEM_PROCESSOR}")
endif()

find_path(HIK_MVS_INCLUDE_DIR
  NAMES MvCameraControl.h
  HINTS "${HIK_MVS_ROOT}/include"
)

find_library(HIK_MVS_CAMERA_CONTROL_LIB
  NAMES MvCameraControl
  HINTS "${HIK_MVS_ROOT}"
  PATH_SUFFIXES ${HIK_MVS_LIB_SUBDIRS}
)

if(NOT HIK_MVS_INCLUDE_DIR OR NOT HIK_MVS_CAMERA_CONTROL_LIB)
  message(FATAL_ERROR
    "Hikvision MVS SDK not found under '${HIK_MVS_ROOT}'. "
    "Install the official Hikvision/Hikrobot MVS SDK and set HIK_MVS_ROOT if needed. "
    "This package is excluded from default builds via COLCON_IGNORE."
  )
endif()

get_filename_component(HIK_MVS_LIB_DIR "${HIK_MVS_CAMERA_CONTROL_LIB}" DIRECTORY)

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/hik_camera_node.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC "${HIK_MVS_INCLUDE_DIR}")
target_link_directories(${PROJECT_NAME} PUBLIC "${HIK_MVS_LIB_DIR}")

target_link_libraries(${PROJECT_NAME}
  FormatConversion
  MediaProcess
  MvCameraControl
  MVRender
  MvUsb3vTL
)

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN hik_camera::HikCameraNode
  EXECUTABLE ${PROJECT_NAME}_node
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  list(APPEND AMENT_LINT_AUTO_EXCLUDE
    ament_cmake_copyright
    ament_cmake_cpplint
    ament_cmake_uncrustify
  )
  ament_lint_auto_find_test_dependencies()
endif()

ament_auto_package(
  INSTALL_TO_SHARE
  config
  launch
)
