cmake_minimum_required(VERSION 3.22)

project(mcp_ros2 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE
      Release
      CACHE STRING "Build type" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(action_msgs REQUIRED)
# The std::filesystem API reached Jazzy in ament_index_cpp 1.8.3.
find_package(ament_index_cpp 1.8.3 REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rcl REQUIRED)
find_package(rcl_action REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
# The generic action client reached Jazzy in rclcpp_action 28.1.18.
if(rclcpp_action_VERSION VERSION_LESS 28.1.18)
  message(
    FATAL_ERROR
      "mcp_ros2 needs rclcpp_action 28.1.18 or later, for its generic action "
      "client; found ${rclcpp_action_VERSION}. Update ROS 2.")
endif()
find_package(rcpputils REQUIRED)
find_package(rmw REQUIRED)
find_package(rosidl_runtime_c REQUIRED)
find_package(rosidl_runtime_cpp REQUIRED)
find_package(rosidl_typesupport_cpp REQUIRED)
find_package(rosidl_typesupport_introspection_cpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
# PNG compression for the images the server returns.
find_package(ZLIB REQUIRED)

ament_package_xml()

# The MCP C++ SDK 0.5.0: the installed package, otherwise a copy fetched from
# GitHub. Debian package builds, such as the ROS build farm's, set
# FETCHCONTENT_FULLY_DISCONNECTED; there the installed package is required.
option(MCP_ROS2_FETCH_SDK "Fetch the MCP C++ SDK when it is not installed" ON)
if(MCP_ROS2_FETCH_SDK AND NOT FETCHCONTENT_FULLY_DISCONNECTED)
  find_package(mcp-cpp-sdk 0.5.0 CONFIG QUIET)
else()
  find_package(mcp-cpp-sdk 0.5.0 CONFIG REQUIRED)
endif()
if(mcp-cpp-sdk_FOUND)
  if(TARGET mcp::sdk)
    set(_mcp_sdk mcp::sdk)
  else()
    set(_mcp_sdk mcp::sdk_static)
  endif()
else()
  set(MCP_ROS2_SDK_GIT_TAG
      "v0.5.0"
      CACHE STRING "mcp-cpp-sdk commit or tag to fetch")
  set(MCP_CPP_SDK_BUILD_SHARED
      OFF
      CACHE BOOL "" FORCE)
  include(FetchContent)
  FetchContent_Declare(
    mcp-cpp-sdk
    GIT_REPOSITORY https://github.com/yurirocha15/mcp-cpp-sdk.git
    GIT_TAG ${MCP_ROS2_SDK_GIT_TAG})
  # Do not build the SDK's tests as part of this package.
  set(BUILD_TESTING OFF)
  FetchContent_MakeAvailable(mcp-cpp-sdk)
  unset(BUILD_TESTING)
  set(_mcp_sdk mcp::sdk_static)
endif()

configure_file(src/version.hpp.in
               "${CMAKE_CURRENT_BINARY_DIR}/generated/version.hpp" @ONLY)

add_library(
  mcp_ros2_core STATIC
  src/access.cpp
  src/diagnosis.cpp
  src/image.cpp
  src/message_json.cpp
  src/options.cpp
  src/packages.cpp
  src/processes.cpp
  src/ros_bridge.cpp
  src/server.cpp
  src/type_support.cpp)
target_include_directories(
  mcp_ros2_core PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/src"
                       "${CMAKE_CURRENT_BINARY_DIR}/generated")
target_link_libraries(
  mcp_ros2_core
  PUBLIC
    ${_mcp_sdk}
    ${action_msgs_TARGETS}
    ament_index_cpp::ament_index_cpp
    ${diagnostic_msgs_TARGETS}
    ${geometry_msgs_TARGETS}
    ${lifecycle_msgs_TARGETS}
    ${nav_msgs_TARGETS}
    ${rcl_interfaces_TARGETS}
    ${sensor_msgs_TARGETS}
    rcl::rcl
    rcl_action::rcl_action
    rclcpp::rclcpp
    rclcpp_action::rclcpp_action
    rcpputils::rcpputils
    rmw::rmw
    rosidl_runtime_cpp::rosidl_runtime_cpp
    rosidl_typesupport_cpp::rosidl_typesupport_cpp
    rosidl_typesupport_introspection_cpp::rosidl_typesupport_introspection_cpp
    tf2::tf2
    tf2_ros::tf2_ros
    ZLIB::ZLIB)
if(WIN32)
  # windows.h must not define min and max as macros.
  target_compile_definitions(mcp_ros2_core PUBLIC NOMINMAX)
endif()
if(MSVC)
  set(_mcp_ros2_warnings /W4)
else()
  set(_mcp_ros2_warnings -Wall -Wextra -Wpedantic)
endif()
target_compile_options(mcp_ros2_core PRIVATE ${_mcp_ros2_warnings})

add_executable(mcp_ros2 src/main.cpp)
target_link_libraries(mcp_ros2 PRIVATE mcp_ros2_core)
target_compile_options(mcp_ros2 PRIVATE ${_mcp_ros2_warnings})

install(TARGETS mcp_ros2 RUNTIME DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  add_subdirectory(test)
endif()

ament_package()
