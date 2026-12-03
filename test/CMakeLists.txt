find_package(ament_cmake_gtest REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(example_interfaces REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_msgs REQUIRED)
find_package(test_msgs REQUIRED)

# A program for the process tests and for the launch and run tools.
add_executable(mcp_ros2_test_program test_program.cpp)

ament_add_gtest(
  mcp_ros2_unit_tests
  access_test.cpp
  diagnosis_test.cpp
  image_test.cpp
  message_json_test.cpp
  options_test.cpp
  packages_test.cpp
  processes_test.cpp)
target_link_libraries(mcp_ros2_unit_tests mcp_ros2_core)
target_compile_definitions(
  mcp_ros2_unit_tests
  PRIVATE MCP_ROS2_TEST_PROGRAM="$<TARGET_FILE:mcp_ros2_test_program>")
add_dependencies(mcp_ros2_unit_tests mcp_ros2_test_program)

# Each test starts the server and waits for discovery, hence the timeout.
# Discovery is limited to this machine.
ament_add_gtest(mcp_ros2_server_tests server_test.cpp TIMEOUT 300 ENV
                ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
target_link_libraries(
  mcp_ros2_server_tests mcp_ros2_core ${diagnostic_msgs_TARGETS}
  ${example_interfaces_TARGETS} rclcpp_lifecycle::rclcpp_lifecycle
  ${std_msgs_TARGETS})
target_compile_definitions(
  mcp_ros2_server_tests
  PRIVATE MCP_ROS2_BINARY="$<TARGET_FILE:mcp_ros2>"
          MCP_ROS2_TEST_PROGRAM="$<TARGET_FILE:mcp_ros2_test_program>")
add_dependencies(mcp_ros2_server_tests mcp_ros2 mcp_ros2_test_program)
if(MSVC)
  # The server tests need more sections than an object file holds by default.
  target_compile_options(mcp_ros2_server_tests PRIVATE /bigobj)
endif()
