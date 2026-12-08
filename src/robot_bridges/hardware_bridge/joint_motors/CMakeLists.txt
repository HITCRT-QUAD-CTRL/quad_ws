cmake_minimum_required(VERSION 3.8)
project(joint_motors)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_interfaces REQUIRED)
find_package(std_msgs REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

# comm_basic library
add_library(comm_basic SHARED comm_basic/udp_basic.cpp comm_basic/udp_comm.cpp)
target_include_directories(comm_basic PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/comm_basic>
)
install(TARGETS
  comm_basic
  LIBRARY DESTINATION lib
)

# joint_motors_node
add_executable(joint_motors_node src/joint_motors_node.cpp)
target_include_directories(joint_motors_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include/joint_motors
  ${CMAKE_CURRENT_SOURCE_DIR}/comm_basic
)
target_link_libraries(joint_motors_node comm_basic)
ament_target_dependencies(joint_motors_node rclcpp robot_interfaces std_msgs)

install(
  TARGETS joint_motors_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

ament_package()
