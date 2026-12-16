cmake_minimum_required(VERSION 3.8)
project(joint_motors_im6014)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_interfaces REQUIRED)

# 串口 + IM6014 协议库
add_library(im6014_comm SHARED
  comm_basic/serial_port.cpp
  comm_basic/serial_communicator.cpp
  protocol/motor_protocol.cpp
)
target_include_directories(im6014_comm PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/comm_basic>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/protocol>
)
install(TARGETS
  im6014_comm
  LIBRARY DESTINATION lib
)

# joint_motors_im6014_node
add_executable(joint_motors_im6014_node
  src/joint_motors_im6014_node.cpp
)
target_include_directories(joint_motors_im6014_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(joint_motors_im6014_node im6014_comm)
ament_target_dependencies(joint_motors_im6014_node
  rclcpp robot_interfaces
)

install(
  TARGETS joint_motors_im6014_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
