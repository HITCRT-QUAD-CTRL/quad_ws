cmake_minimum_required(VERSION 3.8)
project(imu)

if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_interfaces REQUIRED)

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

# HiPNUC decoder library
add_library(hipnuc_lib SHARED
  hipnuc_lib_package/src/hipnuc_dec.c
)
target_include_directories(hipnuc_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/hipnuc_lib_package/include>
  $<INSTALL_INTERFACE:include>
)
install(TARGETS
  hipnuc_lib
  LIBRARY DESTINATION lib
)

# IMU serial reader
add_executable(imu_node src/imu_node.cpp)
target_link_libraries(imu_node hipnuc_lib)
ament_target_dependencies(imu_node
  rclcpp
  robot_interfaces
)
set_target_properties(imu_node PROPERTIES
  BUILD_WITH_INSTALL_RPATH TRUE
  INSTALL_RPATH "${CMAKE_INSTALL_PREFIX}/lib"
)

# Debug listener
add_executable(imu_listener src/imu_listener.cpp)
ament_target_dependencies(imu_listener
  rclcpp
  robot_interfaces
)

install(TARGETS
  imu_node
  imu_listener
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_package()
