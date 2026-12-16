cmake_minimum_required(VERSION 3.8)
project(joint_motors_m8010)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_interfaces REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

# Unitree GO-M8010-6 官方 SDK（头文件 + 预编译动态库）
set(UNITREE_SDK_INCLUDE_DIR
  ${CMAKE_CURRENT_SOURCE_DIR}/third_party/unitree_sdk/include)
set(UNITREE_SDK_LIB_DIR
  ${CMAKE_CURRENT_SOURCE_DIR}/third_party/unitree_sdk/lib)

if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
  set(UNITREE_SDK_LIB_NAME libUnitreeMotorSDK_Arm64.so)
else()
  set(UNITREE_SDK_LIB_NAME libUnitreeMotorSDK_Linux64.so)
endif()
set(UNITREE_SDK_LIB ${UNITREE_SDK_LIB_DIR}/${UNITREE_SDK_LIB_NAME})

# joint_motors_m8010_node
add_executable(joint_motors_m8010_node
  src/joint_motors_m8010_node.cpp
)
target_include_directories(joint_motors_m8010_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${UNITREE_SDK_INCLUDE_DIR}
)
target_link_libraries(joint_motors_m8010_node
  ${UNITREE_SDK_LIB}
)
ament_target_dependencies(joint_motors_m8010_node
  rclcpp
  robot_interfaces
)

# 可执行文件安装在 lib/joint_motors_m8010/，动态库安装在 lib/，
# 运行时通过 $ORIGIN/.. 找到 libUnitreeMotorSDK_*.so。
set_target_properties(joint_motors_m8010_node PROPERTIES
  BUILD_RPATH "${UNITREE_SDK_LIB_DIR}"
  INSTALL_RPATH "$ORIGIN/.."
)

install(
  TARGETS joint_motors_m8010_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  ${UNITREE_SDK_LIB}
  DESTINATION lib
)

ament_package()
