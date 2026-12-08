cmake_minimum_required(VERSION 3.8)
project(inference_rknn)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)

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

install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES models/policy.rknn DESTINATION share/${PROJECT_NAME}/models)

# RKNN SDK (rknn_api.h + librknnrt.so) is only available on the target board.
# Build the executable when the SDK is found; otherwise keep the package
# installable on the x86 development machine.
set(RKNN_SDK_ROOT "" CACHE PATH "Rockchip RKNN SDK root directory")
find_path(RKNN_INCLUDE_DIR rknn_api.h
  HINTS ${RKNN_SDK_ROOT}/include $ENV{RKNN_SDK_ROOT}/include)
find_library(RKNNRT_LIBRARY NAMES rknnrt
  HINTS ${RKNN_SDK_ROOT}/lib $ENV{RKNN_SDK_ROOT}/lib)

if(RKNN_INCLUDE_DIR AND RKNNRT_LIBRARY)
  add_executable(inference_rknn_node src/inference_rknn_node.cpp)
  target_include_directories(inference_rknn_node PRIVATE ${RKNN_INCLUDE_DIR})
  target_link_libraries(inference_rknn_node ${RKNNRT_LIBRARY})
  ament_target_dependencies(inference_rknn_node
    rclcpp
    std_msgs
    ament_index_cpp
  )
  set_target_properties(inference_rknn_node PROPERTIES
    INSTALL_RPATH_USE_LINK_PATH TRUE)
  install(TARGETS inference_rknn_node
    DESTINATION lib/${PROJECT_NAME}
  )
else()
  message(WARNING
    "rknn_api.h / librknnrt.so not found; skipping inference_rknn_node. "
    "Install the RKNN SDK on the target board to build the node.")
endif()

ament_package()
