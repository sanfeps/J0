cmake_minimum_required(VERSION 3.8)
project(balancer_policy)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

# ONNX Runtime - adjust path as needed for your system
# On Raspberry Pi: sudo apt install libonnxruntime-dev
# Or download from https://github.com/microsoft/onnxruntime/releases
find_library(ONNXRUNTIME_LIB onnxruntime
  HINTS
    /usr/lib
    /usr/local/lib
    $ENV{ONNXRUNTIME_ROOT}/lib
)
find_path(ONNXRUNTIME_INCLUDE onnxruntime_cxx_api.h
  HINTS
    /usr/include/onnxruntime
    /usr/local/include/onnxruntime
    $ENV{ONNXRUNTIME_ROOT}/include
)

if(NOT ONNXRUNTIME_LIB OR NOT ONNXRUNTIME_INCLUDE)
  message(WARNING "ONNX Runtime not found. Building without ONNX support.")
  message(WARNING "Set ONNXRUNTIME_ROOT environment variable or install libonnxruntime-dev")
else()
  message(STATUS "Found ONNX Runtime: ${ONNXRUNTIME_LIB}")
  message(STATUS "ONNX Runtime include: ${ONNXRUNTIME_INCLUDE}")

  add_executable(policy_node src/policy_node.cpp)

  target_include_directories(policy_node PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    ${ONNXRUNTIME_INCLUDE}
  )

  target_link_libraries(policy_node ${ONNXRUNTIME_LIB})

  ament_target_dependencies(policy_node
    rclcpp
    sensor_msgs
    geometry_msgs
    std_msgs
    tf2
    tf2_ros
  )

  install(TARGETS policy_node
    DESTINATION lib/${PROJECT_NAME}
  )
endif()

install(DIRECTORY config launch models
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
