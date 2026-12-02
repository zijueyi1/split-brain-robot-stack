cmake_minimum_required(VERSION 3.10)
project(robot_ai)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)

find_library(RKNN_LIB rknnrt /usr/lib REQUIRED)
message(STATUS "RKNN: ${RKNN_LIB}")

add_library(rknn_engine STATIC src/engine/rknn_engine.cpp)
target_include_directories(rknn_engine PUBLIC include ${OpenCV_INCLUDE_DIRS})

add_library(yolo_postprocess STATIC
  src/postproc/yolo_postprocess.cpp
  src/postproc/decode.cpp
  src/postproc/nms.cpp
)
target_include_directories(yolo_postprocess PUBLIC include)

add_executable(object_detector_node src/nodes/object_detector_node.cpp)
target_link_libraries(object_detector_node rknn_engine yolo_postprocess ${RKNN_LIB}
  ${OpenCV_LIBRARIES})
target_include_directories(object_detector_node PRIVATE include ${OpenCV_INCLUDE_DIRS})
ament_target_dependencies(object_detector_node rclcpp sensor_msgs vision_msgs cv_bridge)

add_executable(obstacle_publisher src/nodes/keepout_publisher.cpp)
target_include_directories(obstacle_publisher PRIVATE include)
ament_target_dependencies(obstacle_publisher rclcpp sensor_msgs vision_msgs)

# The RKNN blob is not carried in this repository (binary, and it belongs to the
# model vendor's toolchain output); install it only when it is present locally.
if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/model)
  install(DIRECTORY model DESTINATION share/${PROJECT_NAME})
endif()
install(TARGETS object_detector_node obstacle_publisher DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
