cmake_minimum_required(VERSION 3.8)
project(eye_to_hand)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS
    core
    imgproc
    calib3d
)
find_package(Eigen3 REQUIRED)

## INCLUDE(S)
include_directories(include)

# executables
add_executable(eye_to_hand src/eye_to_hand.cpp)

# dependencies
ament_target_dependencies(eye_to_hand
  rclcpp
  sensor_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_eigen
  cv_bridge
)

target_link_libraries(eye_to_hand
    ${OpenCV_LIBS}
)

install(
  DIRECTORY
    images
    config
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/image_publisher.py
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS eye_to_hand
  DESTINATION lib/${PROJECT_NAME})

ament_package()
