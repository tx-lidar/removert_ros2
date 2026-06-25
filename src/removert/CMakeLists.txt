cmake_minimum_required(VERSION 3.5)
project(removert)

set(CMAKE_BUILD_TYPE Release)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(OpenMP REQUIRED)
find_package(PCL REQUIRED QUIET)
find_package(OpenCV REQUIRED QUIET)

add_executable(removert_node
  src/removert_main.cpp
  src/utility.cpp
  src/RosParamServer.cpp
  src/Removerter.cpp
)

target_include_directories(removert_node PRIVATE
  include
  ${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)

target_compile_definitions(removert_node PRIVATE ${PCL_DEFINITIONS})
target_link_directories(removert_node PRIVATE ${PCL_LIBRARY_DIRS} ${OpenCV_LIBRARY_DIRS})
target_link_libraries(removert_node
  ${PCL_LIBRARIES}
  ${OpenCV_LIBRARIES}
  OpenMP::OpenMP_CXX
  stdc++fs
)

ament_target_dependencies(removert_node
  rclcpp
  sensor_msgs
  std_msgs
  cv_bridge
  image_transport
  pcl_conversions
)

install(TARGETS removert_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
