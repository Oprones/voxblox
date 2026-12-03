cmake_minimum_required(VERSION 3.5)
project(voxblox_ros)

message(STATUS "Building with ROS2")

find_package(ament_cmake REQUIRED)
find_package(voxblox REQUIRED)
find_package(voxblox_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(image_transport REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(minkindr_conversions REQUIRED)

add_definitions(-std=c++17 -Wall -Wextra)

add_library(${PROJECT_NAME} SHARED
  src/tsdf_server.cc
  src/transformer.cc
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(${PROJECT_NAME}
  voxblox::voxblox
  minkindr_conversions::minkindr_conversions
  gflags
)

ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  voxblox_msgs
  tf2_ros
  tf2_eigen
  pcl_ros
  std_msgs
  geometry_msgs
  sensor_msgs
  visualization_msgs
  pcl_conversions
  image_transport
  std_srvs
  minkindr_conversions
)

add_executable(tsdf_server
  src/tsdf_server_node.cc
)

target_link_libraries(tsdf_server
  ${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS tsdf_server
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(
  voxblox
  voxblox_msgs
  rclcpp
  tf2_ros
  tf2_eigen
  pcl_ros
  pcl_conversions
  image_transport
  std_msgs
  sensor_msgs
  geometry_msgs
  visualization_msgs
  std_srvs
  minkindr_conversions
)

ament_package()
