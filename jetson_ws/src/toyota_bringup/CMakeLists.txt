cmake_minimum_required(VERSION 3.8)
project(toyota_bringup)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters)
find_package(Eigen3 REQUIRED)

include_directories(SYSTEM ${PCL_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIR})
add_definitions(${PCL_DEFINITIONS})

add_executable(obstacle_detection src/obstacle_detection.cpp)
target_link_libraries(obstacle_detection ${PCL_LIBRARIES})
ament_target_dependencies(
  obstacle_detection
  rclcpp
  rcl_interfaces
  sensor_msgs
  std_msgs
  std_srvs
  pcl_conversions
  pcl_ros
  tf2
  tf2_ros
  tf2_sensor_msgs
)

add_executable(dual_imu_ekf src/dual_imu_ekf.cpp)
ament_target_dependencies(
  dual_imu_ekf
  rclcpp
  geometry_msgs
  sensor_msgs
  tf2
  tf2_ros
)

add_executable(pointcloud_merger src/pointcloud_merger.cpp)
target_link_libraries(pointcloud_merger ${PCL_LIBRARIES})
ament_target_dependencies(
  pointcloud_merger
  rclcpp
  geometry_msgs
  sensor_msgs
  pcl_conversions
  tf2
  tf2_ros
)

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

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

install(DIRECTORY rviz/
  DESTINATION share/${PROJECT_NAME}/rviz
)

install(TARGETS obstacle_detection dual_imu_ekf pointcloud_merger
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
