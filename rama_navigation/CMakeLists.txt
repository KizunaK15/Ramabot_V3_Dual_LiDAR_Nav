cmake_minimum_required(VERSION 3.8)
project(rama_navigation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O2)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters registration)

include_directories(${PCL_INCLUDE_DIRS})

add_executable(pcl_3d_localizer src/pcl_3d_localizer.cpp)
ament_target_dependencies(pcl_3d_localizer
  rclcpp
  geometry_msgs
  sensor_msgs
  tf2
  tf2_ros
  pcl_conversions
)
target_link_libraries(pcl_3d_localizer ${PCL_LIBRARIES})

install(TARGETS pcl_3d_localizer
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY config launch maps meshes urdf worlds
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/mapping_odom_bridge.py
    scripts/scan_body_filter.py
    scripts/mcu_odometry_node.py
    scripts/room_nav_dashboard.py
  scripts/benchmark_extension.py
    scripts/run_experiment_logger.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
