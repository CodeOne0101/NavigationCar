cmake_minimum_required(VERSION 3.16)
project(dalio)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters)
find_package(OpenMP REQUIRED)
find_package(glog REQUIRED)
set(dependencies rclcpp sensor_msgs nav_msgs geometry_msgs diagnostic_msgs tf2_ros nav_interfaces sensors)
foreach(dependency IN LISTS dependencies)
  find_package(${dependency} REQUIRED)
endforeach()

add_library(dalio_core STATIC
  core/src/laser_mapping_core.cpp core/src/imu_processing.cpp
  core/multi_map/src/multi_map.cpp core/multi_map/src/octree.cpp)
target_compile_features(dalio_core PUBLIC cxx_std_17)
target_compile_definitions(dalio_core PUBLIC ROOT_DIR="" PRIVATE MP_EN)
target_include_directories(dalio_core PUBLIC src core/include core/multi_map/include ${PCL_INCLUDE_DIRS})
target_link_libraries(dalio_core PUBLIC Eigen3::Eigen OpenMP::OpenMP_CXX glog::glog ${PCL_LIBRARIES})

add_executable(odometry src/odometry_node.cpp src/preprocess.cpp src/dalio.cpp)
target_link_libraries(odometry dalio_core)
ament_target_dependencies(odometry ${dependencies})
install(TARGETS odometry DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME} PATTERN "__pycache__" EXCLUDE)
install(FILES core/LICENSE core/SOURCE.md DESTINATION share/${PROJECT_NAME})
ament_index_register_resource(nav_odometry)
ament_package()
