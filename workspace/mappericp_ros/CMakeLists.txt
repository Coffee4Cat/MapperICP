cmake_minimum_required(VERSION 3.20)
project(mappericp_ros)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(mappericp_core REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_msgs REQUIRED)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch config rviz
  DESTINATION share/${PROJECT_NAME}
)


add_library(mapper_node_component SHARED src/MapperNode.cpp)
target_compile_features(mapper_node_component PUBLIC cxx_std_20)
target_include_directories(mapper_node_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(mapper_node_component PUBLIC
  rclcpp::rclcpp
  rclcpp_components::component
  mappericp_core::mappericp_core
  ${sensor_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${visualization_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${std_msgs_TARGETS}
  tf2::tf2
  tf2_ros::tf2_ros
  tf2_geometry_msgs::tf2_geometry_msgs
  tf2_eigen::tf2_eigen
  ${tf2_msgs_TARGETS}
)
rclcpp_components_register_node(mapper_node_component
  PLUGIN "MapperICP::MapperNode"
  EXECUTABLE mapper_node
  EXECUTOR MultiThreadedExecutor
)

ament_export_targets(export_mapper_node_component HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp rclcpp_components mappericp_core sensor_msgs nav_msgs visualization_msgs geometry_msgs std_msgs tf2 tf2_ros tf2_eigen tf2_msgs)
install(TARGETS mapper_node_component
        EXPORT export_mapper_node_component
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin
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

ament_package()
