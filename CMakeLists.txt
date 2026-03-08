cmake_minimum_required(VERSION 3.8)
project(cone_slam)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O3)
endif()

set(CMAKE_CXX_STANDARD 17)

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# Find g2o
find_package(g2o REQUIRED)
find_package(SuiteSparse REQUIRED)

# Custom messages
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ConeArray.msg"
  "msg/ConeMapStamped.msg"
  DEPENDENCIES geometry_msgs std_msgs
)

# Include dirs
include_directories(
  include
  ${EIGEN3_INCLUDE_DIRS}
  ${g2o_INCLUDE_DIRS}
  ${SUITESPARSE_INCLUDE_DIRS}
)

# g2o libraries
set(G2O_LIBS
  g2o_core
  g2o_solver_cholmod
  g2o_solver_csparse
  g2o_solver_dense
  g2o_stuff
  g2o_types_slam2d
  g2o_types_slam3d
)

# Main SLAM node
add_executable(cone_slam_node
  src/cone_slam_node.cpp
  src/graph_slam.cpp
  src/sliding_window.cpp
  src/cone_manager.cpp
  src/data_association.cpp
)

ament_target_dependencies(cone_slam_node
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
  sensor_msgs
  visualization_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

target_link_libraries(cone_slam_node
  ${G2O_LIBS}
  ${SUITESPARSE_LIBRARIES}
  Eigen3::Eigen
)

rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(cone_slam_node "${cpp_typesupport_target}")

# Install
install(TARGETS cone_slam_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config/ DESTINATION share/${PROJECT_NAME}/config)
install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch)
install(DIRECTORY msg/ DESTINATION share/${PROJECT_NAME}/msg)

ament_package()
