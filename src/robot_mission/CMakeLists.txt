cmake_minimum_required(VERSION 3.8)
project(robot_mission)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)
find_package(nlohmann_json REQUIRED)

add_executable(warehouse_bt_node src/mission_bt_node.cpp)
target_include_directories(warehouse_bt_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_features(warehouse_bt_node PUBLIC cxx_std_17)
ament_target_dependencies(warehouse_bt_node
  ament_index_cpp
  rclcpp
  rclcpp_action
  std_msgs
  std_srvs
  geometry_msgs
  nav2_msgs
  tf2_ros
  behaviortree_cpp_v3
)
target_link_libraries(warehouse_bt_node nlohmann_json::nlohmann_json)

install(TARGETS warehouse_bt_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY behavior_trees include
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_task_planner test/test_task_planner.cpp)
  target_include_directories(test_task_planner PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  )
  target_compile_features(test_task_planner PUBLIC cxx_std_17)
endif()

ament_package()
