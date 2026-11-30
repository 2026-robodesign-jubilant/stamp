cmake_minimum_required(VERSION 3.8)
project(stamp_bt_nodes)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(manipulator_bt REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(stamp_skill_msgs REQUIRED)

# BT ノードのプラグイン。bt_executor の plugin_libs に stamp_bt_nodes と書くと読み込まれる
add_library(stamp_bt_nodes SHARED src/stamp_action_nodes.cpp)
target_include_directories(stamp_bt_nodes PRIVATE ${manipulator_bt_INCLUDE_DIRS})
target_link_libraries(stamp_bt_nodes PUBLIC
  behaviortree_cpp::behaviortree_cpp
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  ${stamp_skill_msgs_TARGETS})
target_compile_features(stamp_bt_nodes PUBLIC cxx_std_17)
# BT_REGISTER_NODES をプラグイン用の関数として出力させる
target_compile_definitions(stamp_bt_nodes PRIVATE BT_PLUGIN_EXPORT)

install(TARGETS stamp_bt_nodes
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY trees config launch DESTINATION share/${PROJECT_NAME})

ament_package()
