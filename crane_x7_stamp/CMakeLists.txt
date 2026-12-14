# このファイルはKeitaro NakamuraとRyotaro Karikomiによって作成され, その後Akira Matsumotoによって変更されました.
# 変更内容：fixed_position_publisherとopen_close_handの追加
# 2026 年に Team Jubilant が変更: ROS 2 Jazzy 向けの修正（C++17・angles/tf2_ros の追加・realsense 依存の削除）、card_target_publisher.py と press_stamp_server の追加
cmake_minimum_required(VERSION 3.5)
project(crane_x7_stamp)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(image_geometry REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core)
find_package(rclcpp REQUIRED)
find_package(angles REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(stamp_skill_msgs REQUIRED)

add_executable(fixed_position_publisher
  src/fixed_position_publisher.cpp
)
ament_target_dependencies(fixed_position_publisher
    rclcpp
    geometry_msgs
    tf2_ros
)
add_executable(press_the_stamp
  src/press_the_stamp.cpp
)
ament_target_dependencies(press_the_stamp
    cv_bridge
    geometry_msgs
    image_geometry
    moveit_ros_planning_interface
    OpenCV
    rclcpp
    tf2_geometry_msgs
)

add_executable(open_close_hand
  src/open_close_hand.cpp
)
ament_target_dependencies(open_close_hand
    cv_bridge
    geometry_msgs
    image_geometry
    moveit_ros_planning_interface
    OpenCV
    rclcpp
    tf2_geometry_msgs
)

add_executable(press_the_stamp_tf
  src/press_the_stamp_tf.cpp
)
ament_target_dependencies(press_the_stamp_tf
    cv_bridge
    geometry_msgs
    image_geometry
    moveit_ros_planning_interface
    OpenCV
    rclcpp
    tf2_geometry_msgs
)

# 2026 Jubilant: 押す動作をアクション press_stamp にしたノード（BT などから呼ぶ）
add_executable(press_stamp_server
  src/press_stamp_server.cpp
)
ament_target_dependencies(press_stamp_server
    angles
    geometry_msgs
    moveit_ros_planning_interface
    rclcpp
    rclcpp_action
    stamp_skill_msgs
    tf2_geometry_msgs
    tf2_ros
)
install(TARGETS
  press_stamp_server
  DESTINATION lib/${PROJECT_NAME}/
)

# src下のソースコードはTARGETSで
# launch下のlaunchファイルはDIRECTORYで
install(TARGETS
  fixed_position_publisher
  DESTINATION lib/${PROJECT_NAME}/
)
install(TARGETS
  press_the_stamp
  DESTINATION lib/${PROJECT_NAME}/
) 

install(TARGETS
  open_close_hand
  DESTINATION lib/${PROJECT_NAME}/
)

install(TARGETS
  press_the_stamp_tf
  DESTINATION lib/${PROJECT_NAME}/
)
# 2026 Jubilant: ArUco カードから押印欄を求めて target_0 を出す Python ノード
install(PROGRAMS
  scripts/card_target_publisher.py
  scripts/press_stamp_contact_server.py
  scripts/stamp_bt_skills.py
  DESTINATION lib/${PROJECT_NAME}/
)

install(DIRECTORY
  launch
  trees
  DESTINATION share/${PROJECT_NAME}/
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
