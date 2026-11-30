# Copyright 2026 Team Jubilant
# SPDX-License-Identifier: Apache 2.0
"""はんこのスキルをまとめて起動する（BT などから呼ぶとき）。

  find_field  … card_target_publisher（auto_find:=false）。呼ばれたら Claude で欄を探して TF を出す
  press_stamp … press_stamp_server。呼ばれたら target_frame の位置に押す

MoveIt（move_group）とロボット（実機なら crane_x7_examples の demo.launch.py、
シミュレーションなら crane_x7_gazebo）は別に起動しておく。

例:
  ros2 launch crane_x7_stamp stamp_skills.launch.py image_topic:=/webcam/image_raw \\
    camera_info_topic:=/webcam/camera_info mount_x:=0.03 stamp_below_grip:=0.05
  # カメラ無しで押す動きだけ試す（固定座標の target_0 を出す）
  ros2 launch crane_x7_stamp stamp_skills.launch.py use_camera:=false use_fixed_target:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from crane_x7_description.robot_description_loader import RobotDescriptionLoader
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    description_loader = RobotDescriptionLoader()
    moveit_config = MoveItConfigsBuilder('crane_x7').to_moveit_configs()
    moveit_config.robot_description = {'robot_description': description_loader.load()}

    # 押し込みの寸法（m）。press_the_stamp_tf.launch.py と同じ
    press_args = {
        'grip_offset': ('0.07', 'gripper_base_link から、はんこを掴む位置までの距離'),
        'stamp_below_grip': ('0.04', '掴む位置から印面までの高さ'),
        'paper_z': ('0.0', '紙の表面の高さ（base_link 基準）'),
        'press_depth': ('0.003', '紙の表面よりどれだけ下まで押し込むか'),
    }
    args = [
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('use_camera', default_value='true',
                              description='card_target_publisher（find_field）を起動するか'),
        DeclareLaunchArgument('use_fixed_target', default_value='false',
                              description='カメラ無しで試すとき、固定座標の target_0 を出すか'),
    ] + [DeclareLaunchArgument(n, default_value=v, description=t) for n, (v, t) in press_args.items()]
    press_params = {n: ParameterValue(LaunchConfiguration(n), value_type=float) for n in press_args}

    press_server = Node(
        package='crane_x7_stamp',
        executable='press_stamp_server',
        output='screen',
        parameters=[moveit_config.to_dict(), press_params],
    )
    fixed_target = Node(
        package='crane_x7_stamp',
        executable='fixed_position_publisher',
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_fixed_target')),
    )
    # カメラの引数（image_topic・mount_x など）は、そのまま card_target.launch.py に渡る
    card = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('crane_x7_stamp'), 'launch', 'card_target.launch.py')),
        launch_arguments={'auto_find': 'false'}.items(),
        condition=IfCondition(LaunchConfiguration('use_camera')),
    )
    return LaunchDescription(args + [
        SetParameter(name='use_sim_time', value=LaunchConfiguration('use_sim_time')),
        press_server,
        fixed_target,
        card,
    ])
