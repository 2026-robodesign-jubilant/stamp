# Copyright 2026 Team Jubilant
# SPDX-License-Identifier: Apache 2.0
"""読んで、読み上げて、押印欄に押す木（trees/read_and_stamp.xml）を、チームの BT（bt_executor）で動かす。

スキルのサーバは別に起動しておく:
  アーム   … aruco_follower の arm_skill_server（watch_pose・follow_marker）
  OCR      … ocr_skills の skill_server（read_card・speak_card・say_*）
  はんこ   … stamp_skills.launch.py（find_stamp_field・stamp_card、紙の TF と bt/card_visible・bt/card_toward_robot）

  ros2 launch crane_x7_stamp read_and_stamp_bt.launch.py
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('crane_x7_stamp')
    tree_file = DeclareLaunchArgument(
        'tree_file', default_value=os.path.join(share, 'trees', 'read_and_stamp.xml'),
        description='実行する木の XML')
    bt_executor = Node(
        package='manipulator_bt',
        executable='bt_executor',
        output='screen',
        parameters=[{
            'tree_file': LaunchConfiguration('tree_file'),
            # card_target_publisher が bt/card_visible（紙が見えているか）と bt/card_toward_robot（紙がロボット向きか）に
            # 流す値を、木の {card_visible}・{card_toward_robot} にする
            'bool_inputs': ['card_visible', 'card_toward_robot'],
        }],
    )
    return LaunchDescription([tree_file, bt_executor])
