# Copyright 2026 Team Jubilant
# SPDX-License-Identifier: Apache 2.0
"""読んで、読み上げて、押印欄に押す木（trees/stamp_demo.xml）を bt_executor で動かす。

スキルのサーバ（OCR の skill_server、はんこの stamp_skills.launch.py、正対・姿勢のサーバ）は別に起動しておく。
  ros2 launch stamp_bt_nodes stamp_demo.launch.py
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('stamp_bt_nodes')
    tree_file = DeclareLaunchArgument(
        'tree_file', default_value=os.path.join(share, 'trees', 'stamp_demo.xml'),
        description='実行する木の XML')
    params_file = DeclareLaunchArgument(
        'params_file', default_value=os.path.join(share, 'config', 'bt_executor_stamp.yaml'),
        description='bt_executor のパラメータ（plugin_libs に stamp_bt_nodes を含む）')
    bt_executor = Node(
        package='manipulator_bt',
        executable='bt_executor',
        output='screen',
        parameters=[LaunchConfiguration('params_file'), {'tree_file': LaunchConfiguration('tree_file')}],
    )
    return LaunchDescription([tree_file, params_file, bt_executor])
