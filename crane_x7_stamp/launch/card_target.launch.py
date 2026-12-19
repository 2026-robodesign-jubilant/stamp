# Copyright 2026 Team Jubilant
# SPDX-License-Identifier: Apache 2.0
# ArUco カードから押印欄を求めて target_0 を出すノードと、手先に付けたカメラの取り付け位置（static TF）を起動する。
#
# カメラの取り付け位置（mount_*）は、手先（crane_x7_gripper_base_link）からカメラの光学座標系
# （camera_frame。z が前、x が右、y が下）までのずれ。マウントが決まったら測って渡す。
# 例: ros2 launch crane_x7_stamp card_target.launch.py mount_x:=0.03 mount_z:=0.05 stamp_point_mm:="[180.0, 110.0]"

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter
from launch.conditions import IfCondition
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    args = [
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('image_topic', default_value='/camera/camera/color/image_raw'),
        DeclareLaunchArgument('camera_info_topic', default_value='/camera/camera/color/camera_info'),
        DeclareLaunchArgument('camera_frame', default_value='camera_color_optical_frame',
                              description='カメラの画像の header.frame_id'),
        DeclareLaunchArgument('camera_frame_override', default_value='',
                              description='紙の TF の親にする座標系。空なら画像の header.frame_id。'
                                          'カメラの向きがモデルと違うとき、mount_* で直した座標系（camera_frame）の名前を入れる'),
        DeclareLaunchArgument('mount_parent', default_value='crane_x7_gripper_base_link',
                              description='カメラを取り付けたリンク'),
        DeclareLaunchArgument('publish_mount', default_value='true',
                              description='取り付け位置の static TF を出すか（別で出すなら false）'),
        DeclareLaunchArgument('stamp_point_mm', default_value='[0.0, 0.0]',
                              description='押印欄の位置（台紙の向き、紙の左上から mm）。[0.0, 0.0] なら Claude で探す'),
        DeclareLaunchArgument('auto_find', default_value='true',
                              description='true: カードが止まったら自動で押印欄を探す。false: アクション find_field で呼ばれたときだけ探す'),
        DeclareLaunchArgument('hold_target', default_value='false',
                              description='true: find_field で見つけた欄を base_link から見た位置で覚え、紙が見えなくなっても TF を出し続ける'),
        DeclareLaunchArgument('toward_robot_tol_deg', default_value='60.0',
                              description='紙がロボット向き（bt/card_toward_robot）とみなす角度の幅 [deg]'),
        DeclareLaunchArgument('center_frame', default_value='card_center',
                              description='紙の中心の TF の名前。空なら card_center も card_view も出さない'
                                          '（ほかのノードが同じ名前の TF を出すときに変える）'),
        DeclareLaunchArgument('view_frame', default_value='card_view',
                              description='アームを正対させる点の TF の名前。空なら出さない'),
        DeclareLaunchArgument('print_scale', default_value='1.0',
                              description='カードの印刷の倍率（実際の大きさ ÷ PDF の大きさ。95% に縮んだら 0.95）'),
    ]
    mount = {}
    for name in ['x', 'y', 'z', 'roll', 'pitch', 'yaw']:
        args.append(DeclareLaunchArgument(f'mount_{name}', default_value='0.0'))
        mount[name] = LaunchConfiguration(f'mount_{name}')

    mount_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='camera_mount_tf',
        arguments=['--x', mount['x'], '--y', mount['y'], '--z', mount['z'],
                   '--roll', mount['roll'], '--pitch', mount['pitch'], '--yaw', mount['yaw'],
                   '--frame-id', LaunchConfiguration('mount_parent'),
                   '--child-frame-id', LaunchConfiguration('camera_frame')],
        condition=IfCondition(
            LaunchConfiguration('publish_mount')),
    )
    card_node = Node(
        package='crane_x7_stamp',
        executable='card_target_publisher.py',
        output='screen',
        parameters=[{
            'image_topic': LaunchConfiguration('image_topic'),
            'camera_info_topic': LaunchConfiguration('camera_info_topic'),
            'stamp_point_mm': ParameterValue(LaunchConfiguration('stamp_point_mm'), value_type=None),
            'print_scale': ParameterValue(LaunchConfiguration('print_scale'), value_type=float),
            'auto_find': ParameterValue(LaunchConfiguration('auto_find'), value_type=bool),
            'hold_target': ParameterValue(LaunchConfiguration('hold_target'), value_type=bool),
            'toward_robot_tol_deg': ParameterValue(LaunchConfiguration('toward_robot_tol_deg'), value_type=float),
            'center_frame': ParameterValue(LaunchConfiguration('center_frame'), value_type=str),
            'view_frame': ParameterValue(LaunchConfiguration('view_frame'), value_type=str),
            'camera_frame_override': ParameterValue(LaunchConfiguration('camera_frame_override'), value_type=str),
        }],
    )
    return LaunchDescription(args + [
        SetParameter(name='use_sim_time', value=LaunchConfiguration('use_sim_time')),
        mount_tf,
        card_node,
    ])
