# Copyright 2026 Team Jubilant
# SPDX-License-Identifier: Apache 2.0
"""はんこのスキルをまとめて起動する（BT などから呼ぶとき）。

  find_field  … card_target_publisher（auto_find:=false）。呼ばれたら Claude で欄を探して TF を出す
  press_stamp … 呼ばれたら target_frame の位置に押す。押し方は press_style で選ぶ
                  contact（既定）: press_stamp_contact_server.py。手を真下に向け、紙に当たるまで下ろして止める
                  fixed          : press_stamp_server。指を水平にして、決めた深さまで下ろす（旧版）

  stamp_tool  … contact のときだけ。はんこを置き場から取る・戻す（use_stand:=true のとき。既定は何もしない）

チームの BT（manipulator_BehaviorTreeController の bt_executor）から呼べるように、stamp_bt_skills.py も起動する
（スキル find_stamp_field・stamp_card・take_stamp・return_stamp。BT を使わないなら bt_skills:=false）。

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
from launch.substitutions import LaunchConfiguration, PythonExpression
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
    # contact（当たるまで下ろす版）の寸法と押し方。paper_z は上と共通
    contact_args = {
        'tip_length': ('0.098', 'gripper_base_link から印面までの距離（はんこを指と同じ向きに持つ）'),
        'tip_x': ('0.0', '印面の中心の横ずれ（gripper_base_link の x）'),
        'tip_y': ('0.0', '印面の中心の横ずれ（gripper_base_link の y）'),
        'hover_height': ('0.05', '下ろし始める前に印面を止める、紙からの高さ'),
        'overpush': ('0.008', '当たってから指令をさらに下げる距離（押す強さ）'),
        'press_speed': ('0.02', '下ろす速さ [m/s]'),
        'grip_effort': ('1.2', '押す前に握り直す力 [N·m]'),
        'tilt_comp_deg': ('0.0', '手が垂れて根元側へ傾く分の補正 [deg]。指令の「真下」を、根元から遠ざかる向きへこれだけ倒す'),
        'fake_contact_sec': ('0.0', '試験用：この秒数で当たったことにする（モックの腕で試すとき）'),
        'stand_tip_z': ('0.0', 'contact のとき、置き場に立てたはんこの印面の高さ（base_link 基準。机に直に立てるなら 0）'),
    }
    args += [DeclareLaunchArgument(n, default_value=v, description=t) for n, (v, t) in contact_args.items()]
    args += [
        DeclareLaunchArgument('press_style', default_value='contact', description='押し方（contact / fixed）'),
        DeclareLaunchArgument('use_gripper', default_value='true',
                              description='contact のとき、押す前に握り直すか（モックの腕では false）'),
        DeclareLaunchArgument('use_stand', default_value='false',
                              description='contact のとき、はんこを置き場から取って戻すか（false なら人が持たせたまま）'),
        DeclareLaunchArgument('stand_pose', default_value='[60.0, -4.0, 0.0, -109.0, 0.0, -66.0, 90.0]',
                              description='はんこ置き場の真上の姿勢（関節角 7 つ [deg]、指が真下）。置き場はこの手の真下に置く'),
        DeclareLaunchArgument('init_pose', default_value='[0.0, 85.0, 0.0, -154.0, 0.0, -50.0, 90.0]',
                              description='contact のとき、押し終わったとき・はんこを戻したときに戻る待機姿勢（関節角 7 つ [deg]）'),
        DeclareLaunchArgument('correct_xy', default_value='true',
                              description='contact のとき、重さによる位置のずれを TF で確かめて直すか'),
        DeclareLaunchArgument('hold_target', default_value='true',
                              description='見つけた欄を base_link から見た位置で覚えるか（見つけたあと紙を動かさない前提。'
                                          '腕が動いて紙が見えなくなっても押せる）'),
        DeclareLaunchArgument('bt_skills', default_value='true',
                              description='チームの BT から呼ぶスキル（find_stamp_field・stamp_card）を起動するか'),
    ]
    contact_params = {n: ParameterValue(LaunchConfiguration(n), value_type=float)
                      for n in list(contact_args) + ['paper_z']}
    contact_params.update({n: ParameterValue(LaunchConfiguration(n), value_type=bool)
                           for n in ('use_gripper', 'correct_xy', 'use_stand')})
    contact_params['stand_pose'] = ParameterValue(LaunchConfiguration('stand_pose'), value_type=None)
    contact_params['init_pose'] = ParameterValue(LaunchConfiguration('init_pose'), value_type=None)

    def style_is(name):
        return IfCondition(PythonExpression(["'", LaunchConfiguration('press_style'), "' == '", name, "'"]))

    press_server = Node(
        package='crane_x7_stamp',
        executable='press_stamp_server',
        output='screen',
        parameters=[moveit_config.to_dict(), press_params],
        condition=style_is('fixed'),
    )
    contact_server = Node(
        package='crane_x7_stamp',
        executable='press_stamp_contact_server.py',
        output='screen',
        parameters=[contact_params],
        condition=style_is('contact'),
    )
    bt_skills = Node(
        package='crane_x7_stamp',
        executable='stamp_bt_skills.py',
        output='screen',
        condition=IfCondition(LaunchConfiguration('bt_skills')),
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
        launch_arguments={'auto_find': 'false', 'hold_target': LaunchConfiguration('hold_target')}.items(),
        condition=IfCondition(LaunchConfiguration('use_camera')),
    )
    return LaunchDescription(args + [
        SetParameter(name='use_sim_time', value=LaunchConfiguration('use_sim_time')),
        press_server,
        contact_server,
        bt_skills,
        fixed_target,
        card,
    ])
