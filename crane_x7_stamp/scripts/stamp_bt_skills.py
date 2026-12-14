#!/usr/bin/env python3
# Copyright 2026 Team Jubilant
# SPDX-License-Identifier: Apache 2.0
"""はんこのスキルを、チームの BT（manipulator_BehaviorTreeController）から呼べるようにするノード。

BT のスキルは引数なしの RunSkill アクション 1 種類に決まっているので、このノードが間に入り、
はんこのアクション（find_field・press_stamp。引数あり）を、パラメータで決めた引数で呼ぶ。
find_field と press_stamp はそのまま残るので、単体で試すときは今までどおり直接呼べる。

提供するスキル（木からは <RunSkill action_name="..."/> で呼ぶ）:

  find_stamp_field … カードの押印欄を Claude で探し、TF（target_frame）を出させる。
                     欄が無い・カードが止まって見えないときは失敗。
                     アームは使わないので、木では resource="" を付ける
  stamp_card       … find_stamp_field で見つけた欄（target_frame）に はんこを押す。
                     アームを使うので resource は付けない（既定の arm）
  take_stamp       … はんこを置き場から取る（stamp_tool の take）。アームを使う
  return_stamp     … はんこを置き場へ戻し、待機姿勢に戻る（stamp_tool の return）。アームを使う
                     どちらも、サーバが use_stand:=false なら何もせず成功する（はんこは人が持たせたまま）

BT に取り消されたら、呼んでいるアクションも取り消す（押している途中なら、持ち上げてから止まる）。
"""

import time

import rclpy
from action_msgs.msg import GoalStatus
from manipulator_bt_py import SkillServer
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from stamp_skill_msgs.action import FindField, PressStamp, StampTool


class StampBtSkills(Node):

    def __init__(self):
        super().__init__('stamp_bt_skills')
        self.declare_parameter('field_type', 'stamp')      # 探す欄（stamp / signature）
        self.declare_parameter('find_timeout', 10.0)       # カードが止まって見えるまで待つ時間 [s]
        self.declare_parameter('target_frame', 'target_0')  # 押す場所の TF（find_field が出すもの）
        self.declare_parameter('press_depth', 0.0)         # 0 なら press_stamp のサーバの既定値
        self.declare_parameter('velocity_scale', 0.0)      # 0 なら press_stamp のサーバの既定値
        self.declare_parameter('server_timeout', 5.0)      # find_field・press_stamp のサーバを待つ時間 [s]

        group = ReentrantCallbackGroup()
        self.find_client = ActionClient(self, FindField, 'find_field', callback_group=group)
        self.press_client = ActionClient(self, PressStamp, 'press_stamp', callback_group=group)
        self.tool_client = ActionClient(self, StampTool, 'stamp_tool', callback_group=group)
        # 取り消しは run の中で見て、呼んでいるアクションへ伝える。stop でやることは無い
        self.skills = [
            SkillServer(self, 'find_stamp_field', self.find_stamp_field, lambda: None),
            SkillServer(self, 'stamp_card', self.stamp_card, lambda: None),
            SkillServer(self, 'take_stamp', lambda context: self.stamp_tool(context, 'take'), lambda: None),
            SkillServer(self, 'return_stamp', lambda context: self.stamp_tool(context, 'return'), lambda: None),
        ]

    def value(self, name):
        return self.get_parameter(name).value

    def find_stamp_field(self, context):
        goal = FindField.Goal(field_type=self.value('field_type'), timeout=float(self.value('find_timeout')))
        ok, result = self.call(context, self.find_client, goal, 'find_field')
        if result is not None and result.message:
            self.get_logger().info(f'find_field: {result.message}')
        return ok

    def stamp_card(self, context):
        goal = PressStamp.Goal(
            target_frame=self.value('target_frame'),
            press_depth=float(self.value('press_depth')),
            velocity_scale=float(self.value('velocity_scale')))
        ok, result = self.call(context, self.press_client, goal, 'press_stamp')
        if result is not None and result.message:
            self.get_logger().info(f'press_stamp: {result.message}')
        return ok

    def stamp_tool(self, context, command):
        ok, result = self.call(context, self.tool_client, StampTool.Goal(command=command), 'stamp_tool')
        if result is not None and result.message:
            self.get_logger().info(f'stamp_tool {command}: {result.message}')
        return ok

    def call(self, context, client, goal, name):
        """アクションを呼び、終わるまで待つ。(成功したか, 結果) を返す。BT に取り消されたら、こちらも取り消す。"""
        if not client.wait_for_server(timeout_sec=float(self.value('server_timeout'))):
            self.get_logger().error(f'{name} のサーバが見つからない（stamp_skills.launch.py を起動しているか）')
            return False, None
        sending = client.send_goal_async(
            goal, feedback_callback=lambda msg: context.feedback(str(getattr(msg.feedback, 'state', ''))))
        while not sending.done():
            time.sleep(0.02)
        handle = sending.result()
        if handle is None or not handle.accepted:
            self.get_logger().warn(f'{name} に断られた（別の呼び出しの実行中かもしれない）')
            return False, None
        waiting = handle.get_result_async()
        cancel_sent = False
        while not waiting.done():
            if context.canceled() and not cancel_sent:
                handle.cancel_goal_async()
                cancel_sent = True
            time.sleep(0.05)
        wrapped = waiting.result()
        return wrapped.status == GoalStatus.STATUS_SUCCEEDED, wrapped.result


def main():
    rclpy.init()
    node = StampBtSkills()
    # 実行中のスキルに取り消しを届け、呼んだアクションの返事も受け取るため、複数スレッドで回す
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
