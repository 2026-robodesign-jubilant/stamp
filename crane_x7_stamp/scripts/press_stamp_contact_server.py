#!/usr/bin/env python3
# Copyright 2026 Team Jubilant
# SPDX-License-Identifier: Apache-2.0
"""press_stamp アクション（当たるまで下ろす版）。

はんこを「ペン持ち」（指と同じ向き）で握らせ、手を真下に向けて target_frame の真上へ行き、
紙に当たるまでまっすぐ下ろして止め、少し押し込んでから持ち上げて待機姿勢に戻る。

  - 当たりの判定は関節の力（joint_states の effort）。下ろしている間の直前の値と比べて、
    肩（上下）が落ちるか、手首（上下）が上がったら当たり。
  - CRANE-X7 は位置制御が P だけなので、重さで手先が 1〜2 cm 下・手前にずれる。真上で止めたあと
    TF（実際の関節角）で印面の位置を確かめ、ずれた分だけ指令を直してから下ろす。
  - 押す直前に握り直し（力が grip_effort を超えるまで 1° ずつ閉じる）、終わったら少し緩める。

はんこ置き場を使うとき（use_stand:=true）は、アクション stamp_tool で はんこを取る（take）・戻す（return）。
置き場は「stand_pose の姿勢にしたときの手の真下」の机の上。はんこは印面を下にして立てておく（2026-12-14 時点で実機は未確認）。
return は机に当たるまで下ろしてから放す。take は手首の実際の高さを見ながら握る高さまで下ろす。
use_stand:=false（既定）のときは、stamp_tool は何もせずに成功する（はんこは人が持たせたまま）。

MoveIt（move_group）とロボットは別に起動しておく。move_group とはアクションとサービスで話すので、
このノードに MoveIt の設定を渡す必要はない。
"""
import math
import threading
import time
import traceback
from collections import deque

import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time

from control_msgs.action import FollowJointTrajectory, ParallelGripperCommand
from geometry_msgs.msg import Pose, Quaternion
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint
from moveit_msgs.srv import GetCartesianPath
from sensor_msgs.msg import JointState
from stamp_skill_msgs.action import PressStamp, StampTool
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint

P = 'crane_x7_'
ARM = [P + 'shoulder_fixed_part_pan_joint', P + 'shoulder_revolute_part_tilt_joint',
       P + 'upper_arm_revolute_part_twist_joint', P + 'upper_arm_revolute_part_rotate_joint',
       P + 'lower_arm_fixed_part_joint', P + 'lower_arm_revolute_part_joint', P + 'wrist_joint']
HAND = P + 'gripper_finger_a_joint'
LINK = P + 'gripper_base_link'
SHOULDER, ELBOW, WRISTP = ARM[1], ARM[3], ARM[5]
# RPY (180, 0, 90)：指が真下
DOWN_Q = Quaternion(x=0.7071068, y=0.7071068, z=0.0, w=0.0)
# 7 軸は同じ手先の姿勢に解が何通りもあるので、行き先は関節角で決めておく [deg]
DOWN_POSE = [0, -4, 0, -109, 0, -66, 90]    # 指が真下。押す前の姿勢
INIT_POSE = [0, 85, 0, -154, 0, -50, 90]    # 待機姿勢
WINDOW = 0.6       # 高さの変化を見る幅 [s]
IGNORE_END = 1.5   # 経路の終わりのこの秒数は「高さが止まった」を当たりとみなさない（減速で止まるため）


class Abort(Exception):
    pass


class Canceled(Exception):
    pass


def duration(traj):
    t = traj.joint_trajectory.points[-1].time_from_start
    return t.sec + t.nanosec * 1e-9


def stretch(traj, need):
    """軌道が need 秒より短ければ、時間を引き延ばして遅くする（速さの指定が効かないことがあるため）。"""
    dur = duration(traj)
    if dur >= need:
        return
    k = need / max(dur, 1e-3)
    for pt in traj.joint_trajectory.points:
        t = (pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9) * k
        pt.time_from_start.sec = int(t)
        pt.time_from_start.nanosec = int((t - int(t)) * 1e9)
        pt.velocities = [v / k for v in pt.velocities]
        pt.accelerations = [a / (k * k) for a in pt.accelerations]


def qmul(a, b):
    """クォータニオンの積（b を先に、a を後にかける回転）。"""
    return Quaternion(
        x=a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        y=a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        z=a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
        w=a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z)


def qaxis(axis, angle):
    """axis（単位ベクトル）まわりに angle [rad] 回すクォータニオン。"""
    s = math.sin(angle / 2.0)
    return Quaternion(x=axis[0] * s, y=axis[1] * s, z=axis[2] * s, w=math.cos(angle / 2.0))


def rotate(q, v):
    """クォータニオン q でベクトル v を回す。"""
    x, y, z, w = q.x, q.y, q.z, q.w
    vx, vy, vz = v
    return (
        (1 - 2 * (y * y + z * z)) * vx + 2 * (x * y - z * w) * vy + 2 * (x * z + y * w) * vz,
        2 * (x * y + z * w) * vx + (1 - 2 * (x * x + z * z)) * vy + 2 * (y * z - x * w) * vz,
        2 * (x * z - y * w) * vx + 2 * (y * z + x * w) * vy + (1 - 2 * (x * x + y * y)) * vz,
    )


class PressStampContactServer(Node):
    def __init__(self):
        super().__init__('press_stamp_server')
        d = self.declare_parameter
        self.base_frame = d('base_frame', 'base_link').value
        # はんこの寸法（gripper_base_link の座標。z が指の向き）[m]
        self.tip_length = d('tip_length', 0.098).value   # gripper_base_link から印面まで
        self.tip_x = d('tip_x', 0.0).value               # 印面の中心の横ずれ（実際に押して合わせる）
        self.tip_y = d('tip_y', 0.0).value
        # 高さ [m]
        self.paper_z = d('paper_z', 0.0).value             # 紙の表面のおおよその高さ（base_frame）
        self.hover_height = d('hover_height', 0.05).value  # 下ろし始める前に印面を止める、紙からの高さ
        self.search_below = d('search_below', 0.012).value  # 紙の高さよりここまで下げても当たらなければやめる
        self.gripper_z_min = d('gripper_z_min', 0.087).value  # 手首をこれより下げない（指先が机に届くのは 0.085）
        # 押し方
        self.press_speed = d('press_speed', 0.02).value    # 下ろす速さ [m/s]
        self.overpush = d('overpush', 0.008).value         # 当たってから指令をさらに下げる距離＝押す強さ [m]
        self.press_hold_sec = d('press_hold_sec', 1.0).value
        self.lift_speed = d('lift_speed', 0.03).value
        self.side_speed = d('side_speed', 0.05).value      # 真上へ寄せる速さ [m/s]
        self.move_speed_scale = d('move_speed_scale', 0.2).value  # 関節角で動くときの速さ（最大に対する割合）
        # 当たりの判定 [N·m]。実測: 机に当たると 0.5 秒で肩 0.85→0.40、当たっていない間の揺れは肩 0.08・手首 0.017
        self.shoulder_drop = d('shoulder_drop', 0.25).value
        self.wrist_rise = d('wrist_rise', 0.05).value
        # 重さによるずれの補正
        self.correct_xy = d('correct_xy', True).value
        self.xy_tolerance = d('xy_tolerance', 0.002).value
        # 腕は重さで垂れ、手が根元側へ数度傾く（関節の原点の個体差も乗る）。その分だけ、指令の「真下」を
        # 根元から遠ざかる向きへ倒しておく [deg]。実物の手のひらが机と平行になる値を実機で決める
        self.tilt_comp_deg = d('tilt_comp_deg', 0.0).value
        # 握り
        self.use_gripper = d('use_gripper', True).value
        self.grip_effort = d('grip_effort', 1.2).value        # 押す前にここまで握る [N·m]
        self.grip_relax_deg = d('grip_relax_deg', 1.5).value  # 終わったらこれだけ緩める [deg]
        # はんこ置き場（stamp_tool の take / return）
        self.use_stand = d('use_stand', False).value       # false なら take / return は何もせず成功する
        # 置き場の真上の姿勢 [deg]。既定は「押す前の姿勢」を根元で 60° 左へ回したもの。置き場はこの手の真下に置く
        self.stand_pose = [float(v) for v in d('stand_pose', [60.0, -4.0, 0.0, -109.0, 0.0, -66.0, 90.0]).value]
        # 押し終わったとき・はんこを戻したときに戻る待機姿勢 [deg]（関節角 7 つ）
        self.init_pose = [float(v) for v in d('init_pose', [float(v) for v in INIT_POSE]).value]
        self.stand_tip_z = d('stand_tip_z', 0.0).value     # 置き場に立てたはんこの印面の高さ [m]（base_frame。机に直に立てるなら 0）
        self.stand_wrist_z = None    # return で机に着いたときの手首の高さ。次の take はこの高さで握る
        self.stand_open_deg = d('stand_open_deg', 30.0).value   # はんこをまたぐときの指の開き [deg]
        self.stand_close_deg = d('stand_close_deg', 8.0).value  # 握る前にここまで閉じる [deg]（はんこの太さより少し開いた角度）
        self.stand_speed = d('stand_speed', 0.03).value    # 置き場から持ち上げる速さ [m/s]（下ろす速さは press_speed）
        # 目標の TF がこれより古ければ「見えていない」として押さない [s]
        self.max_target_age = d('max_target_age', 10.0).value
        # 試験用：下ろし始めてからこの秒数で「当たった」ことにする（モックの腕には力が無いため）。0 なら使わない
        self.fake_contact_sec = d('fake_contact_sec', 0.0).value

        group = ReentrantCallbackGroup()
        self.lock = threading.Lock()
        self.samples = deque()   # (時刻, {関節: effort})
        self.joints = {}         # 関節: (角度 [rad], effort)
        self.create_subscription(JointState, '/joint_states', self.on_joint_states, 50, callback_group=group)
        self.buf = Buffer()
        self.tfl = TransformListener(self.buf, self)
        self.move = ActionClient(self, MoveGroup, '/move_action', callback_group=group)
        self.exe = ActionClient(self, ExecuteTrajectory, '/execute_trajectory', callback_group=group)
        self.traj = ActionClient(self, FollowJointTrajectory,
                                 '/crane_x7_arm_controller/follow_joint_trajectory', callback_group=group)
        self.grip = ActionClient(self, ParallelGripperCommand,
                                 '/crane_x7_gripper_controller/gripper_cmd', callback_group=group)
        self.cart = self.create_client(GetCartesianPath, '/compute_cartesian_path', callback_group=group)
        # 実行中の軌道を止めるには、アクションの cancel ではなくこのトピックに "stop" を送る
        # （MoveGroupInterface::stop() と同じ。cancel は実行が終わるまで処理されなかった）
        self.stop_pub = self.create_publisher(String, '/trajectory_execution_event', 1)
        self.busy = False
        self.gh = None
        self.fb_cls = PressStamp.Feedback   # いま実行中のアクションの feedback の型
        self.allow_cancel = True   # 後片付け（持ち上げ・待機姿勢）の間は取り消しを受けない
        self.server = ActionServer(
            self, PressStamp, 'press_stamp', self.execute,
            goal_callback=self.on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup())
        self.tool_server = ActionServer(
            self, StampTool, 'stamp_tool', self.execute_tool,
            goal_callback=self.on_tool_goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup())
        stand = 'はんこ置き場を使う' if self.use_stand else 'はんこ置き場は使わない'
        self.get_logger().info(f'press_stamp と stamp_tool を待っています（当たるまで下ろす版、{stand}）')

    # --- 受け取り ---
    def on_joint_states(self, m):
        now = time.time()
        eff = list(m.effort) if len(m.effort) == len(m.name) else [float('nan')] * len(m.name)
        with self.lock:
            self.joints = {n: (p, e) for n, p, e in zip(m.name, m.position, eff)}
            if not math.isnan(eff[0]):
                self.samples.append((now, dict(zip(m.name, eff))))
                while self.samples and now - self.samples[0][0] > 5.0:
                    self.samples.popleft()

    def on_goal(self, goal):
        if self.busy:
            self.get_logger().warn('押している途中なので、新しい goal は受け付けません')
            return GoalResponse.REJECT
        self.busy = True
        self.get_logger().info(f'press_stamp: {goal.target_frame}')
        return GoalResponse.ACCEPT

    def on_tool_goal(self, goal):
        if goal.command not in ('take', 'return'):
            self.get_logger().warn(f'stamp_tool: command は take か return（"{goal.command}" は知らない）')
            return GoalResponse.REJECT
        if self.busy:
            self.get_logger().warn('動いている途中なので、新しい goal は受け付けません')
            return GoalResponse.REJECT
        self.busy = True
        self.get_logger().info(f'stamp_tool: {goal.command}')
        return GoalResponse.ACCEPT

    def execute_tool(self, gh):
        self.gh = gh
        self.fb_cls = StampTool.Feedback
        result = StampTool.Result()
        try:
            if not self.use_stand:
                result.message = '置き場を使わない設定（use_stand:=false）なので、何もしません'
            elif gh.request.command == 'take':
                self.take_stamp()
                result.message = 'はんこを取りました'
            else:
                self.return_stamp()
                result.message = 'はんこを戻しました'
            gh.succeed()
            self.get_logger().info(result.message)
        except Canceled:
            result.message = '取り消されました'
            gh.canceled()
            self.get_logger().info('取り消されました')
        except Abort as e:
            result.message = str(e)
            gh.abort()
            self.get_logger().error(str(e))
        except Exception as e:  # noqa: BLE001
            result.message = f'内部のエラー: {e!r}'
            gh.abort()
            self.get_logger().error(result.message + '\n' + traceback.format_exc())
        finally:
            self.busy = False
        return result

    def execute(self, gh):
        self.gh = gh
        self.fb_cls = PressStamp.Feedback
        result = PressStamp.Result()
        try:
            self.run(gh.request)
            result.message = '押しました'
            gh.succeed()
            self.get_logger().info('押しました')
        except Canceled:
            result.message = '取り消されました'
            gh.canceled()
            self.get_logger().info('取り消されました')
        except Abort as e:
            result.message = str(e)
            gh.abort()
            self.get_logger().error(str(e))
        except Exception as e:  # noqa: BLE001
            result.message = f'内部のエラー: {e!r}'
            gh.abort()
            self.get_logger().error(result.message + '\n' + traceback.format_exc())
        finally:
            self.busy = False
        return result

    # --- 小道具 ---
    def wait(self, fut, timeout):
        end = time.time() + timeout
        while not fut.done() and time.time() < end:
            time.sleep(0.01)
        return fut.result() if fut.done() else None

    def sleep(self, sec, cancelable=False):
        end = time.time() + sec
        while time.time() < end:
            if cancelable and self.gh.is_cancel_requested:
                return
            time.sleep(0.02)

    def check_cancel(self):
        if self.gh.is_cancel_requested:
            raise Canceled()

    def report(self, state, progress):
        fb = self.fb_cls()
        fb.state, fb.progress = state, float(progress)
        self.gh.publish_feedback(fb)

    def avg(self, t0, t1, joint):
        with self.lock:
            v = [e[joint] for t, e in self.samples if t0 <= t < t1 and joint in e]
        return sum(v) / len(v) if v else None

    def pose(self, timeout=2.0):
        end = time.time() + timeout
        while True:
            try:
                return self.buf.lookup_transform(self.base_frame, LINK, Time()).transform
            except Exception as e:  # noqa: BLE001
                if time.time() > end:
                    raise Abort(f'手先の TF が取れません: {e}')
                time.sleep(0.05)

    def tip(self):
        """いまの実際の関節角から計算した、印面の中心の位置。"""
        tr = self.pose()
        ox, oy, oz = rotate(tr.rotation, (self.tip_x, self.tip_y, self.tip_length))
        return tr.translation.x + ox, tr.translation.y + oy, tr.translation.z + oz

    def read_target(self, frame):
        # 手先のカメラだと、近づくうちにカードが見えなくなる。動き出す前に 1 回だけ読んで覚えておく
        try:
            t = self.buf.lookup_transform(self.base_frame, frame, Time())
        except Exception as e:  # noqa: BLE001
            raise Abort(f'{self.base_frame} → {frame} の TF がありません: {e}')
        stamp = Time.from_msg(t.header.stamp)
        if stamp.nanoseconds > 0:   # static な TF は時刻が 0 なので古さを見ない
            age = (self.get_clock().now() - stamp).nanoseconds * 1e-9
            if age > self.max_target_age:
                raise Abort(f'{frame} が {age:.0f} 秒前から更新されていません')
        return t.transform.translation.x, t.transform.translation.y

    def need_effort(self):
        end = time.time() + 3.0
        while time.time() < end:
            with self.lock:
                n = len(self.samples)
            if n >= 50:
                return True
            time.sleep(0.05)
        if self.fake_contact_sec > 0:
            self.get_logger().warn('関節の力（effort）が来ていません。試験用の「当たり」だけで動かします')
            return False
        raise Abort('関節の力（effort）が取れないので、当たりを判定できません')

    # --- グリッパ ---
    def hand(self):
        with self.lock:
            pos, eff = self.joints.get(HAND, (float('nan'), float('nan')))
        return math.degrees(pos), eff

    def send_hand(self, deg):
        if not self.grip.wait_for_server(timeout_sec=3.0):
            raise Abort('グリッパのアクションがありません')
        g = ParallelGripperCommand.Goal()
        g.command.name = [HAND]
        g.command.position = [math.radians(max(-5.0, min(90.0, deg)))]
        self.grip.send_goal_async(g)

    def tighten(self):
        """握り直す。グリッパは位置制御なので、1° ずつ閉じて力が上がったところで止める。指令の角度を返す。"""
        pos, eff = self.hand()
        if math.isnan(pos):
            raise Abort('グリッパの角度が取れません')
        cmd = pos
        for _ in range(20):
            cmd -= 1.0
            if cmd < -5.0:
                break
            self.send_hand(cmd)
            self.sleep(0.2)
            pos, eff = self.hand()
            if abs(eff) > self.grip_effort or pos - cmd > 6.0:
                self.get_logger().info(f'握りました: 指令 {cmd:.1f}° / 実際 {pos:.1f}° / 力 {eff:+.2f} N·m')
                return cmd
        # 閉じきっても grip_effort に届かないことがある（指の可動域の端）。十分な力が出ていれば握れているとみなす
        if abs(eff) > 0.8:
            cmd = max(cmd, -5.0)
            self.get_logger().warn(f'閉じきりました（力 {eff:+.2f} N·m、目標 {self.grip_effort:.1f} に届かず）。このまま進めます')
            return cmd
        raise Abort('はんこを握れていません（グリッパが閉じても力が上がらない）。先にはんこを持たせてください')

    # --- 腕 ---
    def stop_traj(self):
        self.stop_pub.publish(String(data='stop'))

    def start_traj(self, traj, label):
        if not self.exe.wait_for_server(timeout_sec=5.0):
            raise Abort('/execute_trajectory がありません（move_group は動いていますか）')
        g = ExecuteTrajectory.Goal()
        g.trajectory = traj
        gh = self.wait(self.exe.send_goal_async(g), 5.0)
        if not gh or not gh.accepted:
            raise Abort(f'{label}：実行が受け付けられませんでした')
        return gh

    def run_traj(self, traj, label):
        gh = self.start_traj(traj, label)
        rf = gh.get_result_async()
        end = time.time() + duration(traj) + 15.0
        while not rf.done() and time.time() < end:
            if self.allow_cancel and self.gh.is_cancel_requested:
                self.stop_traj()
                self.wait(rf, 5.0)
                raise Canceled()
            time.sleep(0.01)
        res = rf.result() if rf.done() else None
        if res is None:
            self.stop_traj()
            raise Abort(f'{label}：時間内に終わりませんでした')
        if res.result.error_code.val != 1:
            raise Abort(f'{label}：実行に失敗しました（MoveIt のエラーコード {res.result.error_code.val}）')

    def down_q(self, x, y, yaw=0.0):
        """(x, y) の上での「真下」の指令の向き。DOWN_Q を根元まわりに yaw [rad] 回し、
        根元から遠ざかる向きへ tilt_comp_deg だけ倒したもの。"""
        q = qmul(qaxis((0.0, 0.0, 1.0), yaw), DOWN_Q) if yaw else DOWN_Q
        a = math.radians(self.tilt_comp_deg)
        if abs(a) < 1e-6:
            return q
        th = math.atan2(y, x)
        return qmul(qaxis((-math.sin(th), math.cos(th), 0.0), -a), q)

    def tilted(self, joints_deg):
        """手が真下の姿勢（関節角）に、tilt_comp_deg を手首の曲げで足したもの。"""
        j = list(joints_deg)
        j[5] += self.tilt_comp_deg
        return j

    def plan_line(self, points, speed, label, orientation=None):
        """手先（指は真下）を points の順にまっすぐ動かす軌道を作る。points は gripper_base_link の (x, y, z)。"""
        if not self.cart.wait_for_service(timeout_sec=5.0):
            raise Abort('/compute_cartesian_path がありません（move_group は動いていますか）')
        tr = self.pose()
        req = GetCartesianPath.Request()
        req.header.frame_id = self.base_frame
        req.start_state.is_diff = True
        req.group_name = 'arm'
        req.link_name = LINK
        prev = (tr.translation.x, tr.translation.y, tr.translation.z)
        dist = 0.0
        for x, y, z in points:
            p = Pose()
            p.position.x, p.position.y, p.position.z = x, y, z
            # 向きはいつも「真下」を指令する。実際の向き（重さで数度傾く）を次の指令に使うと、傾きが積み重なる
            p.orientation = orientation or self.down_q(x, y)
            req.waypoints.append(p)
            dist += math.dist(prev, (x, y, z))
            prev = (x, y, z)
        req.max_step = 0.001
        req.avoid_collisions = True
        req.max_velocity_scaling_factor = 0.1
        req.max_acceleration_scaling_factor = 0.1
        res = self.wait(self.cart.call_async(req), 10.0)
        if res is None or res.fraction < 0.99:
            frac = 'なし' if res is None else f'{res.fraction * 100:.0f}%'
            raise Abort(f'{label}：直線で動けません（動ける割合 {frac}）。腕が届かない位置かもしれません')
        pts = res.solution.joint_trajectory.points
        for a, b in zip(pts, pts[1:]):
            if max(abs(u - v) for u, v in zip(a.positions, b.positions)) > 0.15:
                raise Abort(f'{label}：関節が大きく飛ぶ経路になったので動かしません')
        stretch(res.solution, dist / speed)
        return res.solution

    def move_line(self, x, y, z, speed, label, orientation=None):
        self.run_traj(self.plan_line([(x, y, z)], speed, label, orientation), label)

    def direct(self, index, deg, sec):
        """関節を 1 つだけ、計画なしでゆっくり動かす（計画が出発点を拒否するときの抜け道）。"""
        with self.lock:
            if any(j not in self.joints for j in ARM):
                raise Abort('/joint_states が来ていません')
            cur = [self.joints[j][0] for j in ARM]
        goal = list(cur)
        goal[index] = math.radians(deg)
        if not self.traj.wait_for_server(timeout_sec=5.0):
            raise Abort('腕のコントローラのアクションがありません')
        g = FollowJointTrajectory.Goal()
        g.trajectory.joint_names = ARM
        b = JointTrajectoryPoint(positions=goal, velocities=[0.0] * 7)
        b.time_from_start.sec = int(sec)
        g.trajectory.points = [JointTrajectoryPoint(positions=cur, velocities=[0.0] * 7), b]
        gh = self.wait(self.traj.send_goal_async(g), 5.0)
        if gh and gh.accepted:
            self.wait(gh.get_result_async(), sec + 10.0)
        self.sleep(0.5)

    def fix_start(self):
        """電源を入れた直後の折りたたんだ姿勢は、MoveIt が出発点として拒否する（肩が範囲を越える・
        手先のカメラと上腕がぶつかっている判定）。肩と肘だけ少し動かして抜け出す。動かしたら True。"""
        with self.lock:
            tilt = self.joints.get(SHOULDER, (0.0, 0.0))[0]
            elbow = self.joints.get(ELBOW, (0.0, 0.0))[0]
        moved = False
        if abs(tilt) > math.radians(90.5):
            self.get_logger().warn(f'肩が {math.degrees(tilt):.1f}° なので 88° まで戻します')
            self.direct(1, math.copysign(88.0, tilt), 3)
            moved = True
        if elbow < math.radians(-150.0):
            self.get_logger().warn(f'肘が {math.degrees(elbow):.1f}° なので -145° まで開きます')
            self.direct(3, -145.0, 4)
            moved = True
        return moved

    def go_named(self, joints_deg, label):
        if not self.move.wait_for_server(timeout_sec=10.0):
            raise Abort('/move_action がありません（move_group は動いていますか）')
        fixed = False
        code = None
        for _ in range(5):
            g = MoveGroup.Goal()
            r = g.request
            r.group_name = 'arm'
            r.num_planning_attempts = 5
            r.allowed_planning_time = 5.0
            r.max_velocity_scaling_factor = self.move_speed_scale
            r.max_acceleration_scaling_factor = self.move_speed_scale
            r.start_state.is_diff = True
            r.goal_constraints = [Constraints(joint_constraints=[
                JointConstraint(joint_name=j, position=math.radians(deg), tolerance_above=0.01,
                                tolerance_below=0.01, weight=1.0) for j, deg in zip(ARM, joints_deg)])]
            g.planning_options.plan_only = True
            gh = self.wait(self.move.send_goal_async(g), 10.0)
            if not gh or not gh.accepted:
                raise Abort(f'{label}：計画が受け付けられませんでした')
            res = self.wait(gh.get_result_async(), 60.0)
            code = res.result.error_code.val if res else None
            if code != 1:
                if not fixed and self.fix_start():
                    fixed = True
                    continue
                break
            # 7 軸なので大回りする解が出ることがある。各関節が出発と到着の間 ±15° に収まる計画だけ実行する
            jt = res.result.planned_trajectory.joint_trajectory
            detour = False
            for i in range(len(jt.joint_names)):
                a, b = jt.points[0].positions[i], jt.points[-1].positions[i]
                lo, hi = min(a, b) - math.radians(15), max(a, b) + math.radians(15)
                if any(not lo <= pt.positions[i] <= hi for pt in jt.points):
                    detour = True
            if detour:
                self.get_logger().warn(f'{label}：寄り道する計画が出たので、計画し直します')
                code = 'detour'
                continue
            self.run_traj(res.result.planned_trajectory, label)
            return
        raise Abort(f'{label}へ動けませんでした（{code}）')

    def descend(self, cx, cy, hover_z, speed, z_end=None, orientation=None, stop_z=None, allow_fake=True,
                label='押し下げ'):
        """当たるまでまっすぐ下ろす。当たったら止めて (高さ, 理由, 秒) を返す。当たらなければ None。
        stop_z を渡すと、手首の実際の高さがそこまで下がったところでも止める（理由は '高さ'）。"""
        if z_end is None:
            z_end = max(self.gripper_z_min, self.paper_z + self.tip_length - self.search_below)
        # 新しい軌道は「いまの実際の姿勢」から始まるので、最初の 5 mm で指令の位置へ戻し、あとは真下へ
        z_first = min(hover_z, self.pose().translation.z) - 0.005
        if z_first <= z_end:
            raise Abort('下ろし始めの高さが低すぎます（hover_height を確かめてください）')
        traj = self.plan_line([(cx, cy, z_first), (cx, cy, z_end)], speed, label, orientation)
        dur = duration(traj)
        min_drop, moving_drop = 0.33 * speed * WINDOW, 0.6 * speed * WINDOW
        gh = self.start_traj(traj, label)
        rf = gh.get_result_async()
        t0 = time.time()
        hist = deque()
        contact, moving_since, established, canceled, stopped = None, None, False, False, False
        while not rf.done():
            time.sleep(0.01)
            now = time.time()
            el = now - t0
            if not stopped and (el > dur + 10.0 or self.gh.is_cancel_requested):
                canceled = self.gh.is_cancel_requested
                stopped = True
                self.stop_traj()
                continue
            try:
                z = self.buf.lookup_transform(self.base_frame, LINK, Time()).transform.translation.z
            except Exception:  # noqa: BLE001
                continue
            if stop_z is not None and z <= stop_z and contact is None and not stopped:
                contact = (z, '高さ', el)
                stopped = True
                self.stop_traj()
                continue
            hist.append((now, z))
            while hist and now - hist[0][0] > WINDOW:
                hist.popleft()
            full = now - hist[0][0] > WINDOW * 0.9
            drop = hist[0][1] - z
            # 動き出しは歯車の摩擦で数秒その場に止まる。「下がり始めた」のを 1 秒見てから判定を有効にする
            if full and drop > moving_drop:
                moving_since = moving_since or now
                if now - moving_since > 1.0:
                    established = True
            elif full:
                moving_since = None
            why = None
            if established and contact is None:
                s_now, s_base = self.avg(now - 0.15, now, SHOULDER), self.avg(now - 1.5, now - 0.4, SHOULDER)
                w_now, w_base = self.avg(now - 0.15, now, WRISTP), self.avg(now - 1.5, now - 0.4, WRISTP)
                if None not in (s_now, s_base, w_now, w_base):
                    if s_base - s_now > self.shoulder_drop:
                        why = f'肩の力 {s_base:+.2f} → {s_now:+.2f}'
                    elif w_now - w_base > self.wrist_rise:
                        why = f'手首の力 {w_base:+.2f} → {w_now:+.2f}'
                if why is None and full and drop < min_drop and el < dur - IGNORE_END:
                    why = '高さが止まった'
            if allow_fake and why is None and contact is None and 0 < self.fake_contact_sec < el:
                why = '試験用'
            if why and contact is None and not stopped:
                contact = (z, why, el)
                stopped = True
                self.stop_traj()
        self.wait(rf, 5.0)
        if canceled:
            raise Canceled()
        return contact

    # --- 押す ---
    def run(self, goal):
        over = goal.press_depth if goal.press_depth > 0 else self.overpush
        # velocity_scale は「最大に対する割合」。0.1 を 20 mm/s として読み替える（上限 30 mm/s）
        speed = min(0.03, 0.2 * goal.velocity_scale) if goal.velocity_scale > 0 else self.press_speed
        tx, ty = self.read_target(goal.target_frame)
        self.get_logger().info(f'目標 ({tx:.3f}, {ty:.3f}) m')
        self.need_effort()
        self.report('approach', 0.0)
        tight = self.tighten() if self.use_gripper else None
        hover_z = self.paper_z + self.hover_height + self.tip_length
        cx, cy = tx - self.tip_x_base(), ty - self.tip_y_base()
        moved = lowered = False
        error = None
        try:
            self.check_cancel()
            self.go_named(self.tilted(DOWN_POSE), '押す前の姿勢')
            moved = True
            self.report('approach', 0.3)
            self.check_cancel()
            self.move_line(cx, cy, hover_z, self.side_speed, '真上へ')
            lowered = True
            if self.correct_xy:
                for _ in range(2):
                    self.sleep(0.5)
                    ax, ay, _ = self.tip()
                    ex, ey = tx - ax, ty - ay
                    err = math.hypot(ex, ey)
                    self.get_logger().info(f'真上でのずれ: 前後 {ex * 1000:+.1f} / 左右 {ey * 1000:+.1f} mm')
                    if err < self.xy_tolerance:
                        break
                    if err > 0.04:
                        raise Abort(f'真上でのずれが {err * 1000:.0f} mm あります。大きすぎるので押しません')
                    cx, cy = cx + ex, cy + ey
                    self.move_line(cx, cy, hover_z, self.side_speed, 'ずれの補正')
            self.check_cancel()
            self.report('press', 0.5)
            contact = self.descend(cx, cy, hover_z, speed)
            if contact is None:
                raise Abort('紙に当たりませんでした（paper_z と tip_length を確かめてください）')
            self.get_logger().info(f'当たりました（{contact[1]}、{contact[2]:.1f} 秒）: 手首の高さ {contact[0]:.4f} m')
            self.sleep(0.7)
            if over > 0:
                # 押し込みは、いま当たっている実際の位置と向きのまま、まっすぐ下へ（紙の上で横に引きずらない）
                tr = self.pose()
                z_push = max(self.gripper_z_min, tr.translation.z - over)
                self.move_line(tr.translation.x, tr.translation.y, z_push, 0.005, '押し込み', tr.rotation)
            self.report('hold', 0.75)
            self.sleep(self.press_hold_sec, cancelable=True)
            px, py, pz = self.tip()
            self.get_logger().info(
                f'押した位置（TF）: ({px:.4f}, {py:.4f}) m／目標との差 前後 {(px - tx) * 1000:+.1f} / '
                f'左右 {(py - ty) * 1000:+.1f} mm／印面の高さ {pz * 1000:+.1f} mm')
            self.check_cancel()   # 押している間に取り消されたら、持ち上げてから「取り消し」で終わる
        except (Abort, Canceled) as e:
            error = e
        # 後片付け。失敗しても取り消されても、紙から離して待機姿勢へ戻る
        self.allow_cancel = False
        try:
            if lowered:
                self.report('lift', 0.85)
                self.move_line(cx, cy, hover_z, self.lift_speed, '持ち上げ')
        except Abort as e:
            error = error or e
        try:
            if moved:
                self.report('home', 0.95)
                self.go_named(self.init_pose, '待機姿勢')
            if tight is not None:
                self.send_hand(tight + self.grip_relax_deg)
        except Abort as e:
            error = error or e
        finally:
            self.allow_cancel = True
        if error:
            raise error
        self.report('home', 1.0)

    # --- はんこ置き場（stamp_tool） ---
    def stand_grip_z(self):
        """置き場に立てたはんこを握るときの、手先（gripper_base_link）の実際の高さ。
        前に return で置いたときの高さを覚えていれば、それを使う（はんこの同じ位置を握り直すため）。"""
        if self.stand_wrist_z is not None:
            return max(self.gripper_z_min, self.stand_wrist_z + 0.002)
        return max(self.gripper_z_min, self.stand_tip_z + self.tip_length)

    def over_stand(self):
        """置き場の真上の姿勢へ行き、そこでの実際の手先の位置と向きを返す。"""
        self.go_named(self.tilted(self.stand_pose), 'はんこ置き場の上')
        self.sleep(0.5)
        return self.pose()

    def stand_q(self, x, y):
        """置き場の上での指令の向き（置き場の姿勢と同じだけ根元まわりに回した「真下」＋傾きの補正）。"""
        return self.down_q(x, y, math.radians(self.stand_pose[0]))

    def take_stamp(self):
        """置き場に立ててあるはんこを、上からまたいで握り、置き場の上まで持ち上げる。"""
        self.report('move', 0.0)
        self.need_effort()
        top = self.over_stand()
        x, y, z_top = top.translation.x, top.translation.y, top.translation.z
        if self.use_gripper:
            self.send_hand(self.stand_open_deg)
            self.sleep(1.0)
        self.check_cancel()
        lowered = False
        error = None
        try:
            self.report('lower', 0.3)
            lowered = True
            z_grip = self.stand_grip_z()
            # 上下は、置き場の姿勢の向き（＋傾きの補正）を指令したまま、まっすぐ（横に振らない）。腕は重さで指令より下がるので、
            # 指令は握る高さより下まで出しておき、手首の実際の高さが届いたところで止める
            hit = self.descend(x, y, z_top, self.press_speed, z_end=max(self.gripper_z_min, z_grip - 0.02),
                               orientation=self.stand_q(x, y), stop_z=z_grip + 0.005, allow_fake=False,
                               label='置き場へ下ろす')
            if hit is not None and hit[1] != '高さ':
                raise Abort(f'置き場へ下ろす途中で何かに当たりました（{hit[1]}）。はんこの位置を確かめてください')
            self.sleep(0.5)
            self.get_logger().info(
                f'握る高さ: 手首 {self.pose().translation.z:.4f} m（目標 {z_grip:.4f} m）')
            self.check_cancel()
            self.report('grip', 0.6)
            if self.use_gripper:
                self.send_hand(self.stand_close_deg)   # 1° ずつ閉じる前に、はんこの太さの手前まで閉じておく
                self.sleep(1.0)
                self.tighten()
        except (Abort, Canceled) as e:
            error = e
        # 後片付け。失敗しても取り消されても、置き場の上まで持ち上げる
        self.allow_cancel = False
        try:
            if lowered:
                self.report('lift', 0.8)
                self.move_line(x, y, z_top, self.stand_speed, '持ち上げ', self.stand_q(x, y))
        except Abort as e:
            error = error or e
        finally:
            self.allow_cancel = True
        if error:
            raise error
        self.report('lift', 1.0)

    def return_stamp(self):
        """握っているはんこを、机に当たるまで下ろして置き場に立て、放して待機姿勢に戻る。"""
        self.report('move', 0.0)
        self.need_effort()
        top = self.over_stand()
        x, y, z_top = top.translation.x, top.translation.y, top.translation.z
        self.check_cancel()
        lowered = False
        error = None
        try:
            self.report('lower', 0.3)
            lowered = True
            z_end = max(self.gripper_z_min, self.stand_tip_z + self.tip_length - self.search_below)
            hit = self.descend(x, y, z_top, self.press_speed, z_end=z_end, orientation=self.stand_q(x, y),
                               label='置き場へ下ろす')
            self.sleep(0.5)
            now = self.pose()
            if hit is None:
                self.get_logger().warn(
                    f'机に当たった手応えがないまま下まで来ました（手首 {now.translation.z:.4f} m）。ここで放します')
            else:
                self.get_logger().info(
                    f'机に着きました（{hit[1]}、{hit[2]:.1f} 秒）: 手首 ({now.translation.x:.3f}, '
                    f'{now.translation.y:.3f}, {now.translation.z:.4f}) m')
                if hit[1] != '試験用':
                    self.stand_wrist_z = now.translation.z   # 次に取るときは、この高さで握る
            self.report('release', 0.6)
            if self.use_gripper:
                self.send_hand(self.stand_open_deg)
                self.sleep(1.0)
        except (Abort, Canceled) as e:
            error = e
        self.allow_cancel = False
        try:
            if lowered:
                self.report('lift', 0.8)
                self.move_line(x, y, z_top, self.stand_speed, '持ち上げ', self.stand_q(x, y))
            self.report('home', 0.9)
            self.go_named(self.init_pose, '待機姿勢')
        except Abort as e:
            error = error or e
        finally:
            self.allow_cancel = True
        if error:
            raise error
        self.report('home', 1.0)

    # 印面の横ずれ（tip_x, tip_y は gripper_base_link の座標）を、指が真下のときの base_frame の向きに直す
    def tip_x_base(self):
        return rotate(DOWN_Q, (self.tip_x, self.tip_y, 0.0))[0]

    def tip_y_base(self):
        return rotate(DOWN_Q, (self.tip_x, self.tip_y, 0.0))[1]


def main():
    rclpy.init()
    node = PressStampContactServer()
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
