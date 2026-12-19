#!/usr/bin/env python3
# Copyright 2026 Team Jubilant
# SPDX-License-Identifier: Apache 2.0
"""ArUco カードの位置から押印欄の位置を求め、TF の target_0 として出すノード。

流れ
  1. カメラ画像から ArUco マーカー（ID 1〜4）を探す
  2. 16 個の角とカードの寸法から、カメラに対するカードの位置・向きを求める（solvePnP）
     → TF「カメラの座標系 → card」を毎フレーム出す
  3. カードが STILL_SEC 秒止まったら、真上から見た画像を作って Claude に押印欄を探させる（カード 1 枚につき 1 回）
     → それ以降は TF「card → target_0」も毎フレーム出す（カードが替わったら出すのをやめる）
  press_the_stamp_tf は base_link → target_0 を読むので、カメラの座標系が
  ロボットの TF につながっていれば（手先のカメラなら取り付け位置の static TF）、そのまま押しに行く。

カード（台紙 corner0.pdf）の決まりは ocr_recognizer の ocr_node と同じ:
  - 台紙の向きで横 210 × 縦 148.5 mm。台紙の右端が、読むときの上
  - 台紙の向きで左上 ID 1・右上 ID 2・右下 ID 3・左下 ID 4。黒い四角は一辺 30 mm、紙の端から 15.5 mm

card 座標系: 原点は台紙の向きでの紙の左上の角。x は台紙の右向き、y は台紙の下向き、z は紙の裏向き（単位 m、実際の大きさ）。

アームを紙に正対させる側（aruco_follower の follow_marker）のために、次の 2 つの TF も出す。
  card → card_center      … 紙の中心。ArUco マーカーと同じ向き（x は台紙の右向き、y は台紙の上向き、z は紙の表からカメラ側へ）
  card_center → card_view … follow_marker の marker_frame に渡す点。手先をここに正対させると、
                            カメラが紙の中心の真上に来て、紙の長い辺が画像の横になる
follow_marker は「手先」を marker_frame の真上に持っていくが、カメラは手先から数 cm ずれて付いている。
card_center にそのまま正対すると、紙が画面の中心から外れ、長い辺が画像の縦に来て、マーカーが 4 つ入りきらない。
そこで card_view は、card_center を面内で view_yaw_deg（既定 90°）回し、カメラの取り付け位置（camera_offset）の
ぶんだけずらしてある（follow_marker の approach_yaw が既定の -90° のときの向き）。
紙の四隅まで画面に入れるには、follow_marker の hover_offset を 0.30 m くらいにする（D435 の場合）。
紙の長い辺を画像の横にする向きは 2 つ（180° 違い）ある。片方は手首を半回転させることになり、アームが届かない
（紙がロボット向きのとき、正対に失敗した）。view_auto_flip:=true（既定）のときは、紙の向き（base_frame から見た角度）を
見て、手先の回転が小さいほうを選ぶ。画像は上下逆さになることがあるが、読む側は ArUco の ID で向きを直すので困らない。
文字を読むには、この高さだと 640x480 では粗いので、カメラの画像は 1280x720 で流す。

BT（manipulator_BehaviorTreeController）の木が「紙が置かれた・取り除かれた」を見られるように、
カードが見えているかを topic bt/card_visible（std_msgs/Bool、0.5 秒ごと）に流す。
bt_executor の bool_inputs に card_visible を入れると、木の中で {card_visible} として使える。

紙の天地（どちら向きに置かれているか）も流す。ArUco の ID で紙の角を区別しているので、4 つとも見えていれば向きが分かる。
  bt/card_toward_robot（std_msgs/Bool、0.5 秒ごと） … 紙がロボット向きか（ロボットから見て文字が正しい向き。
                                                      ± toward_robot_tol_deg 以内）。紙が見えていない間は false
  bt/card_top_deg（std_msgs/Float64）               … 紙の「読む向きの上」が、ロボットの正面（base_frame の +x）から
                                                      何度回っているか。0 がロボット向き、±180 が向かいの人向き、
                                                      +90 は上がロボットの左。紙が見えていない間は流さない
bt_executor の bool_inputs に card_toward_robot、float_inputs に card_top_deg を入れると、木の中で使える。
base_frame からカメラまでの TF（腕の関節とカメラの取り付け位置）が要る。

hold_target:=true のときは、find_field で見つけた欄を base_frame から見た位置で覚え、target_frame の TF を
base_frame の子として出し続ける（見つけたあと紙を動かさない前提）。腕がはんこを取りに行くなどして
紙が見えなくなっても押せる。次に find_field が呼ばれるか、hold_timeout 秒たつと忘れる。

BT などから呼ぶときは auto_find:=false にして、アクション find_field（stamp_skill_msgs/action/FindField）で
「押印欄（stamp）」か「署名欄（signature）」を探させる。呼ばれたときだけ Claude に問い合わせ、見つけた欄を
target_frame の TF として出し、base_frame から見た位置を結果で返す。

Claude を使わずに試すときは、押印欄の位置をパラメータ stamp_point_mm で直接渡す
（台紙の向きで紙の左上からの mm。例: -p stamp_point_mm:="[180.0, 110.0]"）。

印刷が縮んだカード（例: 「用紙に合わせる」で 95% になったもの）は、パラメータ print_scale に倍率を渡す
（例: -p print_scale:=0.95）。カードの寸法・押印欄の mm はすべて元の PDF の値のまま扱い、
カメラからの距離を出すところ（solvePnP の点と card → target_0）だけ実際の大きさに直す。
倍率は、マーカー 1 と 2 の外側の端から端まで（元の PDF で 179 mm）を測って割ると正確。
"""

import base64
import math
import threading
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import TransformStamped
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, Float64
from stamp_skill_msgs.action import FindField
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

try:
    import anthropic
    from pydantic import BaseModel
except ImportError:  # stamp_point_mm を渡して Claude を使わないなら無くてよい
    anthropic = None
    BaseModel = object


# ---- カードの寸法（ocr_node と同じ） ---------------------------------------------
SHEET_W, SHEET_H = 210.0, 148.5   # 台紙の向きでの紙の大きさ（mm）
MARKER_MM = 30.0                  # 黒い四角の一辺（mm）
EDGE_MM = 15.5                    # 紙の端から黒い四角まで（mm）
MARKER_IDS = [1, 2, 3, 4]

STILL_PX = 5        # 前の画像からこれ以下しか動いていなければ「止まっている」（px）
STILL_SEC = 1.0     # 止まった状態がこの秒数続いたら押印欄を探す
LOST_SEC = 3.0      # カードがこの秒数見えなければ、別のカードになったとみなして押印欄を忘れる
VISIBLE_SEC = 1.0   # 最後に見えてからこの秒数までは「見えている」（bt/card_visible）

# Claude に見せる画像の細かさ。1 mm = 4 px で、読む向き（A5 縦）にすると 594 × 840 px。
# 大きすぎる画像は Claude の側で縮められて座標がずれるので、長い辺を 1000 px 以下にしている
PX_PER_MM = 4
MODEL = 'claude-opus-5-5'

SYSTEM_PROMPT = """\
You look at a photo of a paper document, taken straight from above and cropped to the paper.
Find the place where a seal or stamp (hanko) should be pressed: a box or blank area labelled
for example "Seal", "Stamp", "Company seal", "Approved", "Received by", "Signature / Seal", "印", "捺印", "受領印".
If there is a printed box for it, give the centre of the box. If there are several, choose the one
the document most clearly asks the reader to stamp. If there is none, set found to false.
Coordinates are in pixels of the image you were given: x to the right, y downward, origin at the top-left.
"""

# 2026 Jubilant: 署名欄を探すとき（FindField の field_type="signature"）
SIGNATURE_PROMPT = """\
You look at a photo of a paper document, taken straight from above and cropped to the paper.
Find the place where the reader should write their signature or name: a line or box labelled
for example "Signature", "Sign here", "Name", "Received by", "署名", "氏名", "サイン".
Give the centre of the blank space where the handwriting should go (not the printed label).
If there are several, choose the one the document most clearly asks the reader to sign. If there is none, set found to false.
Coordinates are in pixels of the image you were given: x to the right, y downward, origin at the top-left.
"""

PROMPTS = {'stamp': SYSTEM_PROMPT, 'signature': SIGNATURE_PROMPT}
QUESTIONS = {'stamp': 'Where should the stamp go?', 'signature': 'Where should the signature go?'}


class StampField(BaseModel):
    found: bool          # 押印欄があったか
    center_x: float      # 押印欄の中心（画像の px、右向き）
    center_y: float      # 押印欄の中心（画像の px、下向き）
    label: str           # 押印欄の近くに書いてある言葉（例 "Received by"）
    reason: str          # そこを選んだ理由（短く）


def marker_corners_mm():
    """マーカー ID ごとの 4 つの角（台紙の向き、紙の左上からの mm）。順番は OpenCV と同じ 左上→右上→右下→左下。"""
    far_x = SHEET_W - EDGE_MM - MARKER_MM
    far_y = SHEET_H - EDGE_MM - MARKER_MM
    tl = {1: (EDGE_MM, EDGE_MM), 2: (far_x, EDGE_MM), 3: (far_x, far_y), 4: (EDGE_MM, far_y)}
    s = MARKER_MM
    return {i: np.array([[x, y], [x + s, y], [x + s, y + s], [x, y + s]], np.float32)
            for i, (x, y) in tl.items()}


def rotation_matrix_to_quaternion(r):
    """3×3 の回転行列を (x, y, z, w) の四元数にする。"""
    w = np.sqrt(max(0.0, 1.0 + r[0, 0] + r[1, 1] + r[2, 2])) / 2
    x = np.sqrt(max(0.0, 1.0 + r[0, 0] - r[1, 1] - r[2, 2])) / 2
    y = np.sqrt(max(0.0, 1.0 - r[0, 0] + r[1, 1] - r[2, 2])) / 2
    z = np.sqrt(max(0.0, 1.0 - r[0, 0] - r[1, 1] + r[2, 2])) / 2
    x = np.copysign(x, r[2, 1] - r[1, 2])
    y = np.copysign(y, r[0, 2] - r[2, 0])
    z = np.copysign(z, r[1, 0] - r[0, 1])
    return x, y, z, w


def rotate_vector(q, v):
    """四元数 q（x, y, z, w を持つもの）でベクトル v を回す。"""
    x, y, z, w = q.x, q.y, q.z, q.w
    vx, vy, vz = v
    return (
        (1 - 2 * (y * y + z * z)) * vx + 2 * (x * y - z * w) * vy + 2 * (x * z + y * w) * vz,
        2 * (x * y + z * w) * vx + (1 - 2 * (x * x + z * z)) * vy + 2 * (y * z - x * w) * vz,
        2 * (x * z - y * w) * vx + 2 * (y * z + x * w) * vy + (1 - 2 * (x * x + y * y)) * vz,
    )


class CardTargetPublisher(Node):

    def __init__(self):
        super().__init__('card_target_publisher')
        self.declare_parameter('image_topic', '/camera/camera/color/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/camera/color/camera_info')
        self.declare_parameter('card_frame', 'card')
        # 紙の TF の親にする座標系。空なら画像の header.frame_id（カメラの取り付けがモデルと違うとき、直した座標系の名前を入れる）
        self.declare_parameter('camera_frame_override', '')
        self.declare_parameter('target_frame', 'target_0')
        self.declare_parameter('stamp_point_mm', [0.0, 0.0])   # [0, 0] のときは Claude で探す
        self.declare_parameter('print_scale', 1.0)              # 印刷の倍率（実際の大きさ ÷ PDF の大きさ）
        # true: カードが止まったら自動で押印欄を探す（今までの動き）。
        # false: アクション find_field で呼ばれたときだけ探す（BT から使うとき）
        self.declare_parameter('auto_find', True)
        self.declare_parameter('base_frame', 'base_link')       # find_field の結果の位置をどこから見て返すか
        # 紙の中心の TF（マーカーと同じ向き）。空なら card_center も card_view も出さない
        self.declare_parameter('center_frame', 'card_center')
        # アームを正対させる点の TF（follow_marker の marker_frame に渡す）。空なら出さない
        self.declare_parameter('view_frame', 'card_view')
        self.declare_parameter('view_yaw_deg', 90.0)            # card_view を紙の面内で回す角度（90 で紙の長い辺が画像の横）
        # カメラの取り付け位置（crane_x7_gripper_base_link から見たカメラの x, y [m]）。card_view をこのぶんずらす
        self.declare_parameter('camera_offset', [0.0325, 0.0445])
        # true: 180° 違いの 2 つの向きのうち、手先の回転が小さいほうを card_view にする（base_frame からの TF が要る）
        self.declare_parameter('view_auto_flip', True)
        # 紙がロボット向きとみなす幅（読む向きの上が、ロボットの正面から ± この角度以内）[deg]
        self.declare_parameter('toward_robot_tol_deg', 60.0)
        # true: find_field で見つけた欄を base_frame から見た位置で覚え、紙が見えなくなっても TF を出し続ける
        self.declare_parameter('hold_target', False)
        self.declare_parameter('hold_timeout', 300.0)           # 覚えた欄を忘れるまでの時間 [s]

        self.card_frame = self.get_parameter('card_frame').value
        self.center_frame = self.get_parameter('center_frame').value
        self.view_frame = self.get_parameter('view_frame').value
        # card_view の座標で見ると、手先が原点の真上にあるとき、カメラは (取り付けの y, 取り付けの x) にある
        # （follow_marker の approach_yaw が -90° のとき）。その逆だけずらすと、カメラが紙の中心の真上に来る
        mount_x, mount_y = (float(v) for v in self.get_parameter('camera_offset').value)
        a, b = -mount_y, -mount_x
        # 向きの候補 2 つ（view_yaw_deg と、そこから 180° 回したもの）。[0] が既定
        self.view_yaw_deg = float(self.get_parameter('view_yaw_deg').value)
        self.view_options = []
        for extra in (0.0, 180.0):
            yaw = math.radians(self.view_yaw_deg + extra)
            xy = (a * math.cos(yaw) - b * math.sin(yaw), a * math.sin(yaw) + b * math.cos(yaw))
            self.view_options.append((xy, (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))))   # (位置, (x, y, z, w))
        self.view_auto_flip = bool(self.get_parameter('view_auto_flip').value)
        self.view_side = 0
        self.target_frame = self.get_parameter('target_frame').value
        manual = list(self.get_parameter('stamp_point_mm').value)
        self.manual_point = manual if any(v != 0.0 for v in manual) else None
        self.scale = float(self.get_parameter('print_scale').value)
        if not 0.5 < self.scale < 1.5:
            raise ValueError(f'print_scale が {self.scale} です。0.95 のような倍率を渡してください')
        if self.scale != 1.0:
            self.get_logger().info(
                f'印刷の倍率 {self.scale}: マーカーの一辺 {MARKER_MM * self.scale:.1f} mm として計算します')

        self.bridge = CvBridge()
        self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        ref = marker_corners_mm()
        self.ref_mm = ref
        # solvePnP 用の 3 次元の点（card 座標系、実際の大きさの m）。ID 1〜4 の順に 4 角ずつ
        self.object_points = np.concatenate(
            [np.hstack([ref[i] * self.scale / 1000.0, np.zeros((4, 1), np.float32)])
             for i in MARKER_IDS])

        self.camera_matrix = None
        self.dist_coeffs = None
        self.tf_broadcaster = TransformBroadcaster(self)

        self.prev_pts = None
        self.still_since = None
        self.last_seen = None
        self.field_mm = None        # 見つけた押印欄（台紙の向き、mm）
        self.searching = False      # Claude に問い合わせ中
        self.client = None
        if self.manual_point is None:
            if anthropic is None:
                raise RuntimeError('anthropic が入っていません。stamp_point_mm を渡すか、仮想環境を有効にしてください')
            self.client = anthropic.Anthropic()

        self.auto_find = bool(self.get_parameter('auto_find').value)
        self.base_frame = self.get_parameter('base_frame').value
        self.toward_tol = float(self.get_parameter('toward_robot_tol_deg').value)
        self.toward = False
        self.hold_target = bool(self.get_parameter('hold_target').value)
        if self.hold_target and self.auto_find:
            self.get_logger().warn('hold_target は find_field で探したときだけ働きます（auto_find:=true では使いません）')
            self.hold_target = False
        self.hold_timeout = float(self.get_parameter('hold_timeout').value)
        self.held = None            # (覚えた時刻, x, y, z)。base_frame から見た欄の位置 [m]
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        # find_field 用に、最新の画像とカードの角と「止まっているか」を覚えておく
        self.lock = threading.Lock()
        self.latest = None   # (時刻, 画像, 16 角, 止まっているか)

        group = ReentrantCallbackGroup()
        self.create_subscription(
            CameraInfo, self.get_parameter('camera_info_topic').value, self.on_camera_info, 10,
            callback_group=group)
        self.create_subscription(
            Image, self.get_parameter('image_topic').value, self.on_image, 10, callback_group=group)
        self.visible_pub = self.create_publisher(Bool, 'bt/card_visible', 10)
        self.toward_pub = self.create_publisher(Bool, 'bt/card_toward_robot', 10)
        self.top_pub = self.create_publisher(Float64, 'bt/card_top_deg', 10)
        self.create_timer(0.5, self.publish_visible, callback_group=group)
        self.create_timer(0.1, self.publish_held, callback_group=group)
        self.find_server = ActionServer(
            self, FindField, 'find_field', self.on_find_field,
            cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=group)
        mode = f'手動で {self.manual_point} mm' if self.manual_point else 'Claude で探す'
        when = 'カードが止まったら自動で' if self.auto_find else 'find_field で呼ばれたら'
        self.get_logger().info(f'カードを待っています（押印欄: {mode}、{when}）')

    def publish_visible(self):
        seen = self.last_seen is not None and time.monotonic() - self.last_seen < VISIBLE_SEC
        self.visible_pub.publish(Bool(data=seen))
        # 紙の天地。見えていない間は「ロボット向きではない」にする
        angle = self.card_top_deg() if seen else None
        if angle is None:
            self.toward = False
        else:
            # 境目でばたつかないよう、いったんロボット向きになったら 10° 余分に回るまで保つ
            self.toward = abs(angle) <= self.toward_tol + (10.0 if self.toward else 0.0)
            self.top_pub.publish(Float64(data=angle))
        self.toward_pub.publish(Bool(data=self.toward))

    def card_top_deg(self):
        """紙の「読む向きの上」が、ロボットの正面（base_frame の +x）から何度回っているか [deg]。
        0 ならロボットから見て文字が正しい向き、±180 なら向かいの人から見て正しい向き。
        base_frame からカメラまでの TF が無ければ None。"""
        try:
            t = self.tf_buffer.lookup_transform(self.base_frame, self.card_frame, Time())
        except TransformException:
            return None
        # 読む向きの上 = 台紙の右向き = card の x 軸。base_frame での向きを、水平面に落として角度にする
        top = rotate_vector(t.transform.rotation, (1.0, 0.0, 0.0))
        return math.degrees(math.atan2(top[1], top[0]))

    def choose_view_side(self):
        """card_view の 2 つの向きのうち、正対したときの手先の回転が小さいほうの番号を返す。
        正対したときの手先の向き（base_frame の z まわり）は、紙の向き + card_view の回転 + 90°
        （follow_marker の approach_yaw が既定の -90° のとき。机上で確かめた関係）。"""
        if not self.view_auto_flip:
            return 0
        top = self.card_top_deg()
        if top is None:
            return self.view_side

        def hand_turn(side):
            deg = top + self.view_yaw_deg + 180.0 * side + 90.0
            return abs(math.degrees(math.atan2(math.sin(math.radians(deg)), math.cos(math.radians(deg)))))

        other = 1 - self.view_side
        # 境目（紙が横向き）でばたつかないよう、15° 以上小さくなるときだけ切り替える
        if hand_turn(other) + 15.0 < hand_turn(self.view_side):
            self.view_side = other
            self.get_logger().info(f'card_view の向きを切り替えました（紙の向き {top:+.0f}°）')
        return self.view_side

    def publish_held(self):
        """覚えた欄を、base_frame の子の TF として出し続ける（hold_target のとき）。"""
        held = self.held
        if held is None:
            return
        if time.monotonic() - held[0] > self.hold_timeout:
            self.get_logger().info('覚えていた押印欄を忘れます（hold_timeout）')
            self.held = None
            return
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = self.base_frame
        t.child_frame_id = self.target_frame
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = held[1:4]
        t.transform.rotation.w = 1.0
        self.tf_broadcaster.sendTransform(t)

    def field_in_base(self, x_mm, y_mm, samples=5):
        """台紙の上の点 (x_mm, y_mm) を、base_frame から見た位置 [m] にする。
        新しい画像 samples 枚ぶんを平均する。TF が取れなければ None。"""
        offset = (x_mm * self.scale / 1000.0, y_mm * self.scale / 1000.0, 0.0)
        points, last_stamp = [], None
        end = time.monotonic() + 3.0
        while len(points) < samples and time.monotonic() < end:
            try:
                t = self.tf_buffer.lookup_transform(self.base_frame, self.card_frame, Time())
                stamp = (t.header.stamp.sec, t.header.stamp.nanosec)
                if stamp != last_stamp:
                    last_stamp = stamp
                    p = t.transform.translation
                    r = rotate_vector(t.transform.rotation, offset)
                    points.append((p.x + r[0], p.y + r[1], p.z + r[2]))
            except TransformException:
                pass
            time.sleep(0.05)
        if not points:
            return None
        return tuple(float(np.mean([p[i] for p in points])) for i in range(3))

    def on_camera_info(self, msg):
        if self.camera_matrix is None:
            self.get_logger().info(f'カメラの情報を受け取りました（座標系 {msg.header.frame_id}）')
        self.camera_matrix = np.array(msg.k, np.float64).reshape(3, 3)
        self.dist_coeffs = np.array(msg.d, np.float64)

    def on_image(self, msg):
        if self.camera_matrix is None:
            return   # カメラの情報（焦点距離など）が来るまでは位置を計算できない
        image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = cv2.aruco.detectMarkers(gray, self.dictionary)
        now = time.monotonic()

        if ids is None or sorted(set(int(i) for i in ids.flatten()) & set(MARKER_IDS)) != MARKER_IDS:
            self.prev_pts = None
            self.still_since = None
            if self.field_mm is not None and self.last_seen and now - self.last_seen > LOST_SEC:
                self.get_logger().info('カードが見えなくなったので、押印欄を忘れます')
                self.field_mm = None
            return
        self.last_seen = now

        # ID 1〜4 の順に、4 角ずつ並べる（同じ ID が 2 つ見えたら最初の 1 つ）
        by_id = {}
        for c, i in zip(corners, ids.flatten()):
            by_id.setdefault(int(i), c.reshape(4, 2))
        image_points = np.concatenate([by_id[i] for i in MARKER_IDS]).astype(np.float64)

        # --- カードの位置と向き（カメラの座標系） ---
        ok, rvec, tvec = cv2.solvePnP(self.object_points, image_points,
                                      self.camera_matrix, self.dist_coeffs,
                                      flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok:
            return
        self.publish_card(msg.header, rvec, tvec)

        # --- 止まったかどうか ---
        if self.prev_pts is not None and np.abs(image_points - self.prev_pts).max() <= STILL_PX:
            if self.still_since is None:
                self.still_since = now
        else:
            self.still_since = None
        self.prev_pts = image_points
        still = self.still_since is not None and now - self.still_since >= STILL_SEC
        with self.lock:
            self.latest = (now, image, image_points, still)

        if not self.auto_find or self.field_mm is not None or self.searching or not still:
            return

        if self.manual_point is not None:
            self.set_field(self.manual_point, '手動で指定')
            return
        # Claude の返事を待つ間も TF を出し続けられるよう、別スレッドで問い合わせる
        self.searching = True
        warped = self.rectify(image, image_points)
        threading.Thread(target=self.find_field_with_claude, args=(warped,), daemon=True).start()

    def publish_card(self, header, rvec, tvec):
        rot, _ = cv2.Rodrigues(rvec)
        qx, qy, qz, qw = rotation_matrix_to_quaternion(rot)
        t = TransformStamped()
        t.header.stamp = header.stamp
        t.header.frame_id = self.get_parameter('camera_frame_override').value or header.frame_id
        t.child_frame_id = self.card_frame
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = \
            (float(v) for v in tvec.flatten())
        t.transform.rotation.x, t.transform.rotation.y = float(qx), float(qy)
        t.transform.rotation.z, t.transform.rotation.w = float(qz), float(qw)
        transforms = [t]
        if self.center_frame:
            c = TransformStamped()
            c.header.stamp = header.stamp
            c.header.frame_id = self.card_frame
            c.child_frame_id = self.center_frame
            c.transform.translation.x = SHEET_W / 2 * self.scale / 1000.0
            c.transform.translation.y = SHEET_H / 2 * self.scale / 1000.0
            c.transform.rotation.x = 1.0    # x 軸まわりに 180°（y と z を裏返す）
            c.transform.rotation.w = 0.0
            transforms.append(c)
            if self.view_frame:
                v = TransformStamped()
                v.header.stamp = header.stamp
                v.header.frame_id = self.center_frame
                v.child_frame_id = self.view_frame
                xy, quat = self.view_options[self.choose_view_side()]
                v.transform.translation.x, v.transform.translation.y = xy
                (v.transform.rotation.x, v.transform.rotation.y,
                 v.transform.rotation.z, v.transform.rotation.w) = quat
                transforms.append(v)
        if self.field_mm is not None and not self.hold_target:
            # 押印欄はカードに貼り付いているので、card からの位置は変わらない。
            # card と同じ時刻で出すことで、カードが見えている間だけ target_0 が新しくなる
            f = TransformStamped()
            f.header.stamp = header.stamp
            f.header.frame_id = self.card_frame
            f.child_frame_id = self.target_frame
            f.transform.translation.x = self.field_mm[0] * self.scale / 1000.0
            f.transform.translation.y = self.field_mm[1] * self.scale / 1000.0
            f.transform.rotation.w = 1.0
            transforms.append(f)
        self.tf_broadcaster.sendTransform(transforms)

    def rectify(self, image, image_points):
        """真上から見た、読む向き（台紙の右端が上）の画像にする。1 mm = PX_PER_MM px。"""
        dst = np.concatenate([self.ref_mm[i] * PX_PER_MM for i in MARKER_IDS])
        h, _ = cv2.findHomography(image_points.astype(np.float32), dst)
        size = (int(SHEET_W * PX_PER_MM), int(SHEET_H * PX_PER_MM))
        warped = cv2.warpPerspective(image, h, size)
        return cv2.rotate(warped, cv2.ROTATE_90_COUNTERCLOCKWISE)

    def ask_claude(self, warped, field_type='stamp'):
        """補正した画像を Claude に見せて欄を探す。
        見つかれば (x_mm, y_mm, label)（台紙の向きの mm）、無ければ None。失敗したら例外。"""
        ok, jpg = cv2.imencode('.jpg', warped, [cv2.IMWRITE_JPEG_QUALITY, 90])
        data = base64.standard_b64encode(jpg.tobytes()).decode('utf-8')
        h, w = warped.shape[:2]
        t0 = time.monotonic()
        # 安全上の理由で断られたときは、別のモデルが自動で答え直す（fallbacks）
        response = self.client.beta.messages.parse(
            model=MODEL,
            max_tokens=16000,
            betas=['server-side-fallback-2026-07-01'],
            fallbacks='default',
            system=PROMPTS[field_type],
            messages=[{
                'role': 'user',
                'content': [
                    {'type': 'image', 'source': {'type': 'base64', 'media_type': 'image/jpeg', 'data': data}},
                    {'type': 'text', 'text': f'The image is {w} x {h} pixels. {QUESTIONS[field_type]}'},
                ],
            }],
            output_format=StampField,
        )
        dt = time.monotonic() - t0
        if response.stop_reason == 'refusal':
            raise RuntimeError('Claude が回答を断りました')
        field = response.parsed_output
        self.get_logger().info(
            f'Claude の返事（{dt:.1f} 秒）: found={field.found} '
            f'({field.center_x:.0f}, {field.center_y:.0f}) px「{field.label}」 {field.reason}')
        if not field.found:
            return None
        # 読む向きの画像の px → 台紙の向きの mm（rectify で左に 90° 回したのを戻す）
        return SHEET_W - field.center_y / PX_PER_MM, field.center_x / PX_PER_MM, field.label

    def find_field_with_claude(self, warped):
        try:
            found = self.ask_claude(warped)
            if found is None:
                self.get_logger().warn('押印欄が見つかりませんでした')
                return
            self.set_field(found[:2], f'Claude「{found[2]}」')
        except Exception as e:  # noqa: BLE001  通信の失敗などでノードを止めない
            self.get_logger().error(f'Claude への問い合わせに失敗しました: {e}')
        finally:
            self.searching = False

    def set_field(self, point_mm, how):
        """欄の位置を覚えて、以降 target_frame の TF を出す。カードの外なら使わずに False。"""
        x_mm, y_mm = float(point_mm[0]), float(point_mm[1])
        if not (0 <= x_mm <= SHEET_W and 0 <= y_mm <= SHEET_H):
            self.get_logger().warn(f'押印欄 ({x_mm:.1f}, {y_mm:.1f}) mm がカードの外なので使いません')
            return False
        self.field_mm = (x_mm, y_mm)
        self.get_logger().info(
            f'押印欄を {self.target_frame} として出します: 台紙の左上から ({x_mm:.1f}, {y_mm:.1f}) mm（{how}）')
        return True

    # ---- アクション find_field（2026 Jubilant） -----------------------------------
    def on_find_field(self, goal_handle):
        """カードが止まって見えるまで待ち、Claude で欄を探して target_frame の TF を出す。"""
        goal = goal_handle.request
        result = FindField.Result()
        field_type = goal.field_type or 'stamp'

        def feedback(state):
            fb = FindField.Feedback()
            fb.state = state
            goal_handle.publish_feedback(fb)

        def abort(message):
            self.get_logger().warn(f'find_field: {message}')
            result.message = message
            goal_handle.abort()
            return result

        if field_type not in PROMPTS:
            return abort(f'field_type は {list(PROMPTS)} のどれか（"{field_type}" は知らない）')
        if self.searching:
            return abort('自動の探索が Claude に問い合わせ中です')

        self.held = None   # 前に覚えた欄は、探し直す時点で忘れる
        # --- 1. カードが止まって見えるまで待つ ---
        feedback('waiting_for_card')
        deadline = time.monotonic() + goal.timeout if goal.timeout > 0 else None
        start = time.monotonic()
        while True:
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                return result
            if deadline is not None and time.monotonic() > deadline:
                return abort('カードが止まって見えません（ArUco の ID 1〜4 と camera_info を確認）')
            with self.lock:
                latest = self.latest
            # 呼ばれた後の画像で、止まっていると判定されたものを使う
            if latest is not None and latest[0] > start and latest[3]:
                break
            time.sleep(0.05)
        _, image, image_points, _ = latest

        # --- 2. 欄を決める（手動の位置があればそれ、無ければ Claude） ---
        if self.manual_point is not None:
            found = (self.manual_point[0], self.manual_point[1], '手動で指定')
        else:
            feedback('asking_claude')
            box = {}

            def work():
                try:
                    box['found'] = self.ask_claude(self.rectify(image, image_points), field_type)
                except Exception as e:  # noqa: BLE001
                    box['error'] = e

            worker = threading.Thread(target=work, daemon=True)
            worker.start()
            while worker.is_alive():
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()   # Claude への問い合わせは止められないので、返事は捨てる
                    return result
                time.sleep(0.1)
            if 'error' in box:
                return abort(f'Claude への問い合わせに失敗しました: {box["error"]}')
            found = box['found']
            if found is None:
                return abort('欄が見つかりませんでした' if field_type == 'stamp' else '署名欄が見つかりませんでした')
        if not self.set_field(found[:2], found[2]):
            return abort(f'欄 ({found[0]:.1f}, {found[1]:.1f}) mm がカードの外です')

        # --- 3. 結果。base_frame から見た位置は、TF が届くまで少し待って読む ---
        result.target_frame = self.target_frame
        result.x_mm, result.y_mm = float(found[0]), float(found[1])
        result.label = found[2]
        if self.hold_target:
            # 紙を動かさない前提で、base_frame から見た位置を覚える。以降は紙が見えなくても TF を出し続ける
            feedback('measuring')
            point = self.field_in_base(found[0], found[1])
            if point is None:
                self.field_mm = None
                return abort(f'{self.base_frame} から見た欄の位置が取れません（カメラまでの TF があるか確認）')
            self.held = (time.monotonic(), *point)
            result.position.x, result.position.y, result.position.z = point
            self.get_logger().info(
                f'押印欄を {self.base_frame} から見た位置で覚えました: '
                f'({point[0]:.3f}, {point[1]:.3f}, {point[2]:.3f}) m')
        else:
            for _ in range(20):
                try:
                    t = self.tf_buffer.lookup_transform(self.base_frame, self.target_frame, Time())
                    p = t.transform.translation
                    result.position.x, result.position.y, result.position.z = p.x, p.y, p.z
                    break
                except TransformException:
                    time.sleep(0.05)
            else:
                self.get_logger().info(
                    f'{self.base_frame} → {self.target_frame} の TF が無いので、position は 0 のまま返します')
        result.message = f'{result.label}（{result.x_mm:.1f}, {result.y_mm:.1f} mm）'
        goal_handle.succeed()
        return result


def main():
    rclpy.init()
    node = CardTargetPublisher()
    # find_field の実行中も画像を受け取り続けるため、複数スレッドで回す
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
