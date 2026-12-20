# crane_x7_stamp（ROS 2 Jazzy 版）

ロボット設計製作論 2026 チーム Jubilant の、CRANE-X7 で紙にはんこを押すパッケージです。
2024 年度 P班の [ken222d/crane_x7_stamp](https://github.com/ken222d/crane_x7_stamp)（Apache License 2.0）を土台に、ROS 2 Jazzy で動くようにし、
紙の押印欄を自分で探して押すところまでを足しました。元の README は下にそのまま残しています。

## 過去の班から変えたこと

| | 2024 年度 P班（土台） | このリポジトリ |
|---|---|---|
| ROS | ROS 2 Humble | ROS 2 Jazzy |
| 押す位置 | 決めた座標（ノードの中に書くか、別のノードから渡す） | 四隅に ArUco マーカーを印刷した紙をカメラで見て、押印欄を Claude で探す |
| 紙の向き | ― | ArUco の ID で紙の天地を見分け、ロボット向きに置かれたときだけ始める |
| 押す高さ | 決めた高さまで下ろす | 紙に当たるまで下ろし、当たったら止めて押し込む（紙の高さが少し違っても合う） |
| はんこ | 人が手に持たせる | 机の置き場から自分で取り、押したあと戻す |
| 呼び方 | launch を起動すると 1 回押す | アクションと、チームの BT（ビヘイビアツリー）から呼ぶスキル |

## いまの状態（2026-12-20）

| できること | 確かめた範囲 |
|---|---|
| 当たるまで下ろして押す（`press_stamp`、`press_style:=contact`） | 実機で、机の上の紙にくっきり押せた（2026-12-07） |
| 紙の押印欄を Claude で探して、そこに押す（`find_stamp_field` → `stamp_card`） | 実機で 1 回通った（2026-12-19）。腕が垂れて手が傾くぶんを直す変更（ブランチ `fix/hand-tilt-comp`。main にはまだ入れていない）を使った |
| はんこを置き場から取る・戻す（`take_stamp`・`return_stamp`） | モックの腕で確認（2026-12-14）。実機では、サーバを使わない手動の手順で、置き場に置く・取るを確かめたところまで |
| 正対 → 読む → 読み上げる → 押す の 1 周（`trees/read_and_stamp.xml`） | モックの腕・本物の Claude と VOICEVOX・本物のアームのスキル・仮想のカメラで確認（2026-12-14）。実機ではまだ |

残っていること：

- 実機で、置き場から取る → 押す → 戻す を続けて通す
- 実機で、アームを紙に正対させるスキル（aruco_follower の `follow_marker`）と組み合わせて 1 周通す
- 印面の横ずれ（`tip_x`・`tip_y`）を、実際に押した位置から合わせる
- `fix/hand-tilt-comp` の変更を main に入れる

チーム全体の動かし方は [robodesign2026_jubilant](https://github.com/2026-robodesign-jubilant/robodesign2026_jubilant) の README にあります。

## Jazzy 移植で変えたこと

- C++ の版を 14 から 17 に変更（Jazzy の MoveIt 2 が必要とするため）
- `CMakeLists.txt` に `angles` と `tf2_ros` の `find_package` を追加、`package.xml` に `tf2_ros` を追加
- 使っていない `realsense2_camera` の依存を削除
- launch ファイル 3 本を、rt-net の `crane_x7_examples`（jazzy）と同じく `MoveItConfigsBuilder` で MoveIt の設定を渡す形に変更

## 動作環境

- Ubuntu 24.04 / ROS 2 Jazzy
- [rt-net/crane_x7_ros](https://github.com/rt-net/crane_x7_ros) と [rt-net/crane_x7_description](https://github.com/rt-net/crane_x7_description) の `jazzy` ブランチ

```bash
mkdir -p ~/ros2/stamp_ws/src && cd ~/ros2/stamp_ws/src
git clone -b jazzy https://github.com/rt-net/crane_x7_ros.git
git clone -b jazzy https://github.com/rt-net/crane_x7_description.git
git clone https://github.com/2026-robodesign-jubilant/stamp.git crane_x7_stamp
cd ~/ros2/stamp_ws
source /opt/ros/jazzy/setup.bash
rosdep install -r -y -i --from-paths src --rosdistro jazzy
colcon build --symlink-install
```

チームの BT から呼ぶスキル（下の「チームの BT から呼ぶ」）も試すときは、`git clone` の 2 行の代わりに、
[`stamp.repos`](stamp.repos) でチームと同じコミットの crane_x7 と `manipulator_BehaviorTreeController` を取り込みます。

```bash
cd ~/ros2/stamp_ws/src
git clone https://github.com/2026-robodesign-jubilant/stamp.git crane_x7_stamp
vcs import . < crane_x7_stamp/stamp.repos
```

## Gazebo で固定座標に押しに行く

端末 1:

```bash
cd ~/ros2/stamp_ws && source install/setup.bash
export ROS_DOMAIN_ID=91 GZ_PARTITION=stamp_sim
ros2 launch crane_x7_gazebo crane_x7_with_table.launch.py
```

端末 1 に `You can start planning now!` が出てから、端末 2:

```bash
cd ~/ros2/stamp_ws && source install/setup.bash
export ROS_DOMAIN_ID=91 GZ_PARTITION=stamp_sim
ros2 launch crane_x7_stamp press_the_stamp_tf.launch.py use_sim_time:=true
```

2026-11-16 に確認した結果：印面の真上まで近づき、真下にまっすぐ押し込んで 1 秒止め、真上に戻してからホームに戻ります（Gazebo で 17 回の動きがすべて成功）。`fixed_position_publisher` は止めるまで座標を送り続けるので、終わったら Ctrl+C で止めてください。

## 押し込みの寸法を合わせる

`press_the_stamp_tf` は、はんこの寸法を次のパラメータで受け取ります（単位は m）。起動時に `名前:=値` で変えられます。

| 名前 | 既定値 | 意味 |
|---|---|---|
| `grip_offset` | 0.07 | `crane_x7_gripper_base_link` から、はんこを掴む位置（指の中ほど）までの距離 |
| `stamp_below_grip` | 0.04 | 掴む位置から印面までの高さ（はんこを縦に持つ前提） |
| `paper_z` | 0.0 | 紙の表面の高さ（`base_link` 基準） |
| `press_depth` | 0.003 | 紙の表面よりどれだけ下まで押し込むか |

```bash
ros2 launch crane_x7_stamp press_the_stamp_tf.launch.py stamp_below_grip:=0.05 press_depth:=0.002
```

**実機で初めて動かすときは、`paper_z:=0.05` のように紙より高い位置を指定して、空中で押す動きを確かめてから**本当の高さに下げてください。

## リポジトリの中身

| フォルダ | 内容 |
|---|---|
| `crane_x7_stamp/` | ROS 2 パッケージ。押す動作（`press_the_stamp_tf`・`press_stamp_contact_server.py`・`press_stamp_server`）、カードの押印欄を求めるノード（`card_target_publisher.py`）、チームの BT から呼ぶスキル（`stamp_bt_skills.py`）と木（`trees/`）、launch |
| `stamp_skill_msgs/` | BT などから呼ぶアクションの定義（`FindField`・`PressStamp`・`StampTool`） |
| `tools/` | ROS なしで使う道具（Web カメラのテスト画面、Web カメラを ROS に流すノード） |

## BT などから呼ぶ（stamp_skills.launch.py）

`press_the_stamp_tf` は `target_0` を見つけたら自動で押して終了します。BT（[manipulator_BehaviorTreeController](https://github.com/2026-robodesign-jubilant/manipulator_BehaviorTreeController)）などから「探して」「押して」と呼ぶときは、アクションで動く次の 3 つを使います。

| アクション | 型 | すること |
|---|---|---|
| `find_field` | `stamp_skill_msgs/action/FindField` | カードが止まって見えるまで待ち、Claude で欄（`field_type` が `stamp` なら押印欄、`signature` なら署名欄）を探して `target_0` の TF を出す。`base_link` から見た位置・カード上の mm・欄のラベルを返す |
| `press_stamp` | `stamp_skill_msgs/action/PressStamp` | `target_frame` の位置に、印面の真上 → 紙に当たるまで下ろす → 押し込む → 止める → 持ち上げる → 待機姿勢。目標の位置は動き出す前に 1 回だけ読むので、手先のカメラからカードが見えなくなっても押せる |
| `stamp_tool` | `stamp_skill_msgs/action/StampTool` | `press_style:=contact` のときだけ。`command` が `take` なら はんこを置き場から取り、`return` なら置き場へ戻して待機姿勢に戻る。`use_stand:=false`（既定）のときは何もせず成功する（下の「はんこ置き場」） |

どれも失敗したら abort し、取り消し（cancel）に応じます。

```bash
# ロボットと MoveIt（実機）。シミュレーションなら crane_x7_gazebo、ロボット無しなら use_mock_components:=true
ros2 launch crane_x7_examples demo.launch.py port_name:=/dev/ttyUSB0
# はんこのスキル（カメラの引数は card_target.launch.py と同じ）
ros2 launch crane_x7_stamp stamp_skills.launch.py image_topic:=/webcam/image_raw camera_info_topic:=/webcam/camera_info
# 呼んでみる
ros2 action send_goal /find_field stamp_skill_msgs/action/FindField "{field_type: stamp, timeout: 10.0}"
ros2 action send_goal /press_stamp stamp_skill_msgs/action/PressStamp "{target_frame: target_0}" --feedback
# カメラ無しで押す動きだけ試す（固定座標の target_0、空中で押す）
ros2 launch crane_x7_stamp stamp_skills.launch.py use_camera:=false use_fixed_target:=true paper_z:=0.05
```

### 押し方（press_style）

`press_stamp` のサーバは 2 つあり、`stamp_skills.launch.py` の `press_style` で選びます。

| `press_style` | サーバ | 押し方 |
|---|---|---|
| `contact`（既定） | `press_stamp_contact_server.py` | 手を真下に向け、はんこを指と同じ向き（ペン持ち）に握る。**紙に当たるまで下ろし**、当たったら止めて、決めた量だけ押し込む。紙の高さが少し違っても合う |
| `fixed` | `press_stamp_server` | 指を水平にして、決めた深さ（`press_depth`）まで下ろす（旧版） |

`contact` の流れ：握り直す → 手を真下に向けた姿勢 → 印面を欄の真上へ（重さで腕が垂れるぶんを TF で確かめて直す）→ 毎秒 20 mm で下ろす → 肩と手首の力（effort）の変化で当たりを検出して止める → 指令を 8 mm 下げて押し込む → 1 秒待つ → 持ち上げる → 待機姿勢 → 握りを少し緩める。

| 名前 | 既定値 | 意味 |
|---|---|---|
| `tip_length` | 0.098 | `crane_x7_gripper_base_link` から印面までの距離 [m] |
| `tip_x`、`tip_y` | 0.0 | 印面の中心の横ずれ [m]（`crane_x7_gripper_base_link` の x・y）。実際に押した位置のずれを測って入れる |
| `paper_z` | 0.0 | 紙の表面の高さ [m]（`base_link` 基準） |
| `hover_height` | 0.05 | 下ろし始める前に印面を止める、紙からの高さ [m] |
| `press_speed` | 0.02 | 下ろす速さ [m/s] |
| `overpush` | 0.008 | 当たってから指令をさらに下げる距離 [m]（押す強さ） |
| `grip_effort` | 1.2 | 押す前に握り直す力 [N·m] |
| `use_gripper` | true | 押す前に握り直すか（モックの腕では false） |
| `correct_xy` | true | 重さによる位置のずれを TF で確かめて直すか |
| `init_pose` | [0, 85, 0, -154, 0, -50, 90] | 押し終わったとき・はんこを戻したときに戻る待機姿勢（関節角 7 つ [deg]） |
| `fake_contact_sec` | 0.0 | 試験用。この秒数で当たったことにする（力が出ないモックの腕で試すとき） |

2026-12-07 に実機で、この押し方（当たるまで下ろす → 8 mm 押し込む → 1 秒）で机の上の紙にくっきり押せることを確認しました（サーバにまとめる前のスクリプトで）。サーバにまとめた版は、2026-12-14 にモックの腕（`use_gripper:=false fake_contact_sec:=1.5`）で 最後まで成功・寄せている途中の取り消し・目標の TF が無いときの abort を確認しています。

### はんこ置き場（`use_stand`）

はんこを腕に持たせたままにせず、置き場から取って、押したあと戻すときに使います（`use_stand:=true`）。紙を読む間は はんこを持たないので、カメラの前が空きます。

- 置き場は「`stand_pose` の姿勢にしたときの手の真下」の机の上です（台は使わず、机に印を付けておきます）。既定の `stand_pose` は、押す前の姿勢を根元で 60° 左へ回したもので、ロボットの左前、`base_link` から見て (0.12, 0.21) m のあたり（根元から約 25 cm）になります。押すときと腕の形が同じなので、重さによる腕の垂れ方も同じです。はんこは印面を下にして、まっすぐ立てておきます。
- `return`：置き場の上へ → 机に当たるまでまっすぐ下ろす（押すときと同じ判定、速さは `press_speed`）→ 指を開く（`stand_open_deg`）→ 持ち上げる → 待機姿勢。机に着いたときの手首の高さを覚えます。
- `take`：置き場の上へ → 指を開く → まっすぐ下ろし、手首の実際の高さが握る高さ（前の `return` で覚えた高さ。無ければ `stand_tip_z` + `tip_length`）に届いたら止める → 握る（`stand_close_deg` まで閉じてから、`grip_effort` の力になるまで 1° ずつ）→ 置き場の上まで持ち上げる。下ろす途中で何かに当たったら、握らずに持ち上げて失敗にします。
- 途中で失敗しても取り消されても、置き場の上までは持ち上げます。
- **はじめに置き場の印を付けるとき**：はんこを手に持たせてから `return` を呼ぶと、はんこが机に置かれるので、その位置に印を付けます。`return` は はんこを机に軽く押し当てるので、置き場にはインクが付きます（紙かテープを貼っておく）。

| パラメータ | 既定 | 意味 |
|---|---|---|
| `use_stand` | false | false なら `take`・`return` は何もせず成功する（はんこは人が持たせたまま） |
| `stand_pose` | [60, -4, 0, -109, 0, -66, 90] | 置き場の真上の姿勢（関節角 7 つ [deg]、指が真下） |
| `stand_tip_z` | 0.0 | 置き場に立てたはんこの印面の高さ [m]（`base_link` 基準。机に直に立てるなら 0） |
| `stand_open_deg` | 30.0 | はんこをまたぐときの指の開き [deg] |
| `stand_close_deg` | 8.0 | 握る前にここまで閉じる [deg]（はんこの太さより少し開いた角度） |
| `stand_speed` | 0.03 | 置き場から持ち上げる速さ [m/s]（下ろす速さは `press_speed`） |

2026-12-14 にモックの腕（`use_gripper:=false`）で確認：`take`・`return` とも 12〜15 秒で成功（`take` は握る高さの 4 mm 上で止まる）、`use_stand:=false` では何もせず成功、知らない `command` は拒否。**実機と、指の開閉・握り直しは未確認です**（机に当たる判定と、腕が垂れたときの握る高さは、実機で確かめます。`stand_close_deg` は はんこの太さに合わせます）。

## チームの BT から呼ぶ（RunSkill）

チームの BT（[manipulator_BehaviorTreeController](https://github.com/2026-robodesign-jubilant/manipulator_BehaviorTreeController) の `bt_executor`）のスキルは、引数なしの `RunSkill` アクション 1 種類です。`stamp_skills.launch.py` は `stamp_bt_skills.py` も起動し（`bt_skills:=false` で止められる）、上のアクションを、パラメータで決めた引数で呼ぶスキルにします。木からは `<RunSkill action_name="スキル名"/>` で呼びます。

| スキル名 | やること | 木での `resource` | 主なパラメータ |
|---|---|---|---|
| `find_stamp_field` | `find_field` を呼び、カードの押印欄を Claude で探して `target_0` の TF を出させる。欄が無い・カードが止まって見えないときは失敗 | `""`（アームを使わない） | `field_type`（stamp）、`find_timeout`（10.0） |
| `stamp_card` | `press_stamp` を呼び、見つけた欄に押す | 既定（`arm`） | `target_frame`（target_0）、`press_depth`・`velocity_scale`（0 ならサーバの既定値） |
| `take_stamp` | `stamp_tool` の `take` を呼び、はんこを置き場から取る。`use_stand:=false` なら何もせず成功 | 既定（`arm`） | （サーバ側の `use_stand`・`stand_pose` など） |
| `return_stamp` | `stamp_tool` の `return` を呼び、はんこを置き場へ戻して待機姿勢に戻る。`use_stand:=false` なら何もせず成功 | 既定（`arm`） | 同上 |

BT に取り消されたら、呼んでいるアクションも取り消します（押している途中なら、持ち上げてから止まります）。

### チームの構成で起動するとき

チームの launch（robodesign2026_jubilant の `jubilant_bringup`）では、ロボット・move_group・D435 は別に起動してあり、
カメラの TF は URDF（`use_d435:=true`）とカメラのドライバが出します。`stamp_skills.launch.py` には次を渡します。

| 引数 | 値 | 理由 |
|---|---|---|
| `publish_mount` | `false` | カメラの static TF を出さない（同じフレームに親が 2 つになる） |
| `image_topic` | `/camera/color/image_raw` | チームの D435 のカラー画像 |
| `camera_info_topic` | `/camera/color/camera_info` | 同上 |
| `center_frame` | `card_center` 以外（例 `stamp_card_center`） | aruco_follower の `card_tf` も `card_center` を出すため。両方を起動するときは名前を変える |
| `init_pose` | aruco_follower の `watch_pose` と同じ角度（必要なら） | 押し終わったあとに戻る待機姿勢。既定は `[0, 85, 0, -154, 0, -50, 90]` |

`press_style` は `contact`（既定）と `fixed` のどちらか一方だけが起動します。`press_stamp_server` を別に `ros2 run` で起動すると、
アクション `press_stamp` が 2 つになるので、`stamp_skills.launch.py` と同時に起動しないでください。

`card_target_publisher.py` は、BT とアームの側のために次のものも出します。

- **topic `bt/card_visible`**（`std_msgs/Bool`、0.5 秒ごと）：カード（ArUco の ID 1〜4）が見えているか。`bt_executor` の `bool_inputs` に `card_visible` を入れると、木の中で `{card_visible}` として使えます（紙が置かれるのを待つ・取り除かれるのを待つ）。
- **topic `bt/card_toward_robot`**（`std_msgs/Bool`、0.5 秒ごと）：紙がロボット向きか（ロボットから見て文字が正しい向き。± `toward_robot_tol_deg`、既定 60° 以内）。紙が見えていない間は false。`bool_inputs` に `card_toward_robot` を入れると、「紙をロボットに向けたら始める」という合図に使えます。
- **topic `bt/card_top_deg`**（`std_msgs/Float64`）：紙の「読む向きの上」が、ロボットの正面（`base_link` の +x）から何度回っているか。0 がロボット向き、±180 が向かいの人向き、+90 は上がロボットの左。紙が見えていない間は流しません。`float_inputs` に `card_top_deg` を入れると、木の中で角度として使えます。
- **TF `card_center`**：紙の中心。ArUco マーカーと同じ向き（x が台紙の右、y が台紙の上、z が紙の表からカメラ側）。
- **TF `card_view`**：アームを正対させるスキル（aruco_follower の `follow_marker`）の `marker_frame` に渡す点。`follow_marker` は「手先」をマーカーの真上に持っていきますが、カメラは手先から数 cm ずれて付いています。`card_center` にそのまま正対すると、紙が画面の中心から外れ、長い辺が画像の縦に来て、マーカーが 4 つ入りきりません。`card_view` は、`card_center` を面内で 90° 回し（`view_yaw_deg`）、カメラの取り付け位置（`camera_offset`、既定 [0.0325, 0.0445] m）のぶんずらしてあるので、手先をここに正対させると、カメラが紙の中心の真上に来て、紙の長い辺が画像の横になります。紙の長い辺を画像の横にする向きは 180° 違いで 2 つあり、片方は手首を半回転させることになってアームが届きません。`view_auto_flip`（既定 true）は、紙の向きを見て、手先の回転が小さいほうを選びます（画像が上下逆さになることがありますが、読む側は ArUco の ID で向きを直します）。

天地（`bt/card_toward_robot`・`bt/card_top_deg`）と `view_auto_flip` は、ArUco の ID で紙の角を区別して求めています。`base_link` からカメラまでの TF（腕の関節とカメラの取り付け位置）が要ります。

### 押印欄の位置を覚える（`hold_target`）

`stamp_skills.launch.py` は、既定で `hold_target:=true` です。`find_field`（`find_stamp_field`）で見つけた欄を、その時点の `base_link` から見た位置で覚え、`target_0` の TF を `base_link` の子として出し続けます。腕が動いて紙がカメラから外れても（はんこを取りに行く・押す姿勢になる）、覚えた位置に押せます。**見つけたあと紙を動かさない**のが前提です。次に `find_field` が呼ばれるか、`hold_timeout`（既定 300 秒）がたつと忘れます。`hold_target:=false` にすると、紙が見えている間だけ `card` の子として `target_0` を出す、これまでの動きになります。

アームの側は、次の設定で起動します（`follow_marker` の `approach_yaw` は既定の -90° のまま）。

| `arm_skill_server` のパラメータ | 値 | 理由 |
|---|---|---|
| `marker_frame` | `card_view` | 上のとおり |
| `hover_offset` | 0.30 | 0.25 だと、640x480 の D435 では紙の四隅のマーカーが画面の端ぎりぎりになる |

腕のカメラの画像は **1280x720** で流します。640x480 だと、この高さ（紙から約 27 cm）では小さい文字がつぶれて、ocr の `read_card` が読めません（2026-12-14 の机上テスト：640x480 は読めない箇所が 4 つで失敗、1280x720 は 1 つで成功）。

[`crane_x7_stamp/trees/read_and_stamp.xml`](crane_x7_stamp/trees/read_and_stamp.xml) は「紙がロボット向きに置かれるのを待つ → 正対 → 読む → 読み上げる → 押印欄を探す → あれば、はんこを取る → 押す → はんこを戻す → 待機姿勢 → 紙が取り除かれるか向きを戻されるのを待つ」を繰り返す木です（押すのに失敗しても、はんこは戻します）。アームのスキル（aruco_follower の `watch_pose`・`follow_marker`）と OCR のスキル（ocr リポジトリの `read_card`・`speak_card`・`say_<名前>`）も使います。

```bash
# スキルのサーバ（アーム・OCR・はんこ）を起動してから
ros2 launch crane_x7_stamp read_and_stamp_bt.launch.py

# スキルを 1 つだけ試す（Ctrl-C で取り消せる）
ros2 action send_goal /find_stamp_field manipulator_bt_msgs/action/RunSkill "{}" --feedback
ros2 action send_goal /stamp_card manipulator_bt_msgs/action/RunSkill "{}" --feedback
```

2026-12-14 に、この木を `bt_executor` で確認しました。腕はモック（`use_mock_components:=true`、`use_gripper:=false fake_contact_sec:=1.5`）、アームのスキルは代役、Claude と VOICEVOX は本物、カメラは「カードを真上から撮った画像」を流す代役です。

- 紙を待つ → 正対 → 読む（約 8 秒）→ 読み上げる（約 40 秒）→ 押印欄を探す（約 3 秒）→ 「はんこを押します」→ 押す（約 14 秒）→ 「押しました」→ 待機姿勢、まで 1 周
- 紙を取り除いて置き直すと、2 周目に入る
- 読み上げの途中で BT を止めると、スキルが取り消される
- 読むのに失敗したとき（API キーが間違っていた）は、「あれ、どこだっけ」と言って待機姿勢に戻り、紙が置き直されるのを待つ

同じ日に、本物のアームのスキル（aruco_follower の `arm_skill_server`。`marker_frame:=card_view`、`hover_offset:=0.30`）と、モックの腕の手先に付けた「仮想カメラ」（腕の姿勢から見えるはずの画像を 1280x720 で描く）に替えて、次を確認しました。

- 上の 1 周が、本物の `watch_pose`・`follow_marker` で通る（Claude と VOICEVOX は本物。約 88 秒：待機姿勢 3 / 正対 4 / 読む 11 / 読み上げ 46 / 欄を探す 2 / 押す 13 秒）
- 天地：紙が向かいの人向き（180°）の間は始まらず、ロボット向き（0°）に回すと始まる。0°・±45°・+60° で 1 周成功（−60° は境目で、ロボット向きと判定されない）。紙の向きを戻すと、次に向けられるのを待つ
- `view_auto_flip`：紙がロボット向き（0°）のとき、切り替えないと `follow_marker` が失敗し、切り替えると成功する
- `hold_target`：欄を見つけたあと腕が動いて紙が見えなくなっても、覚えた位置（真の位置と 1 mm 以内）に押す
- はんこ置き場（`use_stand:=true`）：欄を探す → はんこを取る → 押す → 戻す、が通る。押すのに失敗させると、はんこを戻してから「あれ、どこだっけ」と言って待機姿勢に戻る（この 2 つと天地の角度ごとの確認は、OCR のスキルを代役にし、押印欄の位置を `stamp_point_mm` で渡した）

わかっている制限：

- 待機姿勢（`watch_pose`）から見える範囲は狭く、紙の長い辺が前後を向いている（ロボット向き・向かいの人向き）とき、紙の中心がロボットから 30 cm だと手前の 2 つのマーカーが画面の下に切れます。35 cm なら 4 つとも入ります。
- 紙が横向き（±90°）で中心が 35 cm のとき、`follow_marker` が失敗することがあります（ロボット向きと判定されない向きなので、上の木では正対しに行きません）。

実機で確かめた範囲は、冒頭の「いまの状態」にまとめています（この木を実機で 1 周通すところは、まだです）。

2026-11-30 にロボット無し（`use_mock_components:=true`）で確認（`press_style:=fixed` のサーバ）：`press_stamp` が最後まで成功・動作中の取り消し・目標の TF が無いときの abort、`find_field` が合成画像で真の位置と 1 mm 以内。

## ArUco カードの押印欄を押す（card_target_publisher）

`card_target_publisher.py` は、四隅に ArUco マーカー（ID 1〜4）を印刷したカード（ocr リポジトリの `test_docs/card/corner0.pdf`）をカメラで見つけ、押印欄の位置を TF の `target_0` として出します。`press_the_stamp_tf` はそれを読んで押しに行きます。

1. 4 つのマーカーの角（16 点）とカードの寸法から、カメラに対するカードの位置・向きを求めて TF `カメラ → card` を出す
2. カードが 1 秒止まったら、真上から見た画像（読む向き、594 × 840 px）を Claude（`claude-opus-5-5`）に 1 回だけ見せて押印欄を探させる
3. 見つかったら TF `card → target_0` も出す。カードが 3 秒見えなくなったら押印欄を忘れる（次のカードでまた探す）

`card` の座標系は、台紙の向きで紙の左上が原点、x が右、y が下（単位 m）です。

```bash
# カメラの取り付け位置（手先 crane_x7_gripper_base_link → カメラの光学座標系）は、マウントが決まったら mount_x などで渡す
# Claude を使う（ANTHROPIC_API_KEY と、anthropic・pydantic>=2・brotli>=1.2 が入った仮想環境が要る）
ros2 launch crane_x7_stamp card_target.launch.py mount_x:=0.03 mount_z:=0.05
# Claude を使わずに試す：押印欄の位置を台紙の左上からの mm で渡す
ros2 launch crane_x7_stamp card_target.launch.py stamp_point_mm:="[135.0, 118.0]"
# 押す側は固定座標を出さずに起動する
ros2 launch crane_x7_stamp press_the_stamp_tf.launch.py use_fixed_target:=false
```

**カードは「実際のサイズ（100%）」で印刷してください。** 縮んだカード（「用紙に合わせる」で 95% になったものなど）を使うときは `print_scale:=0.95` のように倍率を渡します。倍率はマーカー 1 と 2 の外側の端から端まで（PDF では 179 mm）を測って割ると正確です。倍率がずれると、カメラからの距離がその割合でずれます（40 cm 先で 5% なら 2 cm）。押印欄の mm（`stamp_point_mm` や Claude の答え）は、縮んでいても元の PDF の値のままで構いません。

画像は `/camera/camera/color/image_raw`、カメラの情報（焦点距離など）は `/camera/camera/color/camera_info` を読みます。別のカメラに替えるときは `image_topic`・`camera_info_topic`・`camera_frame` を変えてください。Web カメラなど `camera_info` を出さないカメラは、先にキャリブレーションが必要です。

### Web カメラを ROS で使う（webcam_publisher）

usb_cam は手元の USB Web カメラで `Unable to start stream` になって使えなかったので、OpenCV でカメラを読んで ROS に流す `tools/webcam_publisher.py` を用意しました。`<名前空間>/image_raw`・`camera_info` を出し、`set_camera_info` でキャリブレーションの結果を `~/.ros/camera_info/hd_webcam.yaml` に保存します（次からは起動時に読み込む）。

```bash
python3 tools/webcam_publisher.py --ros-args -r __ns:=/webcam -p device:=/dev/video2
# キャリブレーション（チェッカーボードは内側の角 8x6。--square は印刷したマスの実寸 m）
ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.025 \
  --ros-args -r image:=/webcam/image_raw -r camera/set_camera_info:=/webcam/set_camera_info
# card_target_publisher につなぐ
ros2 launch crane_x7_stamp card_target.launch.py \
  image_topic:=/webcam/image_raw camera_info_topic:=/webcam/camera_info
```

キャリブレーションでは、ボードを正面だけでなく 30〜45° 傾けた写真を多く入れてください（傾けが足りないと焦点距離が大きく外れる）。

### Web カメラで試す画面（ROS なし）

`tools/card_camera_test.py` は、USB Web カメラの映像を表示し、「撮影して読む」（またはスペースキー）でその瞬間のカードを Claude に見せて、文書の種類・要点と押印欄の位置（カード上の mm・撮った画像の px）を表示します。押印欄のテスト用カードは ocr リポジトリの `test_docs/card/04_receipt.pdf`（正解 78, 110 mm）。

```bash
read -rs ANTHROPIC_API_KEY && export ANTHROPIC_API_KEY
python3 tools/card_camera_test.py --device /dev/video2 --expect 78,110
```

2026-11-16 に合成画像（カメラから 47 cm、斜め・回転あり）で確認した結果：`target_0` の位置は真の値と 1 mm 以内で一致。Claude で探す部分は、そのあと 2026-12-14（机上）と 2026-12-19（実機）に確かめました（冒頭の「いまの状態」）。

---

# crane_x7_stamp
ロボット設計製作論3 P班  
指定された座標にハンコを押すためのパッケージです.

# 環境
- Ubuntu 22.04
- ROS 2 Humble

# セットアップ, ビルド

ROS 2及びCRANE-X7のセットアップ, ビルドの方法に関しては[https://github.com/cit22ros2/crane_x7_simple_examples](https://github.com/cit22ros2/crane_x7_simple_examples)の以下をを確認してください.
- このパッケージを使う前に
  - ROS 2及びCRANE-X7セットアップ
- このパッケージの使い方
  - インストール
  - ビルド

# このパッケージの使い方

## 実行

### 推奨実行手順
1. open_close_handでハンドを開き, ハンコを掴ませる.  
2. press_the_stampもしくはpress_the_stamp_tfでハンコを押す.

### open_close_hand
ハンコを掴ませるためにハンドを5秒間開きます.
- 実機用
```
ros2 run crane_x7_stamp open_close_hand
```
- Gazebo用
```
ros2 run crane_x7_stamp open_close_hand use_sim_time:='true'
```

### press_the_stamp
ノード内で指定した座標にハンコを押します.
- 実機用
```
ros2 launch crane_x7_stamp press_the_stamp.launch.py
```
- Gazebo用
```
ros2 launch crane_x7_stamp press_the_stamp.launch.py use_sim_time:='true'
```

### press_the_stamp_tf
[![YouTubeの動画](https://img.youtube.com/vi/GrYh_InDjL0/0.jpg)](https://youtu.be/GrYh_InDjL0)  
他のノード(fixed_position_publisher)から流れてきた座標の情報をもとにハンコを押します.
- 実機用
```
ros2 launch crane_x7_stamp press_the_stamp_tf.launch.py
```

- Gazebo用
```
ros2 launch crane_x7_stamp press_the_stamp_tf.launch.py use_sim_time:='true'
```

# 注意
- 動作が大きくなることがあるので, 使用時は周囲に十分注意してください.
- マニピュレータ動作終了後, ```Ctrl+C```でプログラムを終了してください.

# 引き継ぎ
## このパッケージに変更を加えたい場合
- 新たな実行ファイルを追加する場合, [CMakeLists.txt](https://github.com/ken222d/crane_x7_stamp/blob/main/CMakeLists.txt)を編集してください.
## srcファイルの説明
- fixed_position_publisher.cpp
  - 座標を送信します.
- open_close_hand.cpp
  - ハンドを5秒間開き, その後閉じます.
- press_the_stamp.cpp
  - このノード(プログラム)内で指定した座標にハンコを押します.
- press_the_stamp_tf.cpp
  - 他のノード(プログラム)内で指定した座標にハンコを押します.
  - カメラで検出した座標にハンコを押したい場合などはこちらを利用してください.
## やり残したこと
- RealSenseを用いて色検出を行いハンコを押す.
- キーボードで入力した座標にハンコを押す.
- 無駄な移動経路の削減.
- YOLOでハンコを検出し掴む.

# ライセンス
- このパッケージはApache License 2.0のもとに, [crane_x7_simple_examples](https://github.com/cit22ros2/crane_x7_simple_examples)の一部を改変して利用しています.
  - 以下のファイルを改変し, 新規ファイルを作成しました.
    - color_detection.cppをもとに, fixed_position_publisher.cpp
    - pick_and_move.cppをもとに, press_the_stamp.cppおよびopen_close_hand.cpp
    - pick_and_move_tf.cppをもとに, press_the_stamp_tf.cpp
    - camera_picking.launch.pyをもとに, press_the_stamp_tf.launch.py
    - pick_and_move.launch.pyをもとに, press_the_stamp.launch.py
  - また, その他のファイルについても, 微小な変更を行いました.
- このパッケージはApache License 2.0に基づき公開されています.  
- ライセンスの全文は[LICENSE](https://github.com/ken222d/crane_x7_stamp/blob/main/LICENSE)から確認できます.
