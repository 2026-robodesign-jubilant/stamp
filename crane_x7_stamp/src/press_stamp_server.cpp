// Copyright 2026 Team Jubilant
// SPDX-License-Identifier: Apache 2.0
//
// press_stamp_server — はんこを押す動作を、BT などから呼べるアクション（press_stamp）にしたノード。
//
// press_the_stamp_tf（P班のノードを移植・改変したもの）は、target_0 を見つけたら勝手に押して終了する。
// こちらは呼ばれたときだけ、goal の target_frame の位置に押し、終わったら結果を返して待ち続ける。
// 押す動き（真下にまっすぐ押す → 止める → 真上に戻す）は press_the_stamp_tf と同じ。
// 印面の真上へは、P班の 4 段階ではなく 1 回の計画で近づく（実機で手首が肩に触れる判定になったため）。
//
// アクション: press_stamp（stamp_skill_msgs/action/PressStamp）
//   - 失敗したら abort（目標の TF が無い・届かない・直線で押せない）
//   - 取り消し（cancel）に応じる。押し込んでいる途中なら、持ち上げてから止まる
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "angles/angles.h"
#include "geometry_msgs/msg/pose.hpp"
#include "moveit/move_group_interface/move_group_interface.h"
#include "moveit_msgs/msg/robot_trajectory.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "stamp_skill_msgs/action/press_stamp.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/exceptions.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"

using namespace std::chrono_literals;
using MoveGroupInterface = moveit::planning_interface::MoveGroupInterface;
using PressStamp = stamp_skill_msgs::action::PressStamp;
using GoalHandle = rclcpp_action::ServerGoalHandle<PressStamp>;

class PressStampServer : public rclcpp::Node
{
public:
  explicit PressStampServer(rclcpp::Node::SharedPtr move_group_node)
  : Node("press_stamp_server")
  {
    move_group_arm_ = std::make_shared<MoveGroupInterface>(move_group_node, "arm");
    move_group_arm_->setMaxVelocityScalingFactor(0.6);
    move_group_arm_->setMaxAccelerationScalingFactor(0.6);

    // 押し込みのパラメータ（単位は m・秒）。意味は press_the_stamp_tf と同じ
    base_frame_ = declare_parameter("base_frame", "base_link");
    grip_offset_ = declare_parameter("grip_offset", 0.07);  // gripper_base_link から、はんこを掴む位置までの距離（手先の向きに沿って）
    stamp_below_grip_ = declare_parameter("stamp_below_grip", 0.04);  // 掴む位置から印面までの高さ（はんこを縦に持つ前提）
    paper_z_ = declare_parameter("paper_z", 0.0);  // 紙の表面の高さ（base_frame 基準）
    hover_height_ = declare_parameter("hover_height", 0.05);  // 押す前に印面を止めておく、紙からの高さ
    press_depth_ = declare_parameter("press_depth", 0.003);  // 紙の表面よりどれだけ下まで押し込むか
    press_hold_sec_ = declare_parameter("press_hold_sec", 1.0);  // 押し込んだまま止める時間
    press_speed_scale_ = declare_parameter("press_speed_scale", 0.1);  // 押し込み・持ち上げの速さ
    // 目標の TF がこれより古ければ「見えていない」として押さない [s]
    max_target_age_ = declare_parameter("max_target_age", 10.0);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    server_ = rclcpp_action::create_server<PressStamp>(
      this, "press_stamp",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const PressStamp::Goal> goal) {
        if (busy_) {
          RCLCPP_WARN(get_logger(), "押している途中なので、新しい goal は受け付けません");
          return rclcpp_action::GoalResponse::REJECT;
        }
        RCLCPP_INFO(get_logger(), "press_stamp: %s", goal->target_frame.c_str());
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](const std::shared_ptr<GoalHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
      [this](const std::shared_ptr<GoalHandle> goal_handle) {
        busy_ = true;
        std::thread([this, goal_handle]() {execute(goal_handle); busy_ = false;}).detach();
      });
    RCLCPP_INFO(get_logger(), "press_stamp を待っています");
  }

private:
  void execute(const std::shared_ptr<GoalHandle> goal_handle)
  {
    const auto goal = goal_handle->get_goal();
    auto result = std::make_shared<PressStamp::Result>();
    auto feedback = std::make_shared<PressStamp::Feedback>();
    auto report = [&](const std::string & state, double progress) {
        feedback->state = state;
        feedback->progress = static_cast<float>(progress);
        goal_handle->publish_feedback(feedback);
      };
    auto fail = [&](const std::string & message) {
        RCLCPP_ERROR(get_logger(), "%s", message.c_str());
        result->message = message;
        goal_handle->abort(result);
      };
    const double depth = goal->press_depth > 0.0 ? goal->press_depth : press_depth_;
    const double speed = goal->velocity_scale > 0.0 ? goal->velocity_scale : press_speed_scale_;

    // --- 1. 目標の位置を、動き出す前に 1 回だけ読む ---
    // 手先のカメラだと、近づくうちにカードが見えなくなる。TF は「カードが見えた時刻の腕の姿勢」で
    // 計算されるので、見えた時点の位置をここで覚えておけば、そのあと見えなくなっても押せる。
    tf2::Vector3 target;
    try {
      const auto tf_msg = tf_buffer_->lookupTransform(base_frame_, goal->target_frame, tf2::TimePointZero);
      const double age = (now() - rclcpp::Time(tf_msg.header.stamp)).seconds();
      if (age > max_target_age_) {
        fail(goal->target_frame + " が " + std::to_string(static_cast<int>(age)) + " 秒前から更新されていません");
        return;
      }
      target.setValue(
        tf_msg.transform.translation.x, tf_msg.transform.translation.y, tf_msg.transform.translation.z);
    } catch (const tf2::TransformException & ex) {
      fail(base_frame_ + " → " + goal->target_frame + " の TF がありません: " + ex.what());
      return;
    }
    RCLCPP_INFO(get_logger(), "目標 (%.3f, %.3f) m（紙の高さは paper_z = %.3f m として押す）",
      target.x(), target.y(), paper_z_);

    // 印面を (x, y, face_z) に置くときの gripper_base_link の姿勢（press_the_stamp_tf と同じ計算）
    const double ROLL = 90, PITCH = 0, YAW = 90;  // 指が水平に前を向き、はんこは縦に持つ
    tf2::Quaternion q;
    q.setRPY(angles::from_degrees(ROLL), angles::from_degrees(PITCH), angles::from_degrees(YAW));
    const tf2::Vector3 approach = tf2::Matrix3x3(q) * tf2::Vector3(0, 0, 1);
    auto gripper_pose_for_face = [&](double face_z) {
        const tf2::Vector3 grip(target.x(), target.y(), face_z + stamp_below_grip_);
        const tf2::Vector3 base = grip - approach * grip_offset_;
        geometry_msgs::msg::Pose pose;
        pose.position.x = base.x();
        pose.position.y = base.y();
        pose.position.z = base.z();
        pose.orientation = tf2::toMsg(q);
        return pose;
      };
    const auto hover_pose = gripper_pose_for_face(paper_z_ + hover_height_);
    const auto press_pose = gripper_pose_for_face(paper_z_ - depth);

    // --- 2. まず待機姿勢へ（P班と同じ）。折りたたんだ姿勢からでも動き出せるようにする ---
    report("home", 0.0);
    if (!home()) {
      fail("待機姿勢へ移れませんでした");
      return;
    }

    // --- 3. 印面の真上まで、1 回の計画で動く ---
    // P班は手先の向きを固定したまま 4 段階で少しずつ近づいていたが、最初の段は手首が肩のすぐそばを通る。
    // 実機は止まる位置が数 mm ずれるので、MoveIt の判定で「手首と肩が接触」となり、次の計画が拒否された
    // （2026-11-30 実機）。真上の姿勢（腕を前に伸ばした形）まで 1 回で計画し、通り道は MoveIt に任せる。
    if (goal_handle->is_canceling()) {
      cancel(goal_handle, result, false);
      return;
    }
    report("approach", 0.2);
    move_group_arm_->setPoseTarget(hover_pose);
    if (!plan_and_execute_arm()) {
      fail("印面の真上まで動けませんでした（届かない、または通り道が見つからない）");
      home();
      return;
    }
    report("approach", 0.5);

    // --- 4. 真下にまっすぐ押し込む → 止める → 真上に戻す ---
    if (goal_handle->is_canceling()) {
      cancel(goal_handle, result, false);
      return;
    }
    report("press", 0.6);
    if (!move_straight(press_pose, speed, "押し込み")) {
      fail("押し込めませんでした（直線で届かない、または実行に失敗）");
      move_straight(hover_pose, speed, "持ち上げ");
      home();
      return;
    }
    report("hold", 0.75);
    const auto hold_until = now() + rclcpp::Duration::from_seconds(press_hold_sec_);
    while (now() < hold_until && !goal_handle->is_canceling()) {
      std::this_thread::sleep_for(50ms);
    }
    report("lift", 0.85);
    const bool lifted = move_straight(hover_pose, speed, "持ち上げ");
    if (goal_handle->is_canceling()) {
      cancel(goal_handle, result, true);
      return;
    }
    if (!lifted) {
      fail("持ち上げに失敗しました");
      return;
    }

    // --- 5. 待機姿勢に戻る ---
    report("home", 0.95);
    home();
    report("home", 1.0);
    result->message = "押しました";
    goal_handle->succeed(result);
    RCLCPP_INFO(get_logger(), "押しました");
  }

  // 取り消されたとき。持ち上げ済みでなければ、紙から離してから止まる
  void cancel(
    const std::shared_ptr<GoalHandle> goal_handle, std::shared_ptr<PressStamp::Result> result, bool lifted)
  {
    RCLCPP_INFO(get_logger(), "取り消されました%s", lifted ? "" : "（このまま止まります）");
    result->message = "取り消されました";
    goal_handle->canceled(result);
  }

  // 今の関節角を範囲内に収めたものを、計画の出発点にする（press_the_stamp_tf と同じ対策）
  void set_start_state_in_bounds()
  {
    auto state = move_group_arm_->getCurrentState(1.0);
    if (!state) {
      move_group_arm_->setStartStateToCurrentState();
      return;
    }
    state->enforceBounds();
    move_group_arm_->setStartState(*state);
  }

  bool plan_and_execute_arm()
  {
    set_start_state_in_bounds();
    MoveGroupInterface::Plan plan;
    if (move_group_arm_->plan(plan) != moveit::core::MoveItErrorCode::SUCCESS) {
      return false;
    }
    return move_group_arm_->execute(plan) == moveit::core::MoveItErrorCode::SUCCESS;
  }

  // 手先の向きを変えずに、今の位置から pose までまっすぐゆっくり動かす
  bool move_straight(const geometry_msgs::msg::Pose & pose, double speed, const char * label)
  {
    moveit_msgs::msg::RobotTrajectory trajectory;
    set_start_state_in_bounds();
    move_group_arm_->setMaxVelocityScalingFactor(speed);
    move_group_arm_->setMaxAccelerationScalingFactor(speed);
    const double fraction = move_group_arm_->computeCartesianPath({pose}, 0.005, trajectory);
    bool ok = false;
    if (fraction < 0.99) {
      RCLCPP_ERROR(get_logger(), "%s：直線で動ける割合が %.0f%% しかないので中止します", label, fraction * 100);
    } else {
      ok = move_group_arm_->execute(trajectory) == moveit::core::MoveItErrorCode::SUCCESS;
    }
    move_group_arm_->setMaxVelocityScalingFactor(0.6);
    move_group_arm_->setMaxAccelerationScalingFactor(0.6);
    return ok;
  }

  // 待機姿勢（press_the_stamp_tf の init_pose と同じ関節角）へ移る。
  // 電源を入れたときの折りたたんだ姿勢は、MoveIt の判定では部品どうしが数 mm めり込んでいて
  // （手先と肩、上腕と前腕）、Jazzy の MoveIt は「出発点がぶつかっている」として計画を拒否する
  // （CheckStartStateCollision）。そのときは計画を使わず、今の関節角から待機姿勢まで
  // 関節ごとにゆっくり直接動かす。待機姿勢は折りたたんだ姿勢のすぐ近くなので、大きくは振れない。
  bool home()
  {
    const std::vector<double> joint_values = {
      angles::from_degrees(0.0), angles::from_degrees(85), angles::from_degrees(0.0),
      angles::from_degrees(-154), angles::from_degrees(0.0), angles::from_degrees(-50),
      angles::from_degrees(90)};
    move_group_arm_->setJointValueTarget(joint_values);
    if (plan_and_execute_arm()) {
      return true;
    }
    const auto current = move_group_arm_->getCurrentJointValues();
    if (current.size() != joint_values.size()) {
      return false;
    }
    double max_delta = 0.0;
    for (size_t i = 0; i < current.size(); ++i) {
      max_delta = std::max(max_delta, std::abs(joint_values[i] - current[i]));
    }
    if (max_delta > angles::from_degrees(45)) {
      // 遠すぎるときは、まっすぐ関節を動かすと何かに当たるかもしれないのでやらない
      RCLCPP_ERROR(get_logger(), "待機姿勢まで %.0f° あるので、計画なしでは動かしません", angles::to_degrees(max_delta));
      return false;
    }
    const double duration = std::max(3.0, max_delta / angles::from_degrees(10));  // 10°/s 以下
    RCLCPP_WARN(get_logger(), "計画できないので、待機姿勢まで %.1f 秒かけて関節を直接動かします", duration);
    moveit_msgs::msg::RobotTrajectory trajectory;
    trajectory.joint_trajectory.joint_names = move_group_arm_->getActiveJoints();  // getCurrentJointValues と同じ順番
    trajectory_msgs::msg::JointTrajectoryPoint start, goal;
    start.positions = current;
    start.velocities.assign(current.size(), 0.0);
    start.time_from_start = rclcpp::Duration::from_seconds(0.0);
    goal.positions = joint_values;
    goal.velocities.assign(current.size(), 0.0);
    goal.time_from_start = rclcpp::Duration::from_seconds(duration);
    trajectory.joint_trajectory.points = {start, goal};
    return move_group_arm_->execute(trajectory) == moveit::core::MoveItErrorCode::SUCCESS;
  }

  std::shared_ptr<MoveGroupInterface> move_group_arm_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp_action::Server<PressStamp>::SharedPtr server_;
  std::atomic<bool> busy_{false};
  std::string base_frame_;
  double grip_offset_, stamp_below_grip_, paper_z_, hover_height_;
  double press_depth_, press_hold_sec_, press_speed_scale_, max_target_age_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);
  auto move_group_node = rclcpp::Node::make_shared("press_stamp_move_group", options);
  auto server = std::make_shared<PressStampServer>(move_group_node);
  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(server);
  exec.add_node(move_group_node);
  exec.spin();
  rclcpp::shutdown();
  return 0;
}
