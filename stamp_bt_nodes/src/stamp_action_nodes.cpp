// Copyright 2026 Team Jubilant
// SPDX-License-Identifier: Apache 2.0
//
// はんこのスキル（stamp_skill_msgs）を呼ぶ BT ノード。
// manipulator_BehaviorTreeController の bt_executor が plugin_libs から読み込む（stamp_bt_nodes）。
// 書き方は manipulator_bt の skill_action_nodes.cpp と同じで、基底の RosActionNode を使う。

#include <string>

#include "behaviortree_cpp/bt_factory.h"
#include "manipulator_bt/ros_action_node.hpp"
#include "stamp_skill_msgs/action/find_field.hpp"
#include "stamp_skill_msgs/action/press_stamp.hpp"

namespace stamp_bt_nodes
{

using manipulator_bt::RosActionNode;
using stamp_skill_msgs::action::FindField;
using stamp_skill_msgs::action::PressStamp;

// カードの上の欄（押印欄・署名欄）を Claude で見つけ、TF に出す。見つからなければ FAILURE
class FindFieldNode : public RosActionNode<FindField>
{
public:
  FindFieldNode(const std::string & name, const BT::NodeConfig & config)
  : RosActionNode(name, config, "find_field") {}

  static BT::PortsList providedPorts()
  {
    return providedBasicPorts({
      BT::InputPort<std::string>("field_type", "stamp", "stamp（押印欄）か signature（署名欄）"),
      BT::InputPort<double>("timeout", 10.0, "カードが止まって見えるまで待つ時間。0 なら無制限 [s]"),
      BT::OutputPort<std::string>("target_frame", "見つけた欄の TF（例: target_0）"),
      BT::OutputPort<std::string>("label", "欄の近くに書いてある言葉"),
    });
  }

protected:
  bool setGoal(Goal & goal) override
  {
    goal.field_type = getInput<std::string>("field_type").value();
    goal.timeout = static_cast<float>(getInput<double>("timeout").value());
    return true;
  }

  BT::NodeStatus onResult(const WrappedResult & result) override
  {
    const auto & r = *result.result;
    setOutput("target_frame", r.target_frame);
    setOutput("label", r.label);
    RCLCPP_INFO(
      logger(), "[%s] 欄を見つけた %s「%s」(%.3f, %.3f, %.3f) m", name().c_str(),
      r.target_frame.c_str(), r.label.c_str(), r.position.x, r.position.y, r.position.z);
    return BT::NodeStatus::SUCCESS;
  }
};

// target_frame の位置にはんこを押して持ち上げ、待機姿勢に戻る
class PressStampNode : public RosActionNode<PressStamp>
{
public:
  PressStampNode(const std::string & name, const BT::NodeConfig & config)
  : RosActionNode(name, config, "press_stamp") {}

  static BT::PortsList providedPorts()
  {
    return providedBasicPorts({
      BT::InputPort<std::string>("target_frame", "target_0", "押す位置の TF"),
      BT::InputPort<double>("press_depth", 0.0, "紙よりどれだけ下まで押すか [m]。0 ならサーバの既定"),
      BT::InputPort<double>("velocity_scale", 0.0, "押し込みの速さ。0 ならサーバの既定"),
    });
  }

protected:
  bool setGoal(Goal & goal) override
  {
    goal.target_frame = getInput<std::string>("target_frame").value();
    goal.press_depth = static_cast<float>(getInput<double>("press_depth").value());
    goal.velocity_scale = static_cast<float>(getInput<double>("velocity_scale").value());
    return true;
  }

  BT::NodeStatus onResult(const WrappedResult & result) override
  {
    RCLCPP_INFO(logger(), "[%s] %s", name().c_str(), result.result->message.c_str());
    return BT::NodeStatus::SUCCESS;
  }
};

}  // namespace stamp_bt_nodes

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<stamp_bt_nodes::FindFieldNode>("FindField");
  factory.registerNodeType<stamp_bt_nodes::PressStampNode>("PressStamp");
}
