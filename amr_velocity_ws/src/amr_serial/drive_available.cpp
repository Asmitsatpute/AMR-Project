#include <chrono>
#include <memory>
#include <string>
#include "behaviortree_cpp/bt_factory.h"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"

// Tick before the recovery subtree: a drive fault is not a blocked route.
class DriveAvailable : public BT::ConditionNode {
  using Clock = std::chrono::steady_clock;
  rclcpp::CallbackGroup::SharedPtr group;
  rclcpp::executors::SingleThreadedExecutor executor;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub;
  Clock::time_point received{};
  bool available = false;
public:
  DriveAvailable(const std::string &name, const BT::NodeConfig &config)
  : BT::ConditionNode(name,config) {
    auto node=config.blackboard->get<rclcpp::Node::SharedPtr>("node");
    group=node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive,false);
    executor.add_callback_group(group,node->get_node_base_interface());
    rclcpp::SubscriptionOptions options;
    options.callback_group=group;
    sub=node->create_subscription<std_msgs::msg::Bool>("drive_available",1,
      [this](std_msgs::msg::Bool::ConstSharedPtr msg){
        received=Clock::now();available=msg->data;
      },options);
  }
  static BT::PortsList providedPorts(){return {};}
  BT::NodeStatus tick() override {
    executor.spin_some();
    return available && Clock::now()-received<std::chrono::milliseconds(350)
      ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }
};
BT_REGISTER_NODES(factory) {
  factory.registerNodeType<DriveAvailable>("DriveAvailable");
}
