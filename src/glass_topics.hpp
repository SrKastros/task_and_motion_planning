#pragma once

#include <functional>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace fadar_bartender
{
using Pose = geometry_msgs::msg::PoseStamped;
using Trigger = std_srvs::srv::Trigger;

// Both engines expose individually addressable vessels. Keep the original
// single-glass endpoints as aliases for the first vessel.
class GlassTopics
{
public:
  using Command = std::function<void(Trigger::Response&)>;

  void configure(rclcpp::Node& node, const std::string& name, Command grasp, Command release)
  {
    auto service = [&](const std::string& path, Command command) {
      services_.push_back(node.create_service<Trigger>(path,
        [command](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res) { command(*res); }));
    };
    auto add = [&](const std::string& prefix, const std::string& topic) {
      poses_.push_back(node.create_publisher<Pose>(prefix + topic, 5));
      service(prefix + "grasp", grasp);
      service(prefix + "release", release);
    };
    add("/bartender/" + name + "/", "pose");
    if (name == "glass1") {
      add("/bartender/", "glass_pose");
    }
  }

  void publish(const Pose& pose) const
  {
    for (const auto& topic : poses_) {
      topic->publish(pose);
    }
  }

private:
  std::vector<rclcpp::Publisher<Pose>::SharedPtr> poses_;
  std::vector<rclcpp::Service<Trigger>::SharedPtr> services_;
};
}  // namespace fadar_bartender
