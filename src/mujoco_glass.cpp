#include "glass_topics.hpp"

#include <algorithm>
#include <array>
#include <map>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>

#include <controller_manager_msgs/srv/list_controllers.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <mujoco/mujoco.h>
#include <mujoco_ros2_control_plugins/mujoco_ros2_control_plugins_base.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace fadar_bartender
{
class MujocoGlass final : public mujoco_ros2_control_plugins::MuJoCoROS2ControlPluginBase
{
  using Controllers = controller_manager_msgs::srv::ListControllers;
  struct Glass {
    int body, band, weld;
    GlassTopics topics;
  };
public:
  bool init(rclcpp::Node::SharedPtr, const mjModel* model, mjData* data) override
  {
    tcp_ = mj_name2id(model, mjOBJ_SITE, "left_fr3v2_hand_tcp_site");
    if (tcp_ < 0) {
      return false;
    }
    size_t index = 0;
    for (const std::string side : {"left", "right"}) {
      for (int joint = 1; joint <= 7; ++joint) {
        const auto name = "startup_" + side + "_fr3v2_joint" + std::to_string(joint);
        const int id = mj_name2id(model, mjOBJ_EQUALITY, name.c_str());
        if (id < 0) {
          return false;
        }
        startup_holds_[index++] = id;
      }
    }
    data_ = data;
    node_ = std::make_shared<rclcpp::Node>(
      "bartender_mujoco_glass", rclcpp::NodeOptions().use_global_arguments(false));
    controllers_ = node_->create_client<Controllers>("/controller_manager/list_controllers");
    for (int body = 1; body < model->nbody; ++body) {
      const char* body_name = mj_id2name(model, mjOBJ_BODY, body);
      if (!body_name) continue;
      const std::string name(body_name);
      const int band = mj_name2id(model, mjOBJ_SITE, (name + "_grasp_site").c_str());
      if (band < 0) continue;
      const int weld = mj_name2id(model, mjOBJ_EQUALITY, (name + "_weld").c_str());
      if (weld < 0) return false;
      auto& glass = glasses_.emplace(name, Glass{body, band, weld, {}}).first->second;
      glass.topics.configure(*node_, name,
        [this, name](Trigger::Response& res) { grasp(glasses_.at(name), res); },
        [this, name](Trigger::Response& res) {
          const auto id = glasses_.at(name).weld;
          res.success = data_->eq_active[id];
          data_->eq_active[id] = 0;
          res.message = res.success ? "Released " + name : name + " is already free";
        });
    }
    if (glasses_.empty()) return false;
    executor_.add_node(node_);
    return true;
  }

  // The control update receives a snapshot. Equality activation must write to live data.
  void pre_step(mjData* data) override
  {
    if (data->time >= last_ && data->time - last_ < 0.025) {
      return;
    }
    last_ = data->time;
    data_ = data;
    // Service callbacks and all reads/writes of mjData run on this physics thread.
    executor_.spin_some();
    if (holding_home_ && data->time >= next_check_ && !request_pending_ && controllers_->service_is_ready()) {
      next_check_ = data->time + 0.25;
      request_pending_ = true;
      controllers_->async_send_request(std::make_shared<Controllers::Request>(),
        [this](rclcpp::Client<Controllers>::SharedFuture future) {
          bool left = false, right = false;
          for (const auto& controller : future.get()->controller) {
            if (controller.state == "active") {
              left |= controller.name == "left_arm_joint_trajectory_controller";
              right |= controller.name == "right_arm_joint_trajectory_controller";
            }
          }
          request_pending_ = false;
          if (left && right) {
            for (const int id : startup_holds_) {
              data_->eq_active[id] = 0;
            }
            holding_home_ = false;
            RCLCPP_INFO(node_->get_logger(), "Both arm controllers active; released startup constraints");
          }
        });
    }
    for (const auto& [name, glass] : glasses_) {
      geometry_msgs::msg::PoseStamped msg;
      msg.header.frame_id = "odom";
      msg.header.stamp = rclcpp::Time(static_cast<int64_t>(data->time * 1e9));
      const auto* pos = data->xpos + 3 * glass.body;
      const auto* quat = data->xquat + 4 * glass.body;
      msg.pose.position.x = pos[0];
      msg.pose.position.y = pos[1];
      msg.pose.position.z = pos[2];
      msg.pose.orientation.w = quat[0];
      msg.pose.orientation.x = quat[1];
      msg.pose.orientation.y = quat[2];
      msg.pose.orientation.z = quat[3];
      glass.topics.publish(msg);
    }
  }

  void on_reset(mjData*) override
  {
    next_check_ = 0.0;
    holding_home_ = true;
  }

  void cleanup() override
  {
    if (node_) {
      executor_.remove_node(node_);
    }
    controllers_.reset();
    glasses_.clear();
    node_.reset();
    data_ = nullptr;
  }
private:
  void grasp(const Glass& glass, Trigger::Response& res)
  {
    const bool busy = std::any_of(glasses_.begin(), glasses_.end(),
      [this](const auto& entry) { return data_->eq_active[entry.second.weld]; });
    if (busy) {
      res.message = "The hand already holds a glass";
      return;
    }
    const double error = mju_dist3(data_->site_xpos + 3 * glass.band, data_->site_xpos + 3 * tcp_);
    res.success = error <= 0.035;
    if (res.success) data_->eq_active[glass.weld] = 1;
    res.message = "TCP to grasp site: " + std::to_string(error) + " m";
  }
  int tcp_{-1};
  std::map<std::string, Glass> glasses_;
  std::array<int, 14> startup_holds_{};
  bool holding_home_{true}, request_pending_{false};
  double last_{-1.0}, next_check_{0.0};
  rclcpp::Client<Controllers>::SharedPtr controllers_;
  mjData* data_{nullptr};
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Node::SharedPtr node_;
};
}  // namespace fadar_bartender

PLUGINLIB_EXPORT_CLASS(fadar_bartender::MujocoGlass,
  mujoco_ros2_control_plugins::MuJoCoROS2ControlPluginBase)
