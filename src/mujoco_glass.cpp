#include <array>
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
  using Trigger = std_srvs::srv::Trigger;
public:
  bool init(rclcpp::Node::SharedPtr, const mjModel* model, mjData* data) override
  {
    glass_ = mj_name2id(model, mjOBJ_BODY, "glass1");
    tcp_ = mj_name2id(model, mjOBJ_SITE, "left_fr3v2_hand_tcp_site");
    band_ = mj_name2id(model, mjOBJ_SITE, "glass_grasp_site");
    weld_ = mj_name2id(model, mjOBJ_EQUALITY, "bartender_grasp");
    if (glass_ < 0 || tcp_ < 0 || band_ < 0 || weld_ < 0) {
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
    pose_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>("/bartender/glass_pose", 5);
    grasp_ = node_->create_service<Trigger>("/bartender/grasp",
      [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res) {
        if (data_->eq_active[weld_]) {
          res->message = "Glass is already attached";
          return;
        }
        const auto* center = data_->site_xpos + 3 * band_;
        const auto* tcp = data_->site_xpos + 3 * tcp_;
        const double error = mju_dist3(center, tcp);
        res->success = error <= 0.035;
        if (res->success) {
          data_->eq_active[weld_] = 1;
        }
        res->message = "TCP to grasp site: " + std::to_string(error) + " m";
      });
    release_ = node_->create_service<Trigger>("/bartender/release",
      [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res) {
        res->success = data_->eq_active[weld_];
        data_->eq_active[weld_] = 0;
        res->message = res->success ? "Released glass" : "No glass attached";
      });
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
    geometry_msgs::msg::PoseStamped msg;
    msg.header.frame_id = "odom";
    msg.header.stamp = rclcpp::Time(static_cast<int64_t>(data->time * 1e9));
    const auto* pos = data->xpos + 3 * glass_;
    const auto* quat = data->xquat + 4 * glass_;
    msg.pose.position.x = pos[0];
    msg.pose.position.y = pos[1];
    msg.pose.position.z = pos[2];
    msg.pose.orientation.w = quat[0];
    msg.pose.orientation.x = quat[1];
    msg.pose.orientation.y = quat[2];
    msg.pose.orientation.z = quat[3];
    pose_->publish(msg);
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
    grasp_.reset();
    release_.reset();
    pose_.reset();
    node_.reset();
    data_ = nullptr;
  }
private:
  int glass_{-1}, tcp_{-1}, band_{-1}, weld_{-1};
  std::array<int, 14> startup_holds_{};
  bool holding_home_{true}, request_pending_{false};
  double last_{-1.0}, next_check_{0.0};
  rclcpp::Client<Controllers>::SharedPtr controllers_;
  mjData* data_{nullptr};
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Service<Trigger>::SharedPtr grasp_, release_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_;
};
}  // namespace fadar_bartender

PLUGINLIB_EXPORT_CLASS(fadar_bartender::MujocoGlass,
  mujoco_ros2_control_plugins::MuJoCoROS2ControlPluginBase)
