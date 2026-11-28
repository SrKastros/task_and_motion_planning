// Couple the free glass to the hand through Gazebo's physics engine.
#include "glass_topics.hpp"

#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/World.hh>
#include <gz/sim/components/DetachableJoint.hh>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sdf/Element.hh>
#include <std_srvs/srv/trigger.hpp>

#include <chrono>
#include <map>
#include <memory>
#include <string>

namespace fadar_bartender
{
namespace sim = gz::sim;


class GazeboGlass final : public sim::System, public sim::ISystemConfigure,
  public sim::ISystemPreUpdate, public sim::ISystemReset
{
  struct Glass {
    sim::Entity link{sim::kNullEntity};
    GlassTopics topics;
  };

public:
  void Configure(const sim::Entity &entity, const std::shared_ptr<const sdf::Element> &sdf,
    sim::EntityComponentManager &, sim::EventManager &) override
  {
    world_ = sim::World(entity);
    grasp_offset_z_ = sdf->Get<double>("grasp_offset_z", 0.0).first;
    context_ = std::make_shared<rclcpp::Context>();
    context_->init(0, nullptr);
    rclcpp::NodeOptions options;
    options.context(context_).use_global_arguments(false);
    node_ = std::make_shared<rclcpp::Node>("bartender_gazebo_glass", options);
    for (auto element = sdf->FindElement("glass_name"); element;
         element = element->GetNextElement("glass_name")) {
      const auto name = element->Get<std::string>();
      auto& glass = glasses_[name];
      glass.topics.configure(*node_, name,
        [this, name](Trigger::Response& response) { grasp(name, response); },
        [this, name](Trigger::Response& response) {
          if (held_ != name) {
            response.message = name + " is not held";
            return;
          }
          active_ecm_->RequestRemoveEntity(joint_);
          joint_ = sim::kNullEntity;
          held_.clear();
          response.success = true;
          response.message = "Released " + name;
        });
    }
    rclcpp::ExecutorOptions executor_options;
    executor_options.context = context_;
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(executor_options);
    executor_->add_node(node_);
  }

  void PreUpdate(const sim::UpdateInfo &info, sim::EntityComponentManager &ecm) override
  {
    for (auto& [name, glass] : glasses_) {
      if (glass.link == sim::kNullEntity) glass.link = findLink(ecm, name, "glass");
    }
    if (hand_ == sim::kNullEntity) {
      hand_ = findLink(ecm, "fadar", "left_fr3v2_link7");
    }

    // Service callbacks run synchronously on the simulation thread, the only
    // thread allowed to change entities. Do not access the ECM from a ROS thread.
    const auto now = std::chrono::steady_clock::now();
    if (now >= next_spin_) {
      active_ecm_ = &ecm;
      executor_->spin_some();
      active_ecm_ = nullptr;
      next_spin_ = now + std::chrono::milliseconds(5);
    }

    if (info.simTime >= next_pose_) {
      for (auto& [name, glass] : glasses_) {
        if (glass.link == sim::kNullEntity) continue;
        const auto measured = sim::worldPose(glass.link, ecm);
        geometry_msgs::msg::PoseStamped message;
        // The bartender launch starts FADAR's odom at the world origin.
        message.header.frame_id = "odom";
        message.header.stamp = rclcpp::Time(
          std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count());
        message.pose.position.x = measured.Pos().X();
        message.pose.position.y = measured.Pos().Y();
        message.pose.position.z = measured.Pos().Z();
        message.pose.orientation.w = measured.Rot().W();
        message.pose.orientation.x = measured.Rot().X();
        message.pose.orientation.y = measured.Rot().Y();
        message.pose.orientation.z = measured.Rot().Z();
        glass.topics.publish(message);
      }
      next_pose_ = info.simTime + std::chrono::milliseconds(33);
    }
  }

  void Reset(const sim::UpdateInfo &, sim::EntityComponentManager &ecm) override
  {
    if (joint_ != sim::kNullEntity) {
      ecm.RequestRemoveEntity(joint_);
    }
    joint_ = hand_ = sim::kNullEntity;
    held_.clear();
    for (auto& [name, glass] : glasses_) glass.link = sim::kNullEntity;
    next_pose_ = {};
  }

private:
  sim::Entity findLink(const sim::EntityComponentManager &ecm, const std::string &model_name,
    const std::string &link_name) const
  {
    const auto model = world_.ModelByName(ecm, model_name);
    return model == sim::kNullEntity ? sim::kNullEntity : sim::Model(model).LinkByName(ecm, link_name);
  }

  void grasp(const std::string& name, Trigger::Response &response)
  {
    if (joint_ != sim::kNullEntity) {
      response.message = "Glass is already attached";
      return;
    }
    const auto glass = glasses_.at(name).link;
    if (hand_ == sim::kNullEntity || glass == sim::kNullEntity) {
      response.message = "Waiting for fadar/left_fr3v2_link7 and " + name + "/glass";
      return;
    }
    // Gazebo lumps the fixed link8, hand and TCP into link7. The -pi/4 hand
    // mount yaw does not change the TCP translation along their common Z axis.
    const auto hand_pose = sim::worldPose(hand_, *active_ecm_);
    const auto tcp = hand_pose.Pos() + hand_pose.Rot().RotateVector({0.0, 0.0, 0.107 + 0.1034});
    const auto glass_pose = sim::worldPose(glass, *active_ecm_);
    const auto target = glass_pose.Pos() + glass_pose.Rot().RotateVector({0.0, 0.0, grasp_offset_z_});
    const double distance = tcp.Distance(target);
    if (distance > 0.035) {
      response.message = "Glass grasp point is " + std::to_string(distance) + " m from the hand TCP";
      return;
    }
    joint_ = active_ecm_->CreateEntity();
    active_ecm_->CreateComponent(joint_, sim::components::DetachableJoint({hand_, glass, "fixed"}));
    response.success = true;
    held_ = name;
    response.message = "Attached " + name + " to the left hand";
  }

  sim::World world_{sim::kNullEntity};
  double grasp_offset_z_{0.0};
  std::map<std::string, Glass> glasses_;
  std::string held_;
  sim::Entity hand_{sim::kNullEntity}, joint_{sim::kNullEntity};
  sim::EntityComponentManager *active_ecm_{nullptr};
  std::chrono::steady_clock::duration next_pose_{};
  std::chrono::steady_clock::time_point next_spin_{};

  std::shared_ptr<rclcpp::Context> context_;
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
};
}  // namespace fadar_bartender

GZ_ADD_PLUGIN(fadar_bartender::GazeboGlass, gz::sim::System,
  gz::sim::ISystemConfigure, gz::sim::ISystemPreUpdate, gz::sim::ISystemReset)
GZ_ADD_PLUGIN_ALIAS(fadar_bartender::GazeboGlass, "fadar_bartender::GazeboGlass")
