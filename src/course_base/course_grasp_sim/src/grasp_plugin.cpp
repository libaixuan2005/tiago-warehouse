// Idealized finite-distance grasp latch. This is not a contact-force model.
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo_ros/node.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <mutex>
#include <string>
#include <vector>

namespace gazebo {
class CourseGraspPlugin : public WorldPlugin {
 public:
  void Load(physics::WorldPtr world, sdf::ElementPtr sdf) override {
    world_ = world;
    node_ = gazebo_ros::Node::Get(sdf);
    publisher_ = node_->create_publisher<std_msgs::msg::String>("grasp_state", 10);
    for (const auto & color : {"red", "green", "blue"}) {
      const std::string name = std::string(color) + "_block";
      services_.push_back(node_->create_service<std_srvs::srv::SetBool>(
        "grasp_" + name,
        [this, name](const std_srvs::srv::SetBool::Request::SharedPtr request,
                     std_srvs::srv::SetBool::Response::SharedPtr response) {
          std::lock_guard<std::mutex> lock(mutex_);
          if (request->data && !armed_.empty() && armed_ != name) {
            response->success = false;
            response->message = "Another block is already armed/attached";
            return;
          }
          if (!request->data && !armed_.empty() && armed_ != name) {
            response->success = false;
            response->message = "Release target does not match held block";
            return;
          }
          if (request->data) { armed_ = name; release_ = false; }
          else { release_ = true; }
          response->success = true;
          response->message = request->data ? "Armed: waiting for distance and closure conditions" : "Release queued";
        }));
    }
    update_ = event::Events::ConnectWorldUpdateBegin(std::bind(&CourseGraspPlugin::Update, this));
    RCLCPP_INFO(node_->get_logger(), "Idealized grasp latch loaded; no object teleportation");
  }

 private:
  void Detach() {
    if (joint_) { joint_->Detach(); joint_->Fini(); joint_.reset(); }
    armed_.clear();
    std_msgs::msg::String message; message.data = "released"; publisher_->publish(message);
  }

  void Update() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (release_) { Detach(); release_ = false; return; }
    if (armed_.empty()) return;
    auto robot = world_->ModelByName("tiago");
    auto object = world_->ModelByName(armed_);
    if (!robot || !object) return;
    auto left = robot->GetJoint("gripper_left_finger_joint");
    auto right = robot->GetJoint("gripper_right_finger_joint");
    auto target = object->GetLink("link");
    if (!left || !right || !target) return;
    // Gazebo merges fixed URDF links, so gripper_link is part of wrist_ft_link.
    // Both prismatic finger child frames keep the virtual palm orientation.
    auto palm = left->GetParent();
    auto left_link = left->GetChild();
    auto right_link = right->GetChild();
    if (!palm || !left_link || !right_link) return;
    const double opening = left->Position(0) + right->Position(0);
    if (joint_) {
      if (opening > 0.075) Detach();
      return;
    }
    // Task blocks are 60 mm wide. The 66 mm threshold idealizes compliant pads.
    if (opening > 0.066) return;
    auto palm_pose = left_link->WorldPose();
    palm_pose.Pos() = (left_link->WorldPose().Pos() + right_link->WorldPose().Pos()) * 0.5 +
      palm_pose.Rot().RotateVector(ignition::math::Vector3d(0, 0, 0.01));
    const auto relative = palm_pose.Inverse() * target->WorldPose();
    const auto p = relative.Pos();
    if (std::abs(p.X()) > 0.035 || std::abs(p.Y()) > 0.035 || p.Z() < -0.235 || p.Z() > -0.10) return;
    joint_ = world_->Physics()->CreateJoint("fixed", robot);
    joint_->SetName("course_idealized_grasp");
    joint_->Load(palm, target, ignition::math::Pose3d());
    joint_->Init();
    std_msgs::msg::String message; message.data = armed_; publisher_->publish(message);
    RCLCPP_INFO(node_->get_logger(), "Grasp latch attached %s with opening %.4f", armed_.c_str(), opening);
  }

  physics::WorldPtr world_;
  physics::JointPtr joint_;
  gazebo_ros::Node::SharedPtr node_;
  event::ConnectionPtr update_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
  std::vector<rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr> services_;
  std::mutex mutex_;
  std::string armed_;
  bool release_ = false;
};
GZ_REGISTER_WORLD_PLUGIN(CourseGraspPlugin)
}  // namespace gazebo
