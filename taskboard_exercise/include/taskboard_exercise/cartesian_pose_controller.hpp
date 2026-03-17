#pragma once

#include <memory>
#include <string>
#include <vector>
#include <mutex> // Required for thread safety between ROS and Real-time threads

#include <Eigen/Dense>
#include <controller_interface/controller_interface.hpp>
#include <franka_example_controllers/robot_utils.hpp>
#include <franka_semantic_components/franka_cartesian_pose_interface.hpp>
#include <geometry_msgs/msg/point_stamped.hpp> // Required for the button topics
#include <std_msgs/msg/string.hpp> // Required for glow button state
#include <rclcpp/rclcpp.hpp>
#include "std_srvs/srv/set_bool.hpp"

namespace taskboard_exercise {

// using CallbackReturn = rcl_interfaces::msg::SetParametersResult;
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

class CartesianPoseExampleController : public controller_interface::ControllerInterface {
public:
  [[nodiscard]] controller_interface::InterfaceConfiguration command_interface_configuration()
      const override;
  [[nodiscard]] controller_interface::InterfaceConfiguration state_interface_configuration()
      const override;
  controller_interface::return_type update(const rclcpp::Time& time,
                                           const rclcpp::Duration& period) override;
  CallbackReturn on_init() override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;

private:
  // --- State Machine Definition ---
  enum State { 
      IDLE, 
      MOVE_TO_BLUE, 
      WAIT_AT_BLUE, 
      RETURN_HOME_FROM_BLUE, 
      MOVE_TO_RED, 
      WAIT_AT_RED, 
      RETURN_HOME_FROM_RED,
      WAIT_FOR_GLOW, 
      MOVE_TO_GLOW,
      WAIT_AT_GLOW,
      RETURN_HOME_FINAL,
      COMPLETED // Robot locks here at the end
  };
  State state_{IDLE};

  // --- ROS 2 Subscribers ---
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr blue_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr red_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr glow_sub_;

  // --- Thread-Safe Buffers ---
  // The mutex ensures the Real-time update() loop doesn't read 
  // while the ROS callback thread is writing.
  std::mutex target_mutex_;
  
  bool blue_goal_received_{false};
  bool red_goal_received_{false};

  bool blue_glow_received_{false};
  bool red_glow_received_{false};
  
  Eigen::Vector3d blue_target_pos_;
  Eigen::Vector3d red_target_pos_;
  Eigen::Vector3d target_position_; // Current active target for the update math

  // --- Kinematics & States ---
  std::unique_ptr<franka_semantic_components::FrankaCartesianPoseInterface> franka_cartesian_pose_;
  
  Eigen::Vector3d home_position_;
  Eigen::Quaterniond home_orientation_;

  const bool k_elbow_activated_{false};
  bool initialization_flag_{true};

  double elapsed_time_{0.0};
  const double speed_limit{0.05}; // meters per second
  double robot_time_{0.0};
  std::string robot_description_;
  std::string robot_type_;

  bool active_flag_ = false;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr service_;
  void handle_service(
    const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
    std::shared_ptr<std_srvs::srv::SetBool::Response> response);
};

}  // namespace franka_example_controllers