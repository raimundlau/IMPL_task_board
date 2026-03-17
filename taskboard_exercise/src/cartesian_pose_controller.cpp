// This script was written to test on the real robot without a simulation and is not fully working yet
// Copyright (c) 2023 Franka Robotics GmbH
#include <taskboard_exercise/cartesian_pose_controller.hpp>
#include <franka_example_controllers/default_robot_behavior_utils.hpp>
#include <cassert>
#include <cmath>
#include <exception>
#include <string>
#include <Eigen/Dense>
#include <geometry_msgs/msg/point_stamped.hpp> 

using namespace std::chrono_literals;

namespace taskboard_exercise {

controller_interface::InterfaceConfiguration
CartesianPoseExampleController::command_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  config.names = franka_cartesian_pose_->get_command_interface_names();
  return config;
}

controller_interface::InterfaceConfiguration
CartesianPoseExampleController::state_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  config.names = franka_cartesian_pose_->get_state_interface_names();
  //config.names.push_back(robot_type_ + "/robot_time");
  return config;
}


// controller_interface::InterfaceConfiguration
// JointPositionExampleController::command_interface_configuration() const {
//   controller_interface::InterfaceConfiguration config;
//   config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
//   for (int i = 1; i <= num_joints; ++i) {
//     config.names.push_back(robot_type_ + "_joint" + std::to_string(i) + "/position");
//   }
//   return config;
// }

// controller_interface::InterfaceConfiguration
// JointPositionExampleController::state_interface_configuration() const {
//   controller_interface::InterfaceConfiguration config;
//   config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

//   for (int i = 1; i <= num_joints; ++i) {
//     config.names.push_back(robot_type_ + "_joint" + std::to_string(i) + "/position");
//   }

//   // add the robot time interface
//   if (!is_gazebo_) {
//     config.names.push_back(robot_type_ + "/robot_time");
//   }

//   return config;
// }

controller_interface::return_type CartesianPoseExampleController::update(
    const rclcpp::Time& /*time*/,
    const rclcpp::Duration& period) {
  if(initialization_flag_ && active_flag_){ // Custom: delete active_flag_ if you don't wanna use the service call
    RCLCPP_INFO(get_node()->get_logger(), "Update loop is running.");

    // insert here optional the time measurement via the robot time
    //robot_time_ = state_interfaces_.back().get_optional<double>().value();

    elapsed_time_ += period.seconds();

    Eigen::Vector3d current_target_pos = home_position_;
    Eigen::Quaterniond current_target_quat = home_orientation_;

    double speed_limit = 0.01; // 1 cm/s for safety

    // --- State Machine Logic ---
    switch (state_) {
        case IDLE: {
            current_target_pos = home_position_;
            // Trigger the sequence only when both buttons are located
            if (blue_goal_received_ && red_goal_received_) {
                std::lock_guard<std::mutex> lock(target_mutex_);
                
                // Start with the Blue Button
                target_position_ = blue_target_pos_;
                //target_position_.z() += 0.02; // Safety offset
                
                state_ = MOVE_TO_BLUE;
                elapsed_time_ = 0.0;
                
                // Reset flags so we don't restart immediately after finishing
                blue_goal_received_ = false;
                red_goal_received_ = false;
                
                RCLCPP_INFO(get_node()->get_logger(), "Both buttons detected. Starting Blue -> Red sequence.");
            }
            break;
        }

        case MOVE_TO_BLUE: {
            Eigen::Vector3d total_error = target_position_ - home_position_;
            double duration = total_error.norm() / speed_limit;
            double progress = std::min(elapsed_time_ / duration, 1.0);
            current_target_pos = home_position_ + (total_error * progress);
            
            if (progress >= 1.0) {
                state_ = WAIT_AT_BLUE;
                elapsed_time_ = 0.0;
            }
            break;
        }

        case WAIT_AT_BLUE: {
            current_target_pos = target_position_;
            if (elapsed_time_ > 1.5) { 
                state_ = RETURN_HOME_FROM_BLUE;
                elapsed_time_ = 0.0;
            }
            break;
        }

        case RETURN_HOME_FROM_BLUE: {
            Eigen::Vector3d total_error = home_position_ - target_position_;
            double duration = total_error.norm() / speed_limit;
            double progress = std::min(elapsed_time_ / duration, 1.0);
            current_target_pos = target_position_ + (total_error * progress);
            
            if (progress >= 1.0) {
                // Prepare the Red Target before switching states
                std::lock_guard<std::mutex> lock(target_mutex_);
                target_position_ = red_target_pos_;
                // target_position_.z() += 0.02; // Safety offset
                
                state_ = MOVE_TO_RED;
                elapsed_time_ = 0.0;
                RCLCPP_INFO(get_node()->get_logger(), "Moving to Red Button...");
            }
            break;
        }

        case MOVE_TO_RED: {
            Eigen::Vector3d total_error = target_position_ - home_position_;
            double duration = total_error.norm() / speed_limit;
            double progress = std::min(elapsed_time_ / duration, 1.0);
            current_target_pos = home_position_ + (total_error * progress);
            
            if (progress >= 1.0) {
                state_ = WAIT_AT_RED;
                elapsed_time_ = 0.0;
            }
            break;
        }

        case WAIT_AT_RED: {
            current_target_pos = target_position_;
            if (elapsed_time_ > 1.5) { 
                state_ = RETURN_HOME_FINAL;
                elapsed_time_ = 0.0;
            }
            break;
        }

        case RETURN_HOME_FROM_RED: {
            Eigen::Vector3d total_error = home_position_ - target_position_;
            double duration = total_error.norm() / speed_limit;
            double progress = std::min(elapsed_time_ / duration, 1.0);
            current_target_pos = target_position_ + (total_error * progress);
            
            if (progress >= 1.0) {
                // Prepare the Red Target before switching states
                //std::lock_guard<std::mutex> lock(target_mutex_);
                //target_position_ = red_target_pos_;
                // target_position_.z() += 0.02; // Safety offset
                
                state_ = WAIT_FOR_GLOW;
                elapsed_time_ = 0.0;
                RCLCPP_INFO(get_node()->get_logger(), "Moving Home from Red Button...");
            }
            break;
        }

        case WAIT_FOR_GLOW: {
            current_target_pos = target_position_;    
            if(red_glow_received_){
                target_position_ = red_target_pos_;
                state_ = MOVE_TO_GLOW;
            }
            if(blue_glow_received_){
                target_position_ = blue_target_pos_;
                state_ = MOVE_TO_GLOW;
            }  
            
            break;
        }

        case MOVE_TO_GLOW: {
            Eigen::Vector3d total_error = target_position_ - home_position_;
            double duration = total_error.norm() / speed_limit;
            double progress = std::min(elapsed_time_ / duration, 1.0);
            current_target_pos = home_position_ + (total_error * progress);
            
            if (progress >= 1.0) {
                state_ = WAIT_AT_GLOW;
                elapsed_time_ = 0.0;
            }
            break;
        }

        case WAIT_AT_GLOW: {
            current_target_pos = target_position_;
            if (elapsed_time_ > 1.5) { 
                state_ = RETURN_HOME_FINAL;
                elapsed_time_ = 0.0;
            }
            break;
        }

        case RETURN_HOME_FINAL: {
            Eigen::Vector3d total_error = home_position_ - target_position_;
            double duration = total_error.norm() / speed_limit;
            double progress = std::min(elapsed_time_ / duration, 1.0);
            current_target_pos = target_position_ + (total_error * progress);
            
            if (progress >= 1.0) {
                state_ = COMPLETED;
                RCLCPP_INFO(get_node()->get_logger(), "Full sequence complete. Finished all tests.");
            }
            break;
        }
        
        case COMPLETED: {
            current_target_pos = home_position_;
            break;
        } 
        
    }
    //----

    // Set the command
    if (franka_cartesian_pose_->setCommand(current_target_quat, current_target_pos)) {
        return controller_interface::return_type::OK;
    } else {
        RCLCPP_FATAL(get_node()->get_logger(),
                    "Set command failed. Did you activate the elbow command interface?");
        return controller_interface::return_type::ERROR;
    }
  }
}

CallbackReturn CartesianPoseExampleController::on_init() {
  franka_cartesian_pose_ =
      std::make_unique<franka_semantic_components::FrankaCartesianPoseInterface>(
          franka_semantic_components::FrankaCartesianPoseInterface(k_elbow_activated_));
  return CallbackReturn::SUCCESS;
}

CallbackReturn CartesianPoseExampleController::on_configure(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  // set collision behaviour (equal to cartesian_pose_example_controller.cpp)
  auto client = get_node()->create_client<franka_msgs::srv::SetFullCollisionBehavior>(
      "service_server/set_full_collision_behavior");

    if (!client->service_is_ready()) {
        RCLCPP_WARN(get_node()->get_logger(), "Collision service not available (likely in simulation). Skipping.");
    } else {
        auto request = DefaultRobotBehavior::getDefaultCollisionBehaviorRequest();

        auto future_result = client->async_send_request(request);
        future_result.wait_for(robot_utils::time_out);

        auto success = future_result.get();
        if (!success) {
            RCLCPP_FATAL(get_node()->get_logger(), "Failed to set default collision behavior.");
            return CallbackReturn::ERROR;
        } else {
            RCLCPP_INFO(get_node()->get_logger(), "Default collision behavior set.");
        }
    }


  auto parameters_client =
      std::make_shared<rclcpp::AsyncParametersClient>(get_node(), "robot_state_publisher");
  parameters_client->wait_for_service();

  auto future = parameters_client->get_parameters({"robot_description"});
  auto result = future.get();
  if (!result.empty()) {
    robot_description_ = result[0].value_to_string();
  } else {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to get robot_description parameter.");
  }

  robot_type_ =
      robot_utils::getRobotNameFromDescription(robot_description_, get_node()->get_logger());


  // custom code -----
  auto node = get_node();
  
  // Initialize Subscriber
  blue_sub_ = node->create_subscription<geometry_msgs::msg::PointStamped>(
    "detected_blue_button", 10,
    [this](const geometry_msgs::msg::PointStamped::SharedPtr msg) {
        // Use a mutex to prevent the update loop from reading while write
        std::lock_guard<std::mutex> lock(target_mutex_);
        if (state_ == IDLE) { // Only accept new goals when finished with previous one
            blue_target_pos_ << msg->point.x, msg->point.y, msg->point.z;
            blue_goal_received_ = true;
        }
    });

  red_sub_ = node->create_subscription<geometry_msgs::msg::PointStamped>(
    "detected_red_button", 10,
    [this](const geometry_msgs::msg::PointStamped::SharedPtr msg) {
        // Use a mutex to prevent the update loop from reading while write
        std::lock_guard<std::mutex> lock(target_mutex_);
        if (state_ == IDLE) { // Only accept new goals when finished with previous one
            red_target_pos_ << msg->point.x, msg->point.y, msg->point.z;
            red_goal_received_ = true;
        }
    });

    glow_sub_ = node->create_subscription<std_msgs::msg::String>(
    "detected_glow_button", 10,
    [this](const std_msgs::msg::String::SharedPtr msg) {
        // Use a mutex to prevent the update loop from reading while write
        std::lock_guard<std::mutex> lock(target_mutex_);
        if (state_ == IDLE) { // Only accept new goals when finished with previous one
            if (msg->data == "red") {
                red_glow_received_ = true;
            } else if (msg->data == "blue") {
                blue_glow_received_ = true;
            } else {
                red_glow_received_ = false;
                blue_glow_received_ = false;
            }
        }
    });

    service_ = node->create_service<std_srvs::srv::SetBool>(
        "toggle_taskboard_controller", 
        std::bind(&CartesianPoseExampleController::handle_service, this, std::placeholders::_1, std::placeholders::_2)
    );
  //----
  return CallbackReturn::SUCCESS;
}

CallbackReturn CartesianPoseExampleController::on_activate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  initialization_flag_ = true;
  franka_cartesian_pose_->assign_loaned_command_interfaces(command_interfaces_);
  franka_cartesian_pose_->assign_loaned_state_interfaces(state_interfaces_);
  elapsed_time_ = 0.0;
  
  // custom code ----
  std::tie(home_orientation_, home_position_) =
        franka_cartesian_pose_->getCurrentOrientationAndTranslation();
  RCLCPP_INFO(get_node()->get_logger(), "Stored home orientation and position.");
  

  state_ = IDLE;
  red_goal_received_ = false;
  blue_goal_received_ = false;
  // ----
  
  return CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn CartesianPoseExampleController::on_deactivate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  franka_cartesian_pose_->release_interfaces();
  return CallbackReturn::SUCCESS;
}

void CartesianPoseExampleController::handle_service(
    const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
    std::shared_ptr<std_srvs::srv::SetBool::Response> response) 
{
    active_flag_ = request->data;
    response->success = true;
    response->message = active_flag_ ? "System Activated" : "System Deactivated";
    
    RCLCPP_INFO(get_node()->get_logger(), "Flag set to: %s", active_flag_ ? "True" : "False");
}


}  // namespace franka_example_controllers

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(taskboard_exercise::CartesianPoseExampleController,
                       controller_interface::ControllerInterface)