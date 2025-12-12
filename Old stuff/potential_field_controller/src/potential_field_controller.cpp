#include "potential_field_controller/potential_field_controller.hpp"
#include "pluginlib/class_list_macros.hpp"
// In potential_field_controller.hpp (under the existing includes)
#include "tf2/utils.h"
#include "angles/angles.h" // FIX: Include this for normalize_angle

namespace potential_field_controller
{

using nav2_util::declare_parameter_if_not_declared;

// Note: The 'override' keyword is NOT used in the .cpp definition
void PotentialFieldController::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  plugin_name_ = name;
  costmap_ros_ = costmap_ros;
  costmap_ = costmap_ros_->getCostmap();
  auto node = parent.lock();
  clock_ = node->get_clock();

  // (Optional) Suppress unused parameter warning if you don't use 'tf'
  (void)tf;

  // Declare and retrieve parameters
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".attractive_gain", rclcpp::ParameterValue(1.0));
  node->get_parameter(plugin_name_ + ".attractive_gain", attractive_gain_);
    
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".repulsive_gain", rclcpp::ParameterValue(10.0));
  node->get_parameter(plugin_name_ + ".repulsive_gain", repulsive_gain_);
    
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".max_repulsion_distance", rclcpp::ParameterValue(1.0));
  node->get_parameter(plugin_name_ + ".max_repulsion_distance", max_repulsion_distance_);
    
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".desired_linear_vel", rclcpp::ParameterValue(0.5));
  node->get_parameter(plugin_name_ + ".desired_linear_vel", desired_linear_vel_);

  declare_parameter_if_not_declared(
    node, plugin_name_ + ".lookahead_dist", rclcpp::ParameterValue(0.8));
  node->get_parameter(plugin_name_ + ".lookahead_dist", lookahead_dist_);
    
  RCLCPP_INFO(
    rclcpp::get_logger("PotentialFieldController"),
    "Configured with attractive_gain: %f, repulsive_gain: %f, max_repulsion_distance: %f",
    attractive_gain_, repulsive_gain_, max_repulsion_distance_);
}

// FIX 1: Implementation of the missing pure virtual function (setSpeedLimit)
void PotentialFieldController::setSpeedLimit(
  const double & speed_limit, const bool & percentage)
{
  // Implementation (can be left empty for basic functionality)
}

void PotentialFieldController::cleanup()
{
  RCLCPP_INFO(rclcpp::get_logger("PotentialFieldController"), "Cleaning up.");
  global_plan_.poses.clear();
}

void PotentialFieldController::activate()
{
  RCLCPP_INFO(rclcpp::get_logger("PotentialFieldController"), "Activating.");
}

void PotentialFieldController::deactivate()
{
  RCLCPP_INFO(rclcpp::get_logger("PotentialFieldController"), "Deactivating.");
}

void PotentialFieldController::setPlan(const nav_msgs::msg::Path & path)
{
  global_plan_ = path;
}

geometry_msgs::msg::PoseStamped PotentialFieldController::getLookAheadPoint(
  const geometry_msgs::msg::PoseStamped & current_pose)
{
  // Simple lookahead: find the point on the path closest to the lookahead distance
  for (size_t i = 0; i < global_plan_.poses.size(); i++) {
    const auto & plan_pose = global_plan_.poses[i];
    double dx = plan_pose.pose.position.x - current_pose.pose.position.x;
    double dy = plan_pose.pose.position.y - current_pose.pose.position.y;
    double dist = std::hypot(dx, dy);

    if (dist > lookahead_dist_) {
      return plan_pose;
    }
  }
  // If robot is close to the end, return the last point
  return global_plan_.poses.back();
}

void PotentialFieldController::computeAttractiveForce(
  const geometry_msgs::msg::PoseStamped & current_pose,
  double & fx, double & fy)
{
  if (global_plan_.poses.empty()) {
    fx = 0.0; fy = 0.0;
    return;
  }
    
  geometry_msgs::msg::PoseStamped lookahead_pose = getLookAheadPoint(current_pose);

  double dx = lookahead_pose.pose.position.x - current_pose.pose.position.x;
  double dy = lookahead_pose.pose.position.y - current_pose.pose.position.y;
  double dist = std::hypot(dx, dy);

  // Attractive Force (proportional to distance)
  fx = attractive_gain_ * dx; 
  fy = attractive_gain_ * dy;
}

void PotentialFieldController::computeRepulsiveForce(
  const geometry_msgs::msg::PoseStamped & current_pose,
  double & fx, double & fy)
{
  fx = 0.0; fy = 0.0;
    
  // Get robot's map coordinates
  unsigned int mx, my;
  costmap_->worldToMap(current_pose.pose.position.x, current_pose.pose.position.y, mx, my);
    
  // Define search radius (in cells)
  double search_radius_cells = max_repulsion_distance_ / costmap_->getResolution();
  int radius = static_cast<int>(std::ceil(search_radius_cells));
    
  // Iterate over a square region around the robot in the costmap
  for (int cy = -radius; cy <= radius; ++cy) {
    for (int cx = -radius; cx <= radius; ++cx) {
      // 1. Cast to int to allow negative results during calculation
      int search_mx_int = static_cast<int>(mx) + cx;
      int search_my_int = static_cast<int>(my) + cy;

      // 2. Perform bounds checking on the signed integers
      if (search_mx_int < 0 || search_my_int < 0 ||
          search_mx_int >= static_cast<int>(costmap_->getSizeInCellsX()) ||
          search_my_int >= static_cast<int>(costmap_->getSizeInCellsY())) 
      {
          continue;
      }

      // 3. Safe to cast back to unsigned for costmap access
      unsigned int search_mx = static_cast<unsigned int>(search_mx_int);
      unsigned int search_my = static_cast<unsigned int>(search_my_int);

      unsigned char cost = costmap_->getCost(search_mx, search_my);
      if (cost >= nav2_costmap_2d::LETHAL_OBSTACLE) {
        // Obstacle found, get its world coordinates
        double ox, oy;
        costmap_->mapToWorld(search_mx, search_my, ox, oy);

        double dx = current_pose.pose.position.x - ox;
        double dy = current_pose.pose.position.y - oy;
        double dist = std::hypot(dx, dy);
            
        if (dist < 0.1) { dist = 0.1; } // Avoid division by zero
            
        if (dist < max_repulsion_distance_) {
          // Calculate potential (inverse distance) and its magnitude
          // F_rep = k_rep * (1/dist - 1/max_dist) * (1/dist^2) * unit_vector away
          double magnitude = repulsive_gain_ * (1.0/dist - 1.0/max_repulsion_distance_) * (1.0/std::pow(dist, 2));
                
          double angle = std::atan2(dy, dx);
          fx += magnitude * std::cos(angle);
          fy += magnitude * std::sin(angle);
        }
      }
    }
  }
}

geometry_msgs::msg::TwistStamped PotentialFieldController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * goal_checker)
{
  geometry_msgs::msg::TwistStamped cmd_vel;
  cmd_vel.header.frame_id = pose.header.frame_id;
  cmd_vel.header.stamp = clock_->now();

  if (global_plan_.poses.empty()) {
    return cmd_vel;
  }
    
  // Check if goal is reached (using correct 3-argument signature)
  if (goal_checker && goal_checker->isGoalReached(pose.pose, global_plan_.poses.back().pose, velocity)) {
    return cmd_vel; // Return zero velocity
  }

  double fx_att = 0.0, fy_att = 0.0;
  computeAttractiveForce(pose, fx_att, fy_att);

  double fx_rep = 0.0, fy_rep = 0.0;
  computeRepulsiveForce(pose, fx_rep, fy_rep);

  double fx_net = fx_att + fx_rep;
  double fy_net = fy_att + fy_rep; 
  double net_angle = std::atan2(fy_net, fx_net);
    
  // 1. Calculate desired angular velocity (omega_z)
  // Get current robot yaw
  double robot_yaw = tf2::getYaw(pose.pose.orientation);
    
  // Calculate the angle error (difference between net force angle and robot yaw)
  double angle_error = net_angle - robot_yaw;
  angle_error = angles::normalize_angle(angle_error);

  // Simple P-controller for angular velocity
  double k_omega = 3.0; 
  cmd_vel.twist.angular.z = k_omega * angle_error;
    
  // Limit angular velocity
  double max_ang_vel = 1.0; 
  if (std::abs(cmd_vel.twist.angular.z) > max_ang_vel) {
    cmd_vel.twist.angular.z = std::copysign(max_ang_vel, cmd_vel.twist.angular.z);
  }

  // 2. Calculate desired linear velocity (vx)
  // Scale linear velocity based on alignment and net force magnitude, but limited by desired_linear_vel
  double linear_vel_scaling = std::max(0.0, std::cos(angle_error)); // Stops/slows down if misaligned
  // double net_force_magnitude = std::hypot(fx_net, fy_net); // Not strictly needed for scaling logic here
    
  // Simple scaling logic (can be adjusted)
  cmd_vel.twist.linear.x = desired_linear_vel_ * linear_vel_scaling;

  // Add a final check to stop if the goal is very close and alignment is good
  double dist_to_goal = std::hypot(global_plan_.poses.back().pose.position.x - pose.pose.position.x, 
                                   global_plan_.poses.back().pose.position.y - pose.pose.position.y);
  if (dist_to_goal < 0.2) {
    cmd_vel.twist.linear.x *= dist_to_goal / 0.2; // Slow down
  }

  return cmd_vel;
}

} // namespace potential_field_controller

// Register this plugin for use in Nav2
PLUGINLIB_EXPORT_CLASS(
  potential_field_controller::PotentialFieldController,
  nav2_core::Controller)