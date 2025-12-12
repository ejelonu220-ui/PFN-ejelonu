#ifndef POTENTIAL_FIELD_CONTROLLER__POTENTIAL_FIELD_CONTROLLER_HPP_
#define POTENTIAL_FIELD_CONTROLLER__POTENTIAL_FIELD_CONTROLLER_HPP_

#include <string>
#include <vector>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "nav2_core/controller.hpp"
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_util/geometry_utils.hpp"
#include "nav2_util/node_utils.hpp"
#include "tf2/utils.h"

namespace potential_field_controller
{

class PotentialFieldController : public nav2_core::Controller
{
public:
  // Required Nav2 API methods
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;
    
  void cleanup() override;
  void activate() override;
  void deactivate() override;

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;

  void setPlan(const nav_msgs::msg::Path & path) override;

  // FIX 1: Implementation of the missing pure virtual function
  void setSpeedLimit(const double & speed_limit, const bool & percentage) override; 

protected:
  // --- Potential Field Specific Methods ---
    
  /**
    * @brief Calculates the attractive force vector towards the goal point.
    */
  void computeAttractiveForce(
    const geometry_msgs::msg::PoseStamped & current_pose,
    double & fx, double & fy);

  /**
    * @brief Calculates the total repulsive force vector from obstacles in the costmap.
    */
  void computeRepulsiveForce(
    const geometry_msgs::msg::PoseStamped & current_pose,
    double & fx, double & fy);

  /**
    * @brief Selects a path point within a lookahead distance from the robot.
    */
  geometry_msgs::msg::PoseStamped getLookAheadPoint(
    const geometry_msgs::msg::PoseStamped & current_pose);

  // --- Member Variables ---
  std::string plugin_name_;
  rclcpp::Clock::SharedPtr clock_;
  nav_msgs::msg::Path global_plan_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  nav2_costmap_2d::Costmap2D * costmap_;
    
  // Potential Field Parameters
  double attractive_gain_;
  double repulsive_gain_;
  double max_repulsion_distance_;
  double desired_linear_vel_;
  double lookahead_dist_;
};

} // namespace potential_field_controller

#endif // POTENTIAL_FIELD_CONTROLLER__POTENTIAL_FIELD_CONTROLLER_HPP_