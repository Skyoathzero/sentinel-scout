#ifndef SENTINEL_TETHER_PLANNER__TETHER_AWARE_PLANNER_HPP_
#define SENTINEL_TETHER_PLANNER__TETHER_AWARE_PLANNER_HPP_

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_navfn_planner/navfn_planner.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sentinel_tether_planner/tether_rule.hpp"

namespace sentinel_tether_planner
{

class TetherAwarePlanner : public nav2_core::GlobalPlanner
{
public:
  TetherAwarePlanner() = default;
  ~TetherAwarePlanner() override = default;

  void configure(
    const nav2::LifecycleNode::WeakPtr & parent,
    std::string name, nav2::TransformBuffer::SharedPtr tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;
  void cleanup() override;
  void activate() override;
  void deactivate() override;
  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    const std::vector<geometry_msgs::msg::PoseStamped> & viapoints,
    std::function<bool()> cancel_checker) override;

private:
  nav2_navfn_planner::NavfnPlanner navfn_;
  TetherLimits limits_{false, 0.0, 0.0, 10.0, 1.0, 1.1};
  rclcpp::Logger logger_{rclcpp::get_logger("TetherAwarePlanner")};
  rclcpp::Clock::SharedPtr clock_;
  std::shared_ptr<void> estimate_subscription_;
  std::atomic<double> paid_out_estimate_m_{0.0};
  std::atomic<std::int64_t> estimate_seen_at_ns_{0};
};

}  // namespace sentinel_tether_planner

#endif  // SENTINEL_TETHER_PLANNER__TETHER_AWARE_PLANNER_HPP_
