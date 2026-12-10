#include "sentinel_tether_planner/tether_aware_planner.hpp"

#include <stdexcept>

#include "nav2_core/planner_exceptions.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "std_msgs/msg/float32.hpp"

namespace sentinel_tether_planner
{

static const std::int64_t ESTIMATE_FRESH_NS = 3000000000LL;
static const char ESTIMATE_TOPIC[] = "/tether/paid_out_estimate_m";

void TetherAwarePlanner::configure(
  const nav2::LifecycleNode::WeakPtr & parent,
  std::string name, nav2::TransformBuffer::SharedPtr tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  navfn_.configure(parent, name, tf, costmap_ros);
  auto node = parent.lock();
  if (!node) {
    throw std::runtime_error("TetherAwarePlanner: the planner server is gone");
  }
  logger_ = node->get_logger();
  clock_ = node->get_clock();
  limits_.installed = node->declare_or_get_parameter(name + ".tether_installed", false);
  limits_.anchor_x = node->declare_or_get_parameter(name + ".tether_anchor_x", 0.0);
  limits_.anchor_y = node->declare_or_get_parameter(name + ".tether_anchor_y", 0.0);
  limits_.max_length_m = node->declare_or_get_parameter(name + ".tether_max_length_m", 10.0);
  limits_.margin_m = node->declare_or_get_parameter(name + ".tether_margin_m", 1.0);
  limits_.slack_factor = node->declare_or_get_parameter(name + ".tether_slack_factor", 1.1);
  if (limits_.slack_factor < 1.0 || limits_.margin_m < 0.0 || limits_.max_length_m <= limits_.margin_m) {
    throw std::runtime_error("TetherAwarePlanner: slack factor below 1, negative margin, or no usable length");
  }
  estimate_subscription_ = node->create_subscription<std_msgs::msg::Float32>(
    ESTIMATE_TOPIC,
    [this](const std_msgs::msg::Float32::SharedPtr message) {
      if (std::isfinite(message->data)) {
        paid_out_estimate_m_.store(static_cast<double>(message->data));
        estimate_seen_at_ns_.store(clock_->now().nanoseconds());
      }
    });
  RCLCPP_INFO(
    logger_, "Tether-aware planner on NavFn: tether %s, anchor (%.2f, %.2f), %.1f m minus %.1f m margin, slack %.2f",
    limits_.installed ? "installed" : "not installed (every NavFn path is passed on)",
    limits_.anchor_x, limits_.anchor_y, limits_.max_length_m, limits_.margin_m, limits_.slack_factor);
}

void TetherAwarePlanner::cleanup()
{
  estimate_subscription_.reset();
  navfn_.cleanup();
}

void TetherAwarePlanner::activate()
{
  navfn_.activate();
}

void TetherAwarePlanner::deactivate()
{
  navfn_.deactivate();
}

nav_msgs::msg::Path TetherAwarePlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal,
  const std::vector<geometry_msgs::msg::PoseStamped> & viapoints,
  std::function<bool()> cancel_checker)
{
  nav_msgs::msg::Path path = navfn_.createPlan(start, goal, viapoints, cancel_checker);
  std::vector<Point> points;
  points.reserve(path.poses.size());
  for (const auto & pose : path.poses) {
    points.push_back(Point{pose.pose.position.x, pose.pose.position.y});
  }
  const std::int64_t seen_at_ns = estimate_seen_at_ns_.load();
  const bool estimate_known = seen_at_ns != 0 && clock_->now().nanoseconds() - seen_at_ns <= ESTIMATE_FRESH_NS;
  const Verdict verdict = judge(limits_, points, estimate_known, paid_out_estimate_m_.load());
  if (verdict != Verdict::ACCEPT) {
    throw nav2_core::NoValidPathCouldBeFound(std::string("Tether: ") + verdict_text(verdict));
  }
  return path;
}

}  // namespace sentinel_tether_planner

PLUGINLIB_EXPORT_CLASS(sentinel_tether_planner::TetherAwarePlanner, nav2_core::GlobalPlanner)
