#ifndef SENTINEL_TETHER_PLANNER__TETHER_RULE_HPP_
#define SENTINEL_TETHER_PLANNER__TETHER_RULE_HPP_

#include <cmath>
#include <cstddef>
#include <vector>

namespace sentinel_tether_planner
{

struct Point
{
  double x;
  double y;
};

struct TetherLimits
{
  bool installed;
  double anchor_x;
  double anchor_y;
  double max_length_m;
  double margin_m;
  double slack_factor;
};

enum class Verdict
{
  ACCEPT,
  REFUSE_OUT_OF_REACH,
  REFUSE_TOO_LONG,
  REFUSE_LENGTH_UNKNOWN
};

inline double distance_m(const Point & first, const Point & second)
{
  return std::hypot(first.x - second.x, first.y - second.y);
}

inline double path_length_m(const std::vector<Point> & path)
{
  double total = 0.0;
  for (std::size_t index = 1; index < path.size(); ++index) {
    total += distance_m(path[index - 1], path[index]);
  }
  return total;
}

inline double usable_length_m(const TetherLimits & limits)
{
  return limits.max_length_m - limits.margin_m;
}

inline Verdict judge(
  const TetherLimits & limits, const std::vector<Point> & path,
  bool estimate_known, double paid_out_estimate_m)
{
  if (!limits.installed || path.empty()) {
    return Verdict::ACCEPT;
  }
  const Point anchor{limits.anchor_x, limits.anchor_y};
  const double start_from_anchor = distance_m(path.front(), anchor);
  const double goal_from_anchor = distance_m(path.back(), anchor);
  if (goal_from_anchor <= start_from_anchor) {
    return Verdict::ACCEPT;
  }
  if (goal_from_anchor * limits.slack_factor > usable_length_m(limits)) {
    return Verdict::REFUSE_OUT_OF_REACH;
  }
  if (!estimate_known) {
    return Verdict::REFUSE_LENGTH_UNKNOWN;
  }
  if (paid_out_estimate_m + limits.slack_factor * path_length_m(path) > usable_length_m(limits)) {
    return Verdict::REFUSE_TOO_LONG;
  }
  return Verdict::ACCEPT;
}

inline const char * verdict_text(Verdict verdict)
{
  switch (verdict) {
    case Verdict::ACCEPT: return "accepted";
    case Verdict::REFUSE_OUT_OF_REACH: return "the goal is farther from the anchor than the tether reaches";
    case Verdict::REFUSE_TOO_LONG: return "the path would pay out more tether than there is";
    case Verdict::REFUSE_LENGTH_UNKNOWN: return "the tether length paid out is unknown";
  }
  return "unknown verdict";
}

}  // namespace sentinel_tether_planner

#endif  // SENTINEL_TETHER_PLANNER__TETHER_RULE_HPP_
