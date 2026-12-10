#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "sentinel_tether_planner/tether_rule.hpp"

using sentinel_tether_planner::Point;
using sentinel_tether_planner::TetherLimits;
using sentinel_tether_planner::Verdict;
using sentinel_tether_planner::judge;

static std::uint64_t generator_state = 20261203ULL;

static double uniform(double low, double high)
{
  generator_state = generator_state * 6364136223846793005ULL + 1442695040888963407ULL;
  const double unit = static_cast<double>(generator_state >> 11) / 9007199254740992.0;
  return low + (high - low) * unit;
}

static void fail(const char * law, const char * what, const TetherLimits & limits, double start_r, double goal_r,
  double length, bool known, double estimate, Verdict verdict)
{
  std::fprintf(stderr,
    "%s violated: %s (installed=%d max=%.3f margin=%.3f slack=%.3f start %.3f m and goal %.3f m from the anchor, "
    "path %.3f m, estimate %s %.3f, verdict %d)\n",
    law, what, limits.installed ? 1 : 0, limits.max_length_m, limits.margin_m, limits.slack_factor, start_r, goal_r,
    length, known ? "known" : "unknown", estimate, static_cast<int>(verdict));
  std::exit(1);
}

static void check_case(const TetherLimits & limits, const std::vector<Point> & path, bool known, double estimate)
{
  const Verdict verdict = judge(limits, path, known, estimate);
  double length = 0.0;
  for (std::size_t index = 1; index < path.size(); ++index) {
    length += std::sqrt(std::pow(path[index].x - path[index - 1].x, 2) + std::pow(path[index].y - path[index - 1].y, 2));
  }
  if (!limits.installed || path.empty()) {
    if (verdict != Verdict::ACCEPT) {fail("P1", "a path was refused with no tether or no path", limits, 0, 0, length, known, estimate, verdict);}
    return;
  }
  const double start_r = std::sqrt(std::pow(path.front().x - limits.anchor_x, 2) + std::pow(path.front().y - limits.anchor_y, 2));
  const double goal_r = std::sqrt(std::pow(path.back().x - limits.anchor_x, 2) + std::pow(path.back().y - limits.anchor_y, 2));
  const double usable = limits.max_length_m - limits.margin_m;
  if (goal_r <= start_r) {
    if (verdict != Verdict::ACCEPT) {fail("P2", "a homeward path was refused", limits, start_r, goal_r, length, known, estimate, verdict);}
    return;
  }
  if (goal_r * limits.slack_factor > usable) {
    if (verdict != Verdict::REFUSE_OUT_OF_REACH) {fail("P3", "a goal out of reach was not refused as out of reach", limits, start_r, goal_r, length, known, estimate, verdict);}
    return;
  }
  const bool room = known && estimate + limits.slack_factor * length <= usable;
  if (room && verdict != Verdict::ACCEPT) {fail("P4", "an outward path with room was refused", limits, start_r, goal_r, length, known, estimate, verdict);}
  if (!room && verdict == Verdict::ACCEPT) {fail("P4", "an outward path without room was accepted", limits, start_r, goal_r, length, known, estimate, verdict);}
  if (!room && !known && verdict != Verdict::REFUSE_LENGTH_UNKNOWN) {fail("P4", "an unknown length was not named as the reason", limits, start_r, goal_r, length, known, estimate, verdict);}
  if (!room && known && verdict != Verdict::REFUSE_TOO_LONG) {fail("P4", "a too long path was not named as the reason", limits, start_r, goal_r, length, known, estimate, verdict);}
}

int main(int argument_count, char ** arguments)
{
  const long cases = argument_count > 1 ? std::atol(arguments[1]) : 3000000L;
  for (long index = 0; index < cases; ++index) {
    TetherLimits limits;
    limits.installed = uniform(0.0, 1.0) < 0.8;
    limits.anchor_x = uniform(-2.0, 2.0);
    limits.anchor_y = uniform(-2.0, 2.0);
    limits.max_length_m = uniform(2.0, 12.0);
    limits.margin_m = uniform(0.0, 1.5);
    limits.slack_factor = uniform(1.0, 1.4);
    std::vector<Point> path;
    const int points = static_cast<int>(uniform(0.0, 7.99));
    const double spread = uniform(0.2, 12.0);
    for (int point = 0; point < points; ++point) {
      path.push_back(Point{limits.anchor_x + uniform(-spread, spread), limits.anchor_y + uniform(-spread, spread)});
    }
    const bool known = uniform(0.0, 1.0) < 0.75;
    const double estimate = uniform(0.0, 12.0);
    check_case(limits, path, known, estimate);
  }
  const TetherLimits shipped{true, 0.0, 0.0, 10.0, 1.0, 1.1};
  check_case(shipped, {Point{1.0, 0.0}, Point{1.0, 0.0}}, false, 0.0);
  check_case(shipped, {Point{2.0, 0.0}, Point{1.0, 0.0}}, false, 99.0);
  check_case(shipped, {Point{0.0, 0.0}, Point{9.0 / 1.1, 0.0}}, true, 0.0);
  check_case(shipped, {Point{0.0, 0.0}, Point{9.0 / 1.1 + 0.001, 0.0}}, true, 0.0);
  check_case(shipped, {Point{0.0, 0.0}, Point{2.0, 0.0}}, true, 9.0 - 2.2);
  check_case(shipped, {Point{0.0, 0.0}, Point{2.0, 0.0}}, true, 9.0 - 2.2 + 0.001);
  check_case(shipped, {Point{0.0, 0.0}, Point{2.0, 0.0}}, false, 0.0);
  std::printf("all tether planner laws hold: %ld random paths (seed 20261203) and 7 boundary cases\n", cases);
  return 0;
}
