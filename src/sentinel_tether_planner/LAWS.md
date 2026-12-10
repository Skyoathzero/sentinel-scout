# Laws for the tether-aware planner

Written on 2026-12-03, before the code. Each law is a property of `judge()` in
`include/sentinel_tether_planner/tether_rule.hpp`, the ROS-free rule that decides whether a
planned path may be used. The Nav2 plugin around it plans with NavFn, asks `judge()`, and
either returns NavFn's path unchanged or refuses to plan.

Words: the **anchor** is where the tether is fixed. The **usable length** is
`max_length_m − margin_m`. A path is **homeward** if its last point is no farther from the
anchor than its first point, otherwise **outward**.

| # | Law |
|---|-----|
| P1 | **No tether, no opinion.** If no tether is installed, or the path is empty, the verdict is ACCEPT. |
| P2 | **The way home is never refused.** With a tether installed, a homeward path is accepted, whether or not the length estimate is known and whatever it says. |
| P3 | **Out of reach is refused.** With a tether installed, an outward path whose last point is farther from the anchor than the usable length divided by the slack factor is refused as OUT_OF_REACH: a taut tether could not get there. |
| P4 | **Going out needs room.** With a tether installed, an outward path within reach is accepted exactly when the paid-out estimate is known and `estimate + slack_factor × path length` is at most the usable length. Otherwise it is refused: LENGTH_UNKNOWN if there is no estimate, TOO_LONG if there is. |

Checked by `verification/check_rule.cpp`, compiled on the host against the same header, over
seeded random paths and the boundary cases, with planted bugs in `verification/mutants.py`.
