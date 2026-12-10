# Laws for the tether length estimate

Written on 2026-12-03. Each law is a property of `sentinel_tether/tether_core.py`. There is no
sensor on the spool: the length is an estimate from the path the robot drove (the mission's
breadcrumb trail plus the stretch from the last breadcrumb to the robot), times a slack factor.
The file was put on disk a few minutes after the first version of the core, in the same sitting.

| # | Law |
|---|-----|
| T1 | **No estimate without a tether.** The estimate is nothing unless a tether is installed, the slack factor is at least 1, the trail has at least one point and the robot's pose is known. |
| T2 | **Never shorter than the tether can be.** An estimate is at least the straight-line distance from the first trail point (home) to the robot, and at least the length of the trail itself. |
| T3 | **Dropping a breadcrumb changes nothing.** Adding the robot's present pose to the end of the trail leaves the estimate unchanged. |

Checked by `verification/check_laws.py` over seeded random trails, with planted bugs in
`verification/mutants.py`.
