# sentinel_tether

Estimates how much tether is paid out and publishes it on `/tether/paid_out_estimate_m`;
`/tether/status` says whether a tether is installed.

**No tether is installed** (`config/tether.yaml`: `installed: false`), so the node publishes
`installed=false` and no length.

There is no sensor on the spool. The estimate is the length of the mission's breadcrumb trail
(`/mission/trail`) plus the stretch from the last breadcrumb to the robot, times `slack_factor`
(1.1). It is an estimate from the path driven, not a measurement: a tether that snags, or a
spool that pays out freely, makes it wrong. The mission turns for home when the estimate
reaches 9 m (`tether_return_m` in `sentinel_mission/config/mission.yaml`) for the 10 m spool.

Laws and checks: [LAWS.md](LAWS.md), `sh verification/run.sh` (all three laws hold over
300,000 seeded random trails; 5 planted bugs rejected, each by its own law; label: reproduced
on the real code, bounded).

The tether-aware Nav2 planner that uses this estimate is in `sentinel_tether_planner`: built,
switched off, never loaded.
