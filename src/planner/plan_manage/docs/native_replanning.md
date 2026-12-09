# Native continuous replanning (experimental)

Enable `fsm/native_replanning_enabled=true` and leave `fsm/scheduled_handoff_enabled=false`. When using NGD's common launch, use `native_replanning_enabled:=true scheduled_handoff_enabled:=false`. Both modes cannot be enabled together. The same native flag is passed to the trajectory server so a yaw-only scan after flight holds the preceding endpoint position.

The initial trajectory without a predecessor uses odometry. Thereafter, the global search start and the local P/V/A boundary use the previously published B-spline, sampled at the current command time. An expired spline is sampled at its endpoint with zero velocity and acceleration, matching the trajectory server. Geometry may be reinitialized from a new global reference or local A* without changing the boundary source. Strict route lookahead still fits its outbound global geometry from the required waypoint, but the executable local spline starts from the running command.

A new goal is prepared transactionally using the existing continuation mechanism, including goals received while holding a completed endpoint. No new-goal clearing message is sent for such a join. The old command remains active during optimization. After optimization, the first three control points are corrected with the latest old-spline P/V/A and existing hard kinematic/collision validation must pass before publication. Failed replacements follow the existing non-scheduled retry/hold/recovery policy. Periodic replanning and optional trajectory retention obey the original settings (including retain_safe_trajectory); native mode does not force retention. Native boundary sampling checks predecessor validity and sensing freshness but does not impose a separate tracking-error gate. Existing safety and feasibility checks remain in effect.

No ordinary restart substitutes measured P/V/A for a present predecessor. Missing prior commands (startup or Offboard reset), genuine safety stops, and independent controller resets are not guaranteed seamless. Odometry is still required for safety and tracking checks. Immediate publication has finite validation/transport latency, and no server acknowledgement protocol for immediate trajectories; exact continuity at actual receive time is not guaranteed. Validate in simulation before hardware flight.

## Simulation acceptance tests

1. First goal: initial COLD seed; no previous command.
2. Long goal: periodic HOT replans; check position/velocity/acceleration and trajectory IDs on /position_cmd; no /ego/new_goal during replans.
3. While moving, send a new 3D goal, then a 2D goal: prior command continues until a validated replacement; [NATIVE] diagnostics; no artificial hold.
4. Queue next waypoint and send a route: check measured passage gates remain active, and that each successful local continuation uses predecessor P/V/A.
5. Send a goal after endpoint hold: P equals held endpoint and V/A are zero, regardless of small measured pose error.
6. Reject a replacement with an unreachable goal: verify the ordinary non-scheduled retry/hold/recovery policy; collision/Offboard loss still triggers existing safety behavior.
7. Introduce slow optimization, stale sensing or an unsafe predecessor: verify no ordinary odometry substitution while the predecessor exists, and existing safety handling rather than unsafe continuation.
8. Check scan after endpoint hold and then new navigation goal. Verify that native scan holds the endpoint rather than changing translation to measured odometry.
9. Repeat with native disabled to check unchanged legacy behavior. Both native and scheduled enabled must fail startup with explicit configuration error.

Compare /ego/goal_status, /planning/bspline, /ego/new_goal and /position_cmd. Tests are a simulation checklist, not executed results.
