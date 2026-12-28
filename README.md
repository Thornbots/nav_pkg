# thornbots_nav

`waypoint_nav` walks a fixed four-point route and publishes the current
waypoint as the MCB's NAV_GOAL. With `planner:=nav2` it drives between the same two ends on
[Nav2 plans](#nav2-planner) instead; the default is `fixed`. The firmware does the driving. The route logic
is ported from the firmware's former `SimpleAutoDriveCommand`, without its
stuck timer. The firmware's `AutoDriveCommand` holds a field quarter turn while
travelling and spins only at a goal
([MCBV3 README](../firmware/MCBV3/README.md#aim-and-navigation-odometry)).

## Run

`thornbots_pkg`'s `auto.launch.py` starts it with the rest of the robot stack.
Standalone, in a container terminal with `dji_serial_bridge`, localization and
`thornbots_pkg`'s `mcb_relay` running:

```bash
colcon build --packages-select thornbots_nav
source install/setup.bash
ros2 launch thornbots_nav waypoint_nav.launch.py
ros2 topic echo /dji_serial_bridge/nav_goal
```

Launch arguments: `params_file` (default `config/route.yaml`), `route`
(`pipes`, the default, or `square`), `planner` (`fixed`, the default, or `nav2`),
`planning_map_dir` (needed by `nav2`) and `use_sim_time` (default `false`).
From the robot stack, pass `nav_route:=square` or `nav_planner:=nav2` to `auto.launch.py`.

## Topics

| Topic | Type | QoS | Direction |
| --- | --- | --- | --- |
| `/dji_serial_bridge/ref_sys` | `dji_serial_bridge/msg/RefSysStatus` | SensorData | in: `robot_id`, `game_stage`, `robot_hp`, `is_on_blue_team` |
| `/mcb/navigation_odom` | `nav_msgs/msg/Odometry` | reliable, depth 10 | in: `pose.position` x/y |
| `/dji_serial_bridge/nav_goal` | `geometry_msgs/msg/PointStamped` | reliable, depth 10 | out, at `rate_hz` |

With `planner:=nav2` it also calls `/compute_path_to_pose` and publishes `/planning/map`
(`nav_msgs/msg/OccupancyGrid`, transient local) once the team is known.

Nothing is published until both a REF_SYS with a nonzero `robot_id` and an
odometry message have arrived (the team is unknown before then). The goal's `header.stamp` is `now()`, `z` is 0
and `frame_id` is `map` by default, the frame `mcb_relay` uses for absolute RELOCALIZE and the
[wire owner](../ros2_dji_serial_bridge/UART_PROTOCOL.md#nav_goal-id0--navigation-goal)
defines for NAV_GOAL.

## Behavior

- Before a game (stages 1 to `in_game_stage - 1`), start at waypoint 0, outbound (+1).
- In any other stage the process may be [replacing one that died](#restarting-mid-game),
  so it joins the route where the robot is, or sends nothing.
- HP above `advance_hp_ratio * max_hp` selects outbound; at or below
  `retreat_hp_ratio * max_hp` selects returning; in between keeps the current
  direction (hysteresis).
- Within `tolerances_m[i]` of the current waypoint, step one waypoint in the
  current direction. The ends hold. Outbound steps (and flipping back to
  outbound) wait for `game_stage == in_game_stage`; returning works in any stage.
- A direction flip targets the next waypoint in the new direction from the
  current leg, so the robot re-traces the route and never cuts a corner:
  from P it goes 2 → 1 → H; mid-leg toward 2 it goes back to 1.
- A new game restarts the route at waypoint 0, outbound: the first stage from 1
  to `in_game_stage - 1` (setup, initialization, countdown) after an in-game
  stage. The end-of-game stage does not restart it, and neither does stage 0,
  which a rebooted MCB sends mid-game until the referee's next game status.
- Manual control does not change the target: REF_SYS does not carry the control
  mode, so the node cannot see a takeover. On re-engaging, the robot drives
  straight to the current target, which arrival and HP keep updating during the
  takeover. Re-engage where that line is clear, or restart bringup at home.
- Target changes are logged at INFO.

Blue mirrors the red route (`x → −x`).

### Restarting mid-game

A process whose first assigned REF_SYS is not from before a game joins at its first pose:

- Within a waypoint's tolerance: from that waypoint, as if it had just arrived.
- Between two waypoints: to the leg's far end when outbound, back to its near end when
  returning. It joins only where the route itself can put the robot: the convex hull of one
  end's tolerance circle and the other end. The straight line to the target stays in that
  hull, so it crosses no wall and cuts no corner that the route does not.
- Anywhere else: no NAV_GOAL, and `NO NAV_GOAL` in the log every 15 s. The MCB holds the
  last goal it got, so it normally finishes that leg, and the route resumes there. After a
  shove or a manual takeover, drive onto a leg.

HP between the two thresholds does not say which way the old process was going; it joins
outbound. A robot that starts a run off the route in game, or with no game stage (0), also
gets no goal until it is on the route; `route:=square` is unaffected, and a new process
starts a new square, so do not respawn that one.

`robot_id` 0 means unassigned, not red, and the whole packet is ignored. HP and
game stage in it are not measurements either: the firmware takes HP, like the
ID, from the referee's robot status, so its 0 HP would send the robot home.
After an assignment the route keeps the last assigned HP and stage until the
next assigned packet. The first assigned team is held for the run, as
[localization does](../sentry_localization/README.md#initial-field-position); restart bringup to
change teams.

## Red route

| Index | Point | x (m) | y (m) | Tolerance (m) |
| --- | --- | --- | --- | --- |
| 0 | H: start/resupply, Starting Zone centre | −5.25 | −3.00 | 0.5 |
| 1 | North out of the zone, aligned with the doorway passage | −5.25 | −0.55 | 0.05 |
| 2 | East through the doorway | −2.40 | −0.55 | 0.2 |
| 3 | P: pipes point, +y of the bucket at (0, −3.0) | 0.00 | −2.40 | 0.5 |

The through leg balances clearance from the staggered walls in the
[field collision model](../sim/world/arcc_s2_3v3/cad/NOTES.md), leaving room for
lateral error as the chassis enters the passage.

## Nav2 planner

`planner:=nav2` replaces the waypoints between the ends of the route with a planned path.
Which end to drive to, HP, game stages, new games and the held team follow the
[rules above](#behavior). The robot no longer has to be on the route: in game it can start,
or be shoved, anywhere the map has a safe way out of.

1. `waypoint_nav` asks Nav2 (`ComputePathToPose`, NavFn A*) for a path on the team's
   [planning map](../sentry_localization/README.md#planning-maps).
2. It picks the cheapest few corners along that path whose straight legs the chassis clears,
   because the firmware drives straight at one NAV_GOAL at a time and spins when it gets there.
3. It sends the corners one by one, moving on within `corner_tolerance_m` once the next leg
   is clear from where the robot is. Before that it checks everything the firmware may drive
   in its handoff between the two goals.

No wire or firmware change is needed.

**It plans again only when something changed:** a new destination, a new game, or a leg that
is no longer clear from the robot's pose. A reply to an older request is ignored.

**Without a planned route for `fallback_delay_s`** it logs `NO NAV2 ROUTE` with the reason and
drives the fixed route, joining it as [after a restart](#restarting-mid-game) and only where the
leg is clear on the map. It keeps asking, and returns to the plan when there is one. If neither
is safe it sends nothing and logs `NO NAV_GOAL`; the MCB holds its last goal. If Nav2 dies
while a plan is being driven nothing changes, since the legs are already checked. Without a
map, with `route:=square` or with a `goal_frame` other than `map`, it is the fixed route.

**Clearances** are parameters in [config/nav2.yaml](config/nav2.yaml), because the rules let the
field differ by 10%. The tests cover the 0.915 m doorway at 0.82 m with either side moved in.
A pose estimate up to `start_overlap_m` inside an obstacle may drive straight out; deeper, no
goal is sent. A blocked destination moves to the nearest usable point within `goal_search_m`.
Known gap: from the 0.78 m slots beside the Scoring Areas there is often no safe leg.

**What runs.** `nav2_planner_host` holds Nav2's `planner_server` and its lifecycle manager in one
process, so a respawn always brings back an active planner. Every request carries its start, so
the costmap gets a fixed robot pose on `/planning/tf` rather than waiting for localization.
The rest of Nav2 is not started:

- `controller_server`, `smoother_server`, `velocity_smoother`: the MCB does the driving and
  accepts a position, not a velocity.
- `behavior_server`: its spin, back-up and drive-on-heading recoveries only publish velocity
  commands, which nothing on this robot executes.
- `bt_navigator`: its trees call the servers above. `waypoint_nav` decides when to plan.
- `map_server`: `waypoint_nav` publishes the map, so Nav2 plans on the grid the legs are checked on.

### Other robots

**State on 2026-12-28: paused, not ready to merge.** The route logic passes its tests without
ROS, but this has never been built against ROS or driven, nothing publishes `robots_topic` yet,
and it is based on an older `feat/nav2-planner`, without its hold for "no safe goal". Rebase first.

By default the map is static and other robots are not avoided. `robots_topic:=<topic>` takes
their positions as a `geometry_msgs/PoseArray` in the `map` frame, stamped when they were true.
**Nothing publishes one yet**; `thornbots_pkg`'s lidar tracker would have to add it. That package
depends on this one, so the message is a standard one rather than the tracker's own.

- When a robot stands on the next `robot_lookahead_m` of the plan for `robot_confirm_s`,
  `waypoint_nav` asks Nav2 for a path on the map with every reported robot added as a disc.
- **The current plan is driven until a clear detour replaces it.** With no way round, as in a
  doorway, or only one more than `max_detour_m` longer, the robot drives on as if it had seen
  nothing and asks again after `detour_retry_s`. It never stops for a robot.
- Robots are taken as standing still. A detour is checked again as they move.
- A report older than `robot_timeout_s` is ignored, so a dead tracker causes no detours.
- The report must not contain this robot.

## Square test route

`route:=square` is for testing off the field. The first `/mcb/navigation_odom`
pose is corner 0, and the robot loops +1 m x, then +1 m y, then back, then
home (`square_side_m`). The square is not mirrored for blue, and it ignores
REF_SYS (HP, game stage, team), so it runs with no referee. A corner counts as
reached within `square_tolerance_m` (0.2 m). This advances the goal before the
[firmware's spin conditions](../firmware/MCBV3/README.md#aim-and-navigation-odometry)
are met. Under RMUL 3v3 referee data the firmware still holds the robot before
the countdown.

## Parameters

[config/route.yaml](config/route.yaml) is the source of defaults and is
required: `waypoints_x`, `waypoints_y`, `tolerances_m`, `max_hp`,
`retreat_hp_ratio`, `advance_hp_ratio`, `in_game_stage`. `rate_hz` (default 10)
is also set there. `nav_goal_none_topic` (default empty; the lockstep simulator sets it)
publishes a `Header` on each tick that sends no NAV_GOAL. Startup throws unless the arrays have equal length ≥ 2, all
values are finite, tolerances and `max_hp` are > 0 and
0 < `retreat_hp_ratio` < `advance_hp_ratio` ≤ 1. `max_hp` is 400 because REF_SYS
carries no maximum ([sentry context](../docs/ARCC_2026_SENTRY_CONTEXT.md)).

Code-level options: `odom_topic` (default `/mcb/navigation_odom`) and
`goal_frame` (default `map`). `epoch_zero_ready` (default false; the lockstep simulator
sets it) publishes `~/epoch_zero_ready` once the referee subscription has a publisher: a
best-effort sample sent before the subscription matches is lost, and the goal then starts a tick
later in that run.

## Frames

Waypoints are field-centred metres. NAV_GOAL is labelled `map` with absolute
localization; mapping/odometry-only launch paths set `goal_frame:=nav_odom`.
Arrival consumes `/mcb/navigation_odom`, the relay's nominal held firmware
position, so correction thresholds and step limits affect firmware and arrival
together. Mismatched frames and nonfinite positions are ignored. No arrival
pose exists before the first estimated application. PING 7 acknowledges a
correction and stops its retries, but the estimate does not wait for it: after
frame loss it can differ from firmware until a retry. It is not independent localization. See the
[relay contract](../thornbots_pkg/README.md#mcb_relay).

## Tests

```bash
colcon test --packages-select thornbots_nav && colcon test-result --verbose
```

`test_route_core`, `test_square_core`, `test_leg_planner` and `test_planned_route` cover the
logic without ROS. The pytest suite runs the node (`test_arrival_input.py`), with the real
Nav2 planner in `test_nav2_planner.py`, and lints the launch file.
