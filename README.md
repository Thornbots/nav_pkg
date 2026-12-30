# thornbots_nav

`waypoint_nav` decides where the Sentry drives and publishes it as the MCB's NAV_GOAL. The firmware does the
driving: it goes straight at one goal at a time, holds a field quarter turn while travelling, and spins at a
goal ([MCBV3](../firmware/MCBV3/README.md#aim-and-navigation-odometry)). With `planner:=fixed` (the default)
it walks a four-point route. With `planner:=nav2` it drives between the same two ends on [Nav2
plans](#nav2-planner).

## Run

`thornbots_pkg`'s `auto.launch.py` starts it; choose with `nav_route:=square` or `nav_planner:=nav2`.
Standalone, with `dji_serial_bridge`, localization and `mcb_relay` running:

```bash
colcon build --packages-select thornbots_nav
source install/setup.bash
ros2 launch thornbots_nav waypoint_nav.launch.py    # --show-args lists the arguments
ros2 topic echo /dji_serial_bridge/nav_goal
colcon test --packages-select thornbots_nav && colcon test-result --verbose
```

`planner:=nav2` needs `planning_map_dir`.

## Topics

| Topic | Type | Direction |
| --- | --- | --- |
| `/dji_serial_bridge/ref_sys` | `dji_serial_bridge/msg/RefSysStatus` | in: team, HP, game stage |
| `/mcb/navigation_odom` | `nav_msgs/msg/Odometry` | in: x/y |
| `/dji_serial_bridge/nav_goal` | `geometry_msgs/msg/PointStamped` | out, at `rate_hz`; stamped `now()` |
| `/planning/map` | `nav_msgs/msg/OccupancyGrid` | out with `nav2`, latched, once the team is known |

The `pipes` route sends no goal until a REF_SYS with a nonzero `robot_id` and a pose have arrived. **`square`
starts driving on the first pose, with no referee.**

For the lockstep simulator only: `nav_goal_none_topic` gets a `Header` on each tick without a goal, and
`epoch_zero_ready` reports when the referee topic has a publisher, since a best-effort sample sent earlier is
lost.

## Frames

Waypoints are metres from field centre. NAV_GOAL is in `map` with absolute localization; launches without it
set `goal_frame:=nav_odom`. Arrival uses `/mcb/navigation_odom`, the relay's estimate of the firmware's own
position, so firmware and arrival agree on where the robot is. It is not independent localization ([relay
contract](../thornbots_pkg/README.md#mcb_relay)). Poses in another frame and nonfinite ones are ignored.

## Behavior

The red route is in [config/route.yaml](config/route.yaml): H (start and resupply), north out of the zone,
east through the doorway, P (pipes). Blue mirrors x.

- Before a game (stage 1 to `in_game_stage - 1`) it starts at H, outbound. In any other stage the process may
  be [replacing one that died](#restarting-mid-game).
- HP above `advance_hp_ratio` heads out, at or below `retreat_hp_ratio` heads home, and in between keeps the
  direction.
- Within a waypoint's tolerance it steps to the next one. The ends hold. Heading out needs an in-game stage;
  heading home works in any.
- A change of direction targets the waypoint just left, so the robot re-traces the route and cuts no corner.
- A new game restarts the route: the first stage from 1 to `in_game_stage - 1` after an in-game stage. Stage 0
  doesn't, because a rebooted MCB sends it mid-game.
- `robot_id` 0 means unassigned, not red. The whole packet is ignored, since its 0 HP would send the robot
  home.
- The first assigned team is held for the run. Restart bringup to change teams.
- REF_SYS doesn't carry the control mode, so the node can't see a manual takeover. On re-engaging, the robot
  drives straight at the current target. **Re-engage where that line is clear**, or restart bringup at home.

### Restarting mid-game

A process whose first assigned REF_SYS is not from before a game joins the route at its first pose:

- Within a waypoint's tolerance: from that waypoint.
- Between two waypoints: to the leg's far end when outbound, or its near end when returning. It joins only
  where the route itself could have put the robot, so the straight line crosses no wall.
- Anywhere else: no NAV_GOAL, and `NO NAV_GOAL` in the log every 15 s. The MCB drives on to its last goal, and
  the route resumes there. After a shove or a takeover, drive onto a leg.

With HP between the two thresholds it joins outbound.

## Nav2 planner

`planner:=nav2` replaces the waypoints between the ends with planned paths. Direction, HP, stages and team
follow the [rules above](#behavior). The robot can start, or be shoved, anywhere the map has a safe way out
of.

1. `waypoint_nav` asks Nav2 (`/compute_path_to_pose`) for a path on the team's [planning
   map](../sentry_localization/README.md#planning-maps).
2. It picks the cheapest corners along the path whose straight legs the chassis clears.
3. It sends them one by one. It moves on within `corner_tolerance_m`, once the next leg and everything the
   firmware may drive in the handoff are clear.

It plans again only for a new destination, a new game, or a leg that is no longer clear from the robot's pose.

| Case | What the robot does |
| --- | --- |
| No plan, fixed route clear | logs `NO NAV2 ROUTE` and drives the fixed route after `fallback_delay_s`; returns to a plan when there is one |
| No plan, fixed route blocked or the robot off it | drives to its last goal for up to `fallback_delay_s` and two polls (1.2 s, about 2 m at full speed) while the map says it is clear, then holds |
| Destination blocked | moves it to the nearest usable point within `goal_search_m`, else as for no plan |
| Pose more than `start_overlap_m` inside an obstacle | holds until the pose is clear |
| No new pose for `pose_timeout_s` | holds at the last pose until poses return |
| Nav2 dies while a plan is driven | nothing changes: the legs are already checked |
| No map, `route:=square`, or `goal_frame` not `map` | the fixed route |

**Holding** sends the robot's own position as the goal and logs `HOLDING POSITION`. The robot brakes, returns
to that point and **spins there, which can touch a wall in a tight spot**.

`nav2_planner_host` runs Nav2's `planner_server` and its lifecycle manager in one process, and exits if the
planner stays inactive for 20 s so that the launch restarts it. The rest of Nav2 is left out because the MCB
takes positions, not velocities. The map is static: other robots are not avoided.

## Square test route

`route:=square` is for testing off the field. The first pose is corner 0. The robot loops +x, +y, back and
home with side `square_side_m`, without mirroring for blue and without a referee. Don't respawn it: a new
process starts a new square. Under RMUL 3v3 referee data the firmware still holds the robot before the
countdown.

## Constraints

- **Sending nothing doesn't stop the robot.** The MCB drives on to its last goal, however old. That is why
  `nav2` holds. `fixed` doesn't: off the route or without a pose it sends nothing or repeats its goal.
- `config/route.yaml`: 0.05 m at the second waypoint lines the robot up for the doorway; looser clips its
  walls.
- `src/route_core.cpp` `on_leg`: don't widen where the route may be joined. The doorway has no margin to give.
- `config/nav2.yaml` clearances: the rules let the field differ by 10%, so the 0.915 m doorway may be 0.82 m.
  The tests cover that with either side moved in.
- `config/nav2.yaml` `footprint` must equal `half_width_m + leg_margin_m`.
- `config/nav2.yaml` `plan_timeout_s`, `fallback_delay_s`: shorter values turn one slow reply into a hold, and
  its spin has no wall check. Planning time is unmeasured on the Orin with YOLO running.
- `src/leg_planner.cpp` `kGapCornerSpacing`: trying every corner beside a narrow gap stalled `waypoint_nav`
  for up to 0.3 s. Thinning them makes some routes slightly longer or tighter; every leg still passes the same
  checks.
- Known gap: the tightest stops leave the spinning robot 2 cm
  ([#19](https://github.com/Thornbots/nav_pkg/issues/19)), and from the slots beside the Scoring Areas there
  is often no safe leg.
- `src/nav2_planner_host.cpp`: a request always carries its start, and the costmap gets a fixed pose on
  `/planning/tf`, so Nav2 never waits for localization.
