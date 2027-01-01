# thornbots_nav

`waypoint_nav` picks where the Sentry drives and publishes it as the MCB's NAV_GOAL
(`/dji_serial_bridge/nav_goal`). The firmware drives straight at one goal at a time, holds a field quarter
turn while travelling and spins at a goal ([MCBV3](../firmware/MCBV3/README.md#aim-and-navigation-odometry)).
`planner:=fixed` (default) walks a four-point route; `planner:=nav2` drives between the same ends on
[Nav2 plans](#nav2-planner).

## Run

`thornbots_pkg`'s `auto.launch.py` starts it (`nav_route:=square`, `nav_planner:=nav2`). Standalone, with
`dji_serial_bridge`, localization and `mcb_relay` running:

```bash
colcon build --packages-select thornbots_nav && source install/setup.bash
ros2 launch thornbots_nav waypoint_nav.launch.py    # --show-args; nav2 needs planning_map_dir
ros2 topic echo /dji_serial_bridge/nav_goal
colcon test --packages-select thornbots_nav && colcon test-result --verbose
```

Nodes: `waypoint_nav` (Rust: routes, NAV_GOAL); `nav2_planner_host` (C++, because it hosts Nav2's own classes:
`planner_server` and its lifecycle manager in one process; exits after 20 s inactive so the launch restarts it).

The `pipes` route sends no goal until a REF_SYS with nonzero `robot_id` and a pose arrive. **`square`
drives on the first pose, with no referee.**

## Frames

Waypoints are metres from field centre. NAV_GOAL is in `map` with absolute localization, else
`goal_frame:=nav_odom`. Arrival uses `/mcb/navigation_odom`, the relay's estimate of the firmware's
position, so firmware and arrival agree; it is not independent localization
([relay](../thornbots_pkg/README.md#mcb_relay)). Poses in another frame or nonfinite are ignored.

## Behavior

Red route ([config/route.yaml](config/route.yaml)): H (start and resupply), north out of the zone, east
through the doorway, P (pipes). Blue mirrors x.

- Before a game (stage 1 to `in_game_stage - 1`) it starts at H, outbound. Other stages may mean it is
  [replacing a dead process](#restarting-mid-game).
- HP above `advance_hp_ratio` heads out; at or below `retreat_hp_ratio` heads home; between keeps direction.
- Within a waypoint's tolerance it steps on; the ends hold. Heading out needs an in-game stage; home works
  in any.
- Reversing targets the waypoint just left, re-tracing the route without cutting corners.
- A new game (first pre-game stage after an in-game one) restarts the route. Stage 0 doesn't: a rebooted
  MCB sends it mid-game.
- `robot_id` 0 is unassigned, not red; the packet is ignored, as its 0 HP would send the robot home.
- The first team holds; restart bringup to change it.
- REF_SYS carries no control mode, so a manual takeover is invisible. On re-engaging the robot drives
  straight at its current target: **re-engage where that line is clear**, or restart bringup at home.

### Restarting mid-game

A process whose first assigned REF_SYS is not pre-game joins at its first pose:

- Within a waypoint's tolerance: from that waypoint.
- Between two waypoints: the leg's far end outbound, near end returning. It joins only where the route could
  have put the robot, so the line crosses no wall.
- Elsewhere: no NAV_GOAL, `NO NAV_GOAL` logged every 15 s. The MCB drives on to its last goal and the route
  resumes there. After a shove or takeover, drive onto a leg.

Between the HP thresholds it joins outbound.

## Nav2 planner

`planner:=nav2` replaces the waypoints between the ends with planned paths; direction, HP, stages and team
follow [Behavior](#behavior). The robot may start or be shoved anywhere the map has a safe way out of.

1. Ask Nav2 (`/compute_path_to_pose`) for a path on the team's
   [planning map](../sentry_localization/README.md#planning-maps).
2. Pick the cheapest corners whose straight legs the chassis clears.
3. Send them one by one, moving on within `corner_tolerance_m` once the next leg and the handoff are clear.

It replans only for a new destination, a new game, or a leg no longer clear from the pose.

| Case | Robot |
| --- | --- |
| No plan, fixed route clear | logs `NO NAV2 ROUTE`, drives the fixed route after `fallback_delay_s`; back to a plan when one exists |
| No plan, fixed route blocked or robot off it | drives to its last goal for up to `fallback_delay_s` plus two polls (1.2 s, about 2 m at full speed) while the map says clear, then holds |
| Destination blocked | nearest usable point within `goal_search_m`, else as no plan |
| Pose over `start_overlap_m` inside an obstacle | holds until clear |
| No pose for `pose_timeout_s` | holds near the last pose |
| Nav2 dies mid-plan | nothing: legs are already checked |
| No map, `route:=square`, or `goal_frame` not `map` | fixed route |

**Holding** logs `HOLDING POSITION` and sends the nearest point the robot can reach in a straight clear line
and spin at. It keeps `leg_margin_m` beside that line if any point allows it, and prefers `hold_spin_margin_m`
around a point within 1.5 m over `spin_margin_m` within 3 m. **The robot may drive that far before it stops and
spins.** If there is none, for example with the pose deep inside a wall:

- No goal sent yet: sends nothing and logs `NO NAV_GOAL`. **The MCB may still drive to a goal from an earlier
  `waypoint_nav`**: before restarting it, move the right switch out of up, or reboot the MCB.
- Otherwise: sends the robot's own position, **where the spin has no wall check**.

To see a hold on a robot, use [`scripts/hold_test.sh`](scripts/hold_test.sh) as in
[ROBOT_TESTS](../docs/ROBOT_TESTS.md#nav2-holds).

The map is static: other robots are not avoided. Its image must be an 8-bit PGM (P5 or P2, white level 255).

## Square test route

`route:=square` is for testing off the field. The first pose is corner 0; the robot loops +x, +y, back and
home with side `square_side_m`, not mirrored for blue, no referee. Don't respawn it: a new process starts a
new square. Under RMUL 3v3 referee data the firmware still holds the robot before the countdown.

## Constraints

- **Sending nothing doesn't stop the robot**: the MCB drives on to its last goal, however old. Hence `nav2`
  holds; `fixed` off-route or without a pose sends nothing or repeats its goal.
- `config/route.yaml`: 0.05 m at the second waypoint lines up the doorway; looser clips its walls.
- `rust/src/route_core.rs` `on_leg`: don't widen where the route may be joined; the doorway has no margin.
- `config/nav2.yaml` clearances: the field may differ by 10%, so the 0.915 m doorway may be 0.82 m; tests
  move either side in.
- `config/nav2.yaml` `footprint` must equal `half_width_m + leg_margin_m`.
- `config/nav2.yaml` `plan_timeout_s`, `fallback_delay_s`: shorter turns one slow reply into a
  hold. Planning time on the Orin with YOLO is unmeasured.
- `rust/src/leg_planner.rs` `GAP_CORNER_SPACING`: trying every corner beside a narrow gap stalled `waypoint_nav`
  up to 0.3 s. The spacing costs blue 1-2 cm in the doorway: 4.8-5.5 cm at the closest in the simulator,
  5.6-7.5 cm without it, 8.2-8.5 cm on the fixed route.
- `config/nav2.yaml` `half_width_m`: the simulator's robot is 0.33 m from centre to side, 1 cm more.
- Known gap: the tightest stops leave the spinning robot 2 cm; the slots beside the Scoring Areas often have no
  safe leg.
- `src/nav2_planner_host.cpp`: requests carry their start and the costmap gets a fixed pose on
  `/planning/tf`, so Nav2 never waits for localization.

## Licence

[GPL 3.0](LICENSE) or later.
