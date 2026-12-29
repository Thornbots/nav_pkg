# Test data

`nav2_paths.txt` holds six paths from the real Nav2 planner (`nav2_planner_host`), captured on
2026-12-29 one team at a time. `RealNav2PathsGiveTheSameLegsForLittleWork` in
[`test_leg_planner.cpp`](../test_leg_planner.cpp) reads it. Each path has three lines:

1. Its name, starting with the team.
2. Its points in millimetres, `dx dy` from the point before; the first is from the field's centre.
3. The corners `LegPlanner::legs()` gave for it in `e48eac8`, `x y` in metres, ending at the goal.

Only a change meant to alter routes may change the third lines. Say so in its commit.
