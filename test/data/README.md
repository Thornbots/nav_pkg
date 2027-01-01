# Test data

`nav2_paths.txt` holds six paths from the real Nav2 planner (`nav2_planner_host`).
`real_nav2_paths_give_the_same_legs_for_little_work` in
[`leg_planner/tests.rs`](../../rust/src/leg_planner/tests.rs) reads it.
Each path has three lines:

1. Its name, starting with the team.
2. Its points in millimetres, `dx dy` from the point before; the first is from the field's centre.
3. The corners `LegPlanner::legs()` gives for it, `x y` in metres, ending at the goal.

Only a change meant to alter routes may change the third lines. Say so in its commit.
