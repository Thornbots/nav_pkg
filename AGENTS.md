# thornbots_nav

Read the [README](README.md) before changing route logic.

- This package chooses goals and publishes one NAV_GOAL. Motion control, stuck handling and spin stay in
  firmware.
- `waypoint_nav` is Rust (`rust/`), with ROS-free cores that have unit tests. Only `nav2_planner_host` is C++,
  because it hosts Nav2's planner. Python is only for launch and the tests that run the nodes.
- Defaults live only in `config/route.yaml` and `config/nav2.yaml`. Tests copy some of them: change both.
