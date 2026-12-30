# thornbots_nav

Read the [README](README.md) before changing route logic.

- This package chooses goals and publishes one NAV_GOAL. Motion control, stuck handling and spin stay in
  firmware.
- Runtime nodes are C++, with ROS-free cores that have unit tests. Python is only for launch.
- Defaults live only in `config/route.yaml` and `config/nav2.yaml`. Tests copy some of them: change both.
