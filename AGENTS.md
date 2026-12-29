# thornbots_nav

Follow [workspace rules](../AGENTS.md) and [CI](../docs/CI.md).
Read the [README](README.md) for behavior and parameters before changing the route logic.

## Scope

Jetson-side waypoint navigation: walk a fixed route, or Nav2 plans between
its ends, and publish the current goal as NAV_GOAL. The MCB only follows it; motion
control, stuck handling and spin stay in firmware. Keep runtime nodes C++ with ROS-free cores unit-tested;
Python is for launch. Route defaults live only in [config/route.yaml](config/route.yaml),
planner defaults in [config/nav2.yaml](config/nav2.yaml).
