#!/bin/bash
# Copyright 2026 Thornbots
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <https://www.gnu.org/licenses/>.

# Runs waypoint_nav, without a Nav2 planner, on a drawn map around the robot, so that it holds.
# Follow docs/ROBOT_TESTS.md: the robot drives by itself.
set -euo pipefail

usage="usage: hold_test.sh doorway|wall|inside +x|-x|+y|-y [ros args, e.g. -p use_sim_time:=true]
  doorway: in a drawn slot, open on the given map side
  wall:    beside a drawn wall, open on the given map side
  inside:  0.4 m inside a drawn obstacle; it must send no goal"
shape=${1:-} side=${2:-}
[[ $shape =~ ^(doorway|wall|inside)$ && $side =~ ^[+-][xy]$ ]] || { echo "$usage" >&2; exit 2; }
shift 2

if pgrep -f 'lib/thornbots_nav/(waypoint_nav|nav2_planner_host)' > /dev/null; then
  echo "Stop waypoint_nav and nav2_planner_host first: launch with enable_waypoint_nav:=false" >&2
  exit 1
fi

# The filter drops ros2's "message was lost" notices.
pose=$(timeout 10 ros2 topic echo --once --csv /mcb/navigation_odom nav_msgs/msg/Odometry |
  grep -E '^[0-9]+,') || {
  echo "No pose on /mcb/navigation_odom" >&2
  exit 1
}
IFS=, read -r _ _ frame _ x y _ <<< "$pose"
[[ $frame == map ]] || { echo "The pose is in '$frame', not map: localize first" >&2; exit 1; }

maps=$(mktemp -d)
trap 'rm -rf "$maps"' EXIT
# 4.8 m square, 0.02 m cells, robot in the middle. a: m toward the open side, b: m across it.
awk -v shape="$shape" -v side="$side" 'BEGIN {
  n = 240
  print "P2"; print n, n; print 255
  for (row = n - 1; row >= 0; --row) {
    for (col = 0; col < n; ++col) {
      dx = (col + 0.5 - n / 2) * 0.02; dy = (row + 0.5 - n / 2) * 0.02
      a = side ~ /x/ ? dx : dy; b = side ~ /x/ ? dy : dx
      if (side ~ /-/) a = -a
      m = b < 0 ? -b : b
      open = a > -0.36 && a < 2.2 && m < 1.0
      if (shape == "doorway" && a < 0.5 && m > 0.36) open = 0
      if (shape == "inside" && a < 0.4) open = 0
      print open ? 254 : 0
    }
  }
}' > "$maps/planning_red.pgm"
awk -v x="$x" -v y="$y" 'BEGIN {
  print "image: planning_red.pgm\nresolution: 0.02\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196"
  printf "origin: [%.4f, %.4f, 0.0]\n", x - 2.4, y - 2.4
}' > "$maps/planning_red.yaml"
cp "$maps/planning_red.yaml" "$maps/planning_blue.yaml"

config=$(ros2 pkg prefix --share thornbots_nav)/config
echo "Robot at ($x, $y), $shape, open toward $side"
# The route is off the drawn map and max_hp makes every HP a retreat, so any game stage gives a
# destination that can't be reached.
ros2 run thornbots_nav waypoint_nav --ros-args \
  --params-file "$config/route.yaml" --params-file "$config/nav2.yaml" \
  -p planner:=nav2 -p planning_map_dir:="$maps" -p max_hp:=1.0e6 \
  -p waypoints_x:='[90.0, 91.0]' -p waypoints_y:='[90.0, 90.0]' -p tolerances_m:='[0.1, 0.1]' "$@"
