# Copyright 2026 Thornbots
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at http://www.apache.org/licenses/LICENSE-2.0
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""waypoint_nav with the real Nav2 planner, without it, and with it killed."""
import math
from pathlib import Path
import signal
import subprocess
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from dji_serial_bridge.msg import RefSysStatus
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.qos import qos_profile_sensor_data

RES, WIDTH, HEIGHT = 0.02, 624, 424
ORIGIN = (-6.230545, -4.249455)
# The walls around the red doorway, and the perimeter.
WALLS = [(-6.3, -4.3, 6.3, -3.99), (-6.3, 3.99, 6.3, 4.3), (-6.3, -4.3, -5.99, 4.3),
         (5.99, -4.3, 6.3, 4.3), (-4.01, -3.01, -2.99, -0.99), (-6.0, -0.09, -3.99, 0.09),
         (-3.57, -4.0, -3.41, -3.01)]
FIXED = {(-5.25, -3.0), (-5.25, -0.55), (-2.4, -0.55), (0.0, -2.4)}


def write_map(directory, team):
    rows = [bytearray(b'\xfe' * WIDTH) for _ in range(HEIGHT)]
    for x0, y0, x1, y1 in WALLS:
        for row in range(HEIGHT):
            y = ORIGIN[1] + RES * row
            if y < y1 and y + RES > y0:
                for col in range(WIDTH):
                    x = ORIGIN[0] + RES * col
                    if x < x1 and x + RES > x0:
                        rows[HEIGHT - 1 - row][col] = 0
    (directory / f'planning_{team}.pgm').write_bytes(
        f'P5\n{WIDTH} {HEIGHT}\n255\n'.encode() + b''.join(rows))
    (directory / f'planning_{team}.yaml').write_text(
        f'image: planning_{team}.pgm\nresolution: {RES}\norigin: [{ORIGIN[0]}, {ORIGIN[1]}, 0]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\nmode: trinary\n')


class Stack:

    def __init__(self, map_dir):
        self.map_dir = map_dir
        self.frame = 'map'
        self.lib = Path(get_package_prefix('thornbots_nav')) / 'lib/thornbots_nav'
        self.config = Path(get_package_share_directory('thornbots_nav')) / 'config'
        self.node = rclpy.create_node('nav2_planner_test')
        self.goals = []
        self.node.create_subscription(
            PointStamped, '/dji_serial_bridge/nav_goal',
            lambda m: self.goals.append((m.point.x, m.point.y)), 10)
        self.ref = self.node.create_publisher(
            RefSysStatus, '/dji_serial_bridge/ref_sys', qos_profile_sensor_data)
        self.held = self.node.create_publisher(Odometry, '/mcb/navigation_odom', 10)
        self.processes = []

    def nav(self, *extra):
        arguments = [str(self.lib / 'waypoint_nav'), '--ros-args']
        for name in ('route.yaml', 'nav2.yaml'):
            arguments += ['--params-file', str(self.config / name)]
        for value in (f'planning_map_dir:={self.map_dir}', *extra):
            arguments += ['-p', value]
        return self.start(arguments)

    def planner(self):
        return self.start([str(self.lib / 'nav2_planner_host'), '--ros-args',
                           '--params-file', str(self.config / 'nav2.yaml')])

    def start(self, arguments):
        self.processes.append(subprocess.Popen(arguments))
        return self.processes[-1]

    def hold(self, x, y, seconds, until=lambda goal: False, hp=400, send_pose=True):
        """Hold a pose in game; return the goals, stopping at the first that matches."""
        self.goals.clear()
        status = RefSysStatus()
        status.robot_id, status.robot_hp, status.game_stage = 7, hp, 4
        pose = Odometry()
        pose.header.frame_id = self.frame
        pose.pose.pose.position.x, pose.pose.pose.position.y = x, y
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.ref.publish(status)
            if send_pose:
                self.held.publish(pose)
            rclpy.spin_once(self.node, timeout_sec=0.02)
            if self.goals and until(self.goals[-1]):
                break
        return list(self.goals)

    def close(self):
        for process in self.processes:
            process.kill()
            process.wait()
        self.node.destroy_node()


@pytest.fixture
def stack(tmp_path):
    rclpy.init()
    write_map(tmp_path, 'red')
    running = Stack(tmp_path)
    yield running
    running.close()
    rclpy.shutdown()


def planned(goal):
    return goal not in FIXED


def test_drives_nav2_plans_and_survives_the_planner(stack):
    planner = stack.planner()
    stack.nav('planner:=nav2')
    assert planned(stack.hold(-5.25, -3.0, 30, planned)[-1])

    # Follow the goals to the far end, as the firmware would.
    x, y, seen = -5.25, -3.0, []
    for _ in range(400):
        goal = stack.hold(x, y, 5, lambda _: True)[-1]
        if goal not in seen:
            seen.append(goal)
        gap = math.dist((x, y), goal)
        step = min(1.0, 0.15 / gap) if gap > 1e-6 else 0
        x, y = x + step * (goal[0] - x), y + step * (goal[1] - y)
        if math.dist((x, y), (0.0, -2.4)) < 0.05:
            break
    assert math.dist((x, y), (0.0, -2.4)) < 0.05, seen
    assert seen[-1] == (0.0, -2.4)

    # Dead planner: the plan it already gave stands, and a new trip uses the fixed route.
    planner.send_signal(signal.SIGKILL)
    planner.wait()
    assert set(stack.hold(0.0, -2.4, 2)) == {(0.0, -2.4)}
    assert stack.hold(0.0, -2.4, 10, lambda g: g == (-2.4, -0.55), hp=100)[-1] == (-2.4, -0.55)

    # A respawned planner takes over again on the map it finds latched.
    stack.planner()
    assert planned(stack.hold(-1.0, -1.6, 30, planned, hp=100)[-1])


def test_without_a_planner_it_drives_the_fixed_route(stack):
    stack.nav('planner:=nav2')
    assert set(stack.hold(-5.25, -3.0, 4)) == {(-5.25, -0.55)}


@pytest.mark.parametrize('broken', ['planning_map_dir:=/nonexistent', 'goal_frame:=nav_odom'])
def test_without_a_usable_map_it_drives_the_fixed_route(stack, broken):
    stack.planner()
    stack.frame = broken.split('=')[1] if 'frame' in broken else 'map'
    stack.nav('planner:=nav2', broken)
    assert set(stack.hold(-5.25, -3.0, 5)) == {(-5.25, -0.55)}


def test_fixed_is_the_default_and_uses_no_nav2(stack):
    stack.nav()
    assert set(stack.hold(-5.25, -3.0, 3)) == {(-5.25, -0.55)}
    names = {name for name, _ in stack.node.get_topic_names_and_types()}
    assert not {name for name in names if 'planning' in name or 'compute_path' in name}


def test_holds_when_the_pose_stops_and_recovers(stack):
    stack.planner()
    stack.nav('planner:=nav2')
    assert planned(stack.hold(-5.25, -3.0, 30, planned)[-1])
    here = (-5.2, -2.5)
    stack.hold(*here, 0.5)
    stack.hold(*here, 1, send_pose=False)
    assert set(stack.hold(*here, 2, send_pose=False)) == {here}
    assert planned(stack.hold(*here, 5, lambda g: g != here)[-1])


def test_a_dead_planner_off_the_fixed_route_stops_the_robot(stack):
    planner = stack.planner()
    stack.nav('planner:=nav2')
    assert planned(stack.hold(-5.25, -3.0, 30, planned)[-1])
    planner.send_signal(signal.SIGKILL)
    planner.wait()
    # Shoved behind the Side High Ground in mid-trip: the old goal and the fixed route are
    # behind it. The robot follows each goal, as the firmware does.
    x, y = -2.4, -3.0
    for _ in range(50):
        goal = stack.hold(x, y, 5, lambda _: True)[-1]
        gap = math.dist((x, y), goal)
        step = min(1.0, 0.1 / gap) if gap > 1e-6 else 0
        x, y = x + step * (goal[0] - x), y + step * (goal[1] - y)
    assert math.dist((x, y), goal) < 0.01
    assert math.dist((x, y), (-2.4, -3.0)) < 0.5
    assert set(stack.hold(x + 0.05, y - 0.05, 3)) == {goal}, 'the hold must not follow drift'

    # From here the plan is one leg to the far end, which is a fixed waypoint too. The fixed
    # route cannot be joined here, so this goal can only be the plan's.
    stack.planner()
    assert stack.hold(x, y, 30, lambda g: g != goal)[-1] == (0.0, -2.4)


def test_a_planner_that_cannot_activate_exits(stack, tmp_path):
    broken = tmp_path / 'nav2.yaml'
    broken.write_text((stack.config / 'nav2.yaml').read_text().replace(
        'nav2_navfn_planner::NavfnPlanner', 'no_such::Planner'))
    planner = stack.start([str(stack.lib / 'nav2_planner_host'), '--ros-args',
                           '--params-file', str(broken)])
    assert planner.wait(timeout=40) == 1


def test_the_planner_stops_cleanly(stack):
    planner = stack.planner()
    time.sleep(5)
    assert planner.poll() is None
    planner.send_signal(signal.SIGINT)
    assert planner.wait(timeout=10) == 0
