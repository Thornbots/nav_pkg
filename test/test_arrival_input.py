# Copyright 2026 Thornbots
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at http://www.apache.org/licenses/LICENSE-2.0
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Arrival follows the held navigation input and checks its coordinate frame."""
from pathlib import Path
import signal
import subprocess
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from dji_serial_bridge.msg import RefSysStatus
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data


def test_arrival_uses_held_position():
    rclpy.init()
    node = rclpy.create_node('arrival_input_test')
    goals = []
    node.create_subscription(PointStamped, '/dji_serial_bridge/nav_goal', goals.append, 10)
    ref = node.create_publisher(
        RefSysStatus, '/dji_serial_bridge/ref_sys', qos_profile_sensor_data)
    held = node.create_publisher(Odometry, '/mcb/navigation_odom', 10)
    local = node.create_publisher(Odometry, '/localization/odom', 10)
    executable = Path(get_package_prefix('thornbots_nav')) / 'lib/thornbots_nav/waypoint_nav'
    config = Path(get_package_share_directory('thornbots_nav')) / 'config/route.yaml'
    process = subprocess.Popen([str(executable), '--ros-args', '--params-file', str(config)])

    def spin(duration=.25):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            assert process.poll() is None
            rclpy.spin_once(node, timeout_sec=.01)

    def pose(publisher, x, y, frame='map'):
        message = Odometry()
        message.header.frame_id = frame
        message.header.stamp = node.get_clock().now().to_msg()
        message.pose.pose.position.x, message.pose.pose.position.y = x, y
        publisher.publish(message)
        spin()

    try:
        deadline = time.monotonic() + 10
        while not ref.get_subscription_count() or not held.get_subscription_count():
            assert time.monotonic() < deadline
            spin(.02)
        status = RefSysStatus()
        status.robot_id = 7
        status.robot_hp, status.game_stage = 400, 2  # before the game: start at home
        node.create_timer(.05, lambda: ref.publish(status))
        ref.publish(status)
        spin()
        pose(local, -5.25, -3.)
        assert not goals
        pose(held, -4., -3.)
        assert goals[-1].header.frame_id == 'map'
        assert abs(goals[-1].point.y + 3.) < 1e-9
        status.game_stage = 4
        pose(local, -5.25, -3.)
        pose(held, -5.25, -3., frame='nav_odom')
        assert abs(goals[-1].point.y + 3.) < 1e-9
        pose(held, -5.25, -3.)
        assert abs(goals[-1].point.y + .55) < 1e-9
    finally:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()


def test_unassigned_referee_packets_are_ignored():
    rclpy.init()
    node = rclpy.create_node('unassigned_referee_test')
    goals = []
    node.create_subscription(PointStamped, '/dji_serial_bridge/nav_goal', goals.append, 10)
    ref = node.create_publisher(
        RefSysStatus, '/dji_serial_bridge/ref_sys', qos_profile_sensor_data)
    held = node.create_publisher(Odometry, '/mcb/navigation_odom', 10)
    executable = Path(get_package_prefix('thornbots_nav')) / 'lib/thornbots_nav/waypoint_nav'
    config = Path(get_package_share_directory('thornbots_nav')) / 'config/route.yaml'
    process = subprocess.Popen([str(executable), '--ros-args', '--params-file', str(config)])

    def spin(status, duration=.5):
        end = time.monotonic() + duration
        message = Odometry()
        message.header.frame_id = 'map'
        message.pose.pose.position.x, message.pose.pose.position.y = 5.25, -3.
        while time.monotonic() < end:
            assert process.poll() is None
            ref.publish(status)
            held.publish(message)
            rclpy.spin_once(node, timeout_sec=.02)

    try:
        deadline = time.monotonic() + 10
        while not ref.get_subscription_count() or not held.get_subscription_count():
            assert time.monotonic() < deadline
            rclpy.spin_once(node, timeout_sec=.02)
        unassigned = RefSysStatus()
        spin(unassigned, 1.)
        assert not goals
        blue = RefSysStatus()
        blue.robot_id, blue.is_on_blue_team = 7, True
        blue.robot_hp, blue.game_stage = 400, 4
        spin(blue)
        assert abs(goals[-1].point.x - 5.25) < 1e-9
        goals.clear()
        spin(unassigned)
        assert goals
        assert all(abs(goal.point.x - 5.25) < 1e-9 for goal in goals)
    finally:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()


def test_node_killed_mid_route_resumes_the_leg_it_was_on():
    rclpy.init()
    node = rclpy.create_node('restart_test')
    goals = []
    node.create_subscription(PointStamped, '/dji_serial_bridge/nav_goal', goals.append, 10)
    ref = node.create_publisher(
        RefSysStatus, '/dji_serial_bridge/ref_sys', qos_profile_sensor_data)
    held = node.create_publisher(Odometry, '/mcb/navigation_odom', 10)
    executable = Path(get_package_prefix('thornbots_nav')) / 'lib/thornbots_nav/waypoint_nav'
    config = Path(get_package_share_directory('thornbots_nav')) / 'config/route.yaml'
    processes = []

    def start():
        processes.append(subprocess.Popen(
            [str(executable), '--ros-args', '--params-file', str(config)]))

    def drive(x, y, wanted=None, timeout=10.):
        """Hold a pose until the wanted goal arrives, or for the timeout; return the goals."""
        goals.clear()
        status = RefSysStatus()
        status.robot_id, status.robot_hp, status.game_stage = 7, 400, 4
        message = Odometry()
        message.header.frame_id = 'map'
        message.pose.pose.position.x, message.pose.pose.position.y = x, y
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            assert processes[-1].poll() is None
            ref.publish(status)
            held.publish(message)
            rclpy.spin_once(node, timeout_sec=.02)
            if wanted and goals and (goals[-1].point.x, goals[-1].point.y) == wanted:
                break
        return [(goal.point.x, goal.point.y) for goal in goals]

    try:
        start()
        assert drive(-5.25, -3., (-5.25, -.55))[-1] == (-5.25, -.55)
        assert drive(-5.25, -.55, (-2.4, -.55))[-1] == (-2.4, -.55)
        processes[-1].kill()
        processes[-1].wait(timeout=5)
        start()
        # Only ever the doorway: one goal at waypoint 0 would turn it into the wall.
        assert set(drive(-4., -.55, (-2.4, -.55))) == {(-2.4, -.55)}
        processes[-1].kill()
        processes[-1].wait(timeout=5)
        start()
        assert drive(-2.4, -3., timeout=3.) == []  # behind a wall: no goal
        assert drive(-2.4, -.55, (0., -2.4))[-1] == (0., -2.4)
    finally:
        for process in processes:
            process.kill()
            process.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()
