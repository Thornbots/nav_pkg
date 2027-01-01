# Copyright 2026 RHIT Thornbots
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

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('thornbots_nav')
    nav2_file = os.path.join(share, 'config', 'nav2.yaml')
    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file', default_value=os.path.join(share, 'config', 'route.yaml'),
            description='Route parameters YAML.'),
        DeclareLaunchArgument(
            'route', default_value='pipes', choices=['pipes', 'square'],
            description='pipes: the match route; square: off-field 1 m test square.'),
        DeclareLaunchArgument(
            'planner', default_value='fixed', choices=['fixed', 'nav2'],
            description='fixed: the route as written; nav2: Nav2 plans between its ends.'),
        DeclareLaunchArgument(
            'planning_map_dir', default_value='',
            description='Directory of planning_{red,blue}.yaml; planner:=nav2 needs it.'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use /clock; NAV_GOAL stamps follow the node clock.'),
        Node(
            package='thornbots_nav',
            executable='waypoint_nav',
            name='waypoint_nav',
            output='screen',
            parameters=[
                LaunchConfiguration('params_file'),
                nav2_file,
                {'route': LaunchConfiguration('route'),
                 'planner': LaunchConfiguration('planner'),
                 'planning_map_dir': LaunchConfiguration('planning_map_dir'),
                 'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool)},
            ],
        ),
        # No name: it would rename every node in the process.
        Node(
            package='thornbots_nav',
            executable='nav2_planner_host',
            output='screen',
            condition=IfCondition(PythonExpression(
                ["'", LaunchConfiguration('planner'), "' == 'nav2'"])),
            parameters=[
                nav2_file,
                {'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool)},
            ],
        ),
    ])
