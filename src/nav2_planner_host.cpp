// Copyright 2026 Thornbots
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.

#include <chrono>
#include <exception>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "nav2_lifecycle_manager/lifecycle_manager.hpp"
#include "nav2_planner/planner_server.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/static_transform_broadcaster.h"

int main(int argc, char ** argv)
{
  // The costmap will not activate without a robot pose. Requests carry their own start: fake one.
  std::vector<const char *> args(argv, argv + argc);
  for (const char * arg : {"--ros-args", "-r", "/tf:=/planning/tf",
      "-r", "/tf_static:=/planning/tf_static", "--"})
  {
    args.push_back(arg);
  }
  rclcpp::init(static_cast<int>(args.size()), args.data());
  int result = 0;
  try {
    const auto named = [](const char * name) {
        return rclcpp::NodeOptions().arguments(
          {"--ros-args", "-r", std::string("__node:=") + name});
      };
    const auto tf_node = std::make_shared<rclcpp::Node>("planning_tf");
    tf2_ros::StaticTransformBroadcaster broadcaster(tf_node);
    geometry_msgs::msg::TransformStamped base;
    base.header.stamp = tf_node->now();
    base.header.frame_id = "map";
    base.child_frame_id = "planning_base";
    base.transform.rotation.w = 1.0;
    broadcaster.sendTransform(base);

    const auto planner =
      std::make_shared<nav2_planner::PlannerServer>(named("planner_server"));
    const auto manager = std::make_shared<nav2_lifecycle_manager::LifecycleManager>(
      named("lifecycle_manager_planner"));
    rclcpp::executors::SingleThreadedExecutor planner_executor;
    planner_executor.add_node(planner->get_node_base_interface());
    // Longer than the manager's own 10 s of reconnecting after a lost bond.
    int inactive_s = 0;
    const auto watchdog = planner->create_wall_timer(
      std::chrono::seconds(1), [&]() {
        const bool active = planner->get_current_state().id() ==
        lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
        inactive_s = active ? 0 : inactive_s + 1;
        if (inactive_s >= 20) {
          RCLCPP_FATAL(planner->get_logger(), "Not active for 20 s, exiting to be restarted");
          result = 1;
          rclcpp::shutdown();
        }
      });
    std::thread planner_thread([&]() {planner_executor.spin();});
    rclcpp::spin(manager);
    planner_executor.cancel();
    planner_thread.join();
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("nav2_planner_host"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
