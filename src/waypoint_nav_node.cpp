// Copyright 2026 Thornbots
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Publishes the current route waypoint as the MCB's NAV_GOAL; see README.md.

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "dji_serial_bridge/msg/ref_sys_status.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "std_msgs/msg/header.hpp"
#include "nav2_map_server/map_io.hpp"
#include "nav2_msgs/action/compute_path_to_pose.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "thornbots_nav/planned_route.hpp"
#include "thornbots_nav/route_core.hpp"
#include "thornbots_nav/square_core.hpp"

namespace thornbots_nav
{

using dji_serial_bridge::msg::RefSysStatus;
using geometry_msgs::msg::PointStamped;
using nav_msgs::msg::Odometry;
using ComputePath = nav2_msgs::action::ComputePathToPose;

class WaypointNav : public rclcpp::Node
{
public:
  WaypointNav()
  : Node("waypoint_nav")
  {
    // "pipes": the match route below; "square": the off-field test square.
    const auto route = declare_parameter("route", std::string("pipes"));
    std::optional<RouteParams> match;
    if (route == "pipes") {
      match = load_params();
      core_.emplace(*match);
    } else if (route == "square") {
      square_.emplace(
        declare_parameter("square_side_m", rclcpp::PARAMETER_DOUBLE).get<double>(),
        declare_parameter("square_tolerance_m", rclcpp::PARAMETER_DOUBLE).get<double>());
    } else {
      throw std::invalid_argument("route must be pipes or square, got " + route);
    }
    // Same frame mcb_relay uses for RELOCALIZE: the MCB's corrected navigation frame.
    frame_id_ = declare_parameter("goal_frame", std::string("map"));
    const double rate_hz = declare_parameter("rate_hz", 10.0);
    if (!std::isfinite(rate_hz) || rate_hz <= 0.0) {
      throw std::invalid_argument("rate_hz must be finite and > 0");
    }
    // "fixed": the route above; "nav2": plan between its ends, falling back to it.
    const auto planner = declare_parameter("planner", std::string("fixed"));
    if (planner == "nav2") {
      start_planning(match);
    } else if (planner != "fixed") {
      throw std::invalid_argument("planner must be fixed or nav2, got " + planner);
    }
    // Follow the relay's held correction, including its gate and step limit.
    const auto odom_topic = declare_parameter("odom_topic", std::string("/mcb/navigation_odom"));

    pub_ = create_publisher<PointStamped>("/dji_serial_bridge/nav_goal", 10);
    // Lockstep: a Header at each tick that sends no NAV_GOAL (no goal yet).
    const auto none_topic = declare_parameter("nav_goal_none_topic", std::string(""));
    if (!none_topic.empty()) {
      none_pub_ = create_publisher<std_msgs::msg::Header>(none_topic, 10);
    }
    ref_sub_ = create_subscription<RefSysStatus>(
      "/dji_serial_bridge/ref_sys", rclcpp::SensorDataQoS(),
      [this](RefSysStatus::ConstSharedPtr m) {
        if (planned_) {
          planned_->on_ref_sys(m->robot_id, m->is_on_blue_team, m->robot_hp, m->game_stage);
          load_map();
          return;
        }
        if (core_) {
          core_->on_ref_sys(m->robot_id, m->is_on_blue_team, m->robot_hp, m->game_stage);
        }
        log_target();
      });
    odom_sub_ = create_subscription<Odometry>(
      odom_topic, 10, [this](Odometry::ConstSharedPtr m) {
        if (m->header.frame_id != frame_id_ ||
          !std::isfinite(m->pose.pose.position.x) || !std::isfinite(m->pose.pose.position.y))
        {
          return;
        }
        if (planned_) {
          planned_->on_pose(
            m->pose.pose.position.x, m->pose.pose.position.y, now().seconds());
          return;
        }
        if (core_) {
          core_->on_pose(m->pose.pose.position.x, m->pose.pose.position.y);
        } else {
          square_->on_pose(m->pose.pose.position.x, m->pose.pose.position.y);
        }
        log_target();
      });
    // Lockstep: a best-effort sample sent before a subscription has matched is lost, so
    // the run waits (epoch zero, wall time) until the referee input has a publisher. The
    // localization input appears only once the clock runs, and any later sample serves.
    if (declare_parameter("epoch_zero_ready", false)) {
      ready_pub_ = create_publisher<std_msgs::msg::Header>(
        "~/epoch_zero_ready", rclcpp::QoS(1).reliable().transient_local());
      ready_timer_ = create_wall_timer(
        std::chrono::milliseconds(10), [this]() {
          if (ref_sub_->get_publisher_count() > 0) {
            ready_pub_->publish(std_msgs::msg::Header{});
            ready_timer_->cancel();
          }
        });
    }
    // Node clock, so lockstep sim time paces it like every other input.
    timer_ = create_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / rate_hz)),
      [this]() {publish();});
  }

private:
  RouteParams load_params()
  {
    // Defaults come from config/route.yaml; an unset parameter throws.
    const auto array = [this](const char * name) {
        return declare_parameter(name, rclcpp::PARAMETER_DOUBLE_ARRAY).get<std::vector<double>>();
      };
    const auto number = [this](const char * name) {
        return declare_parameter(name, rclcpp::PARAMETER_DOUBLE).get<double>();
      };
    RouteParams p;
    p.x = array("waypoints_x");
    p.y = array("waypoints_y");
    p.tolerance_m = array("tolerances_m");
    p.max_hp = number("max_hp");
    p.retreat_hp_ratio = number("retreat_hp_ratio");
    p.advance_hp_ratio = number("advance_hp_ratio");
    p.in_game_stage = static_cast<int>(
      declare_parameter("in_game_stage", rclcpp::PARAMETER_INTEGER).get<int64_t>());
    return p;
  }

  void start_planning(const std::optional<RouteParams> & route)
  {
    if (!route || frame_id_ != "map") {
      RCLCPP_ERROR(
        get_logger(), "NAV2 PLANNING OFF: it needs route:=pipes and goal_frame:=map, the frame "
        "of the planning map. Driving the fixed route");
      return;
    }
    const auto number = [this](const char * name) {
        return declare_parameter(name, rclcpp::PARAMETER_DOUBLE).get<double>();
      };
    LegParams legs;
    legs.half_width = number("half_width_m");
    legs.spin_radius = number("spin_radius_m");
    legs.leg_margin = number("leg_margin_m");
    legs.spin_margin = number("spin_margin_m");
    legs.comfort_margin = number("comfort_margin_m");
    legs.corner_slack = number("corner_slack_m");
    legs.corner_cost = number("corner_cost_m");
    legs.handoff_radius = number("handoff_radius_m");
    legs.goal_search = number("goal_search_m");
    legs.start_overlap = number("start_overlap_m");
    PlannedParams planned;
    planned.corner_tolerance = number("corner_tolerance_m");
    planned.plan_timeout = number("plan_timeout_s");
    planned.retry_period = number("retry_period_s");
    planned.fallback_delay = number("fallback_delay_s");
    planned.pose_timeout = number("pose_timeout_s");
    planned_.emplace(*route, legs, planned);
    map_dir_ = declare_parameter("planning_map_dir", std::string(""));
    map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
      "/planning/map", rclcpp::QoS(1).reliable().transient_local());
    planner_ = rclcpp_action::create_client<ComputePath>(this, "compute_path_to_pose");
  }

  // Once the team is known. The planner gets the grid the legs are checked on.
  void load_map()
  {
    if (map_tried_ || !planned_->is_blue()) {
      return;
    }
    map_tried_ = true;
    const auto file = map_dir_ + (*planned_->is_blue() ? "/planning_blue.yaml" :
      "/planning_red.yaml");
    nav_msgs::msg::OccupancyGrid map;
    if (nav2_map_server::loadMapFromYaml(file, map) != nav2_map_server::LOAD_MAP_SUCCESS) {
      RCLCPP_ERROR(
        get_logger(), "NAV2 PLANNING OFF: cannot load %s. Driving the fixed route", file.c_str());
      return;
    }
    std::vector<std::uint8_t> blocked(map.data.size());
    for (std::size_t i = 0; i < blocked.size(); ++i) {
      blocked[i] = map.data[i] != 0;  // unknown is blocked
    }
    planned_->set_map(
      FieldGrid(
        map.info.resolution, {map.info.origin.position.x, map.info.origin.position.y},
        map.info.width, map.info.height, blocked));
    map.header.frame_id = frame_id_;
    map.header.stamp = now();
    map_pub_->publish(map);
    RCLCPP_INFO(get_logger(), "Planning on %s", file.c_str());
  }

  void send(const PlanRequest & request)
  {
    if (!planner_->action_server_is_ready()) {
      planned_->on_plan_failed(request.id, "the Nav2 planner is not running");
      return;
    }
    ComputePath::Goal goal;
    goal.use_start = true;
    goal.start.header.frame_id = goal.goal.header.frame_id = frame_id_;
    goal.start.pose.position.x = request.start.x;
    goal.start.pose.position.y = request.start.y;
    goal.goal.pose.position.x = request.goal.x;
    goal.goal.pose.position.y = request.goal.y;
    goal.start.pose.orientation.w = goal.goal.pose.orientation.w = 1.0;
    rclcpp_action::Client<ComputePath>::SendGoalOptions options;
    options.goal_response_callback =
      [this, id = request.id](const rclcpp_action::ClientGoalHandle<ComputePath>::SharedPtr & h) {
        if (!h) {
          planned_->on_plan_failed(id, "the Nav2 planner is not active");
        }
      };
    // Wall time to the reply: Nav2 times itself on the node clock, which is sim time in sim.
    options.result_callback =
      [this, id = request.id, sent = std::chrono::steady_clock::now()](
      const rclcpp_action::ClientGoalHandle<ComputePath>::WrappedResult & result) {
        if (result.code != rclcpp_action::ResultCode::SUCCEEDED) {
          planned_->on_plan_failed(
            id, "Nav2 error " + std::to_string(result.result->error_code) + " " +
            result.result->error_msg);
          return;
        }
        std::vector<Point> path;
        for (const auto & pose : result.result->path.poses) {
          path.push_back({pose.pose.position.x, pose.pose.position.y});
        }
        if (planned_->on_plan(id, path)) {
          std::string text;
          for (const auto & leg : planned_->legs()) {
            char point[32];
            std::snprintf(point, sizeof(point), " (%.2f, %.2f)", leg.x, leg.y);
            text += point;
          }
          RCLCPP_INFO(
            get_logger(), "Planned in %.0f ms, %s:%s",
            std::chrono::duration<double, std::milli>(
              std::chrono::steady_clock::now() - sent).count(),
            planned_->direction() > 0 ? "outbound" : "returning", text.c_str());
        }
      };
    planner_->async_send_goal(goal, options);
  }

  std::optional<Goal> planned_goal()
  {
    if (const auto request = planned_->poll(now().seconds())) {
      send(*request);
    }
    using Source = PlannedRoute::Source;
    const auto source = planned_->source();
    const auto goal = planned_->goal();
    if (source == Source::kHold) {
      // At once for every new hold, then every 15 s.
      const bool moved = !last_hold_ || distance(*last_hold_, *goal) > 1e-6;
      if (moved || (now() - hold_logged_).seconds() >= 15.0) {
        hold_logged_ = now();
        RCLCPP_ERROR(
          get_logger(), "HOLDING POSITION at (%.2f, %.2f), no safe goal: %s", goal->x, goal->y,
          planned_->problem().c_str());
      }
      last_hold_ = goal;
    } else if (source != Source::kNone) {
      last_hold_.reset();
    }
    if (source != last_source_) {
      last_source_ = source;
      if (source == Source::kFixed) {
        RCLCPP_ERROR(
          get_logger(), "NO NAV2 ROUTE: %s. Driving the fixed route", planned_->problem().c_str());
      } else if (source == Source::kPlan) {
        RCLCPP_INFO(get_logger(), "Driving the Nav2 route");
      }
    }
    if (!goal) {
      if (planned_->stuck()) {
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 15000,
          "NO NAV_GOAL: %s. The MCB holds its last goal", planned_->problem().c_str());
      }
      return std::nullopt;
    }
    return Goal{goal->x, goal->y, 0};
  }

  std::optional<Goal> goal() const
  {
    return core_ ? core_->goal() : square_->goal();
  }

  void log_target()
  {
    if (core_ && core_->off_route()) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 15000,
        "NO NAV_GOAL: the robot is not on the route, so a waypoint could be behind a wall. "
        "The MCB holds its last goal. Drive onto a leg of the route to resume");
    }
    const auto goal = this->goal();
    if (!goal || (last_index_ && *last_index_ == goal->index)) {
      return;
    }
    last_index_ = goal->index;
    RCLCPP_INFO(
      get_logger(), "Target %zu at (%.3f, %.3f), %s", goal->index, goal->x, goal->y,
      !core_ ? "square" : core_->direction() > 0 ? "outbound" : "returning");
  }

  void publish()
  {
    const auto goal = planned_ ? planned_goal() : this->goal();
    if (!goal) {
      if (none_pub_) {
        std_msgs::msg::Header none;
        none.stamp = now();
        none_pub_->publish(none);
      }
      return;
    }
    PointStamped msg;
    msg.header.stamp = now();  // freshly decided
    msg.header.frame_id = frame_id_;
    msg.point.x = goal->x;
    msg.point.y = goal->y;
    msg.point.z = 0.0;
    pub_->publish(msg);
  }

  std::optional<RouteCore> core_;
  std::optional<SquareCore> square_;
  std::optional<PlannedRoute> planned_;  // planner:=nav2; replaces core_
  PlannedRoute::Source last_source_{PlannedRoute::Source::kNone};
  std::optional<Point> last_hold_;
  rclcpp::Time hold_logged_;
  std::string map_dir_;
  bool map_tried_{false};
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
  rclcpp_action::Client<ComputePath>::SharedPtr planner_;
  std::string frame_id_;
  std::optional<std::size_t> last_index_;
  rclcpp::Publisher<PointStamped>::SharedPtr pub_;
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr none_pub_;
  rclcpp::Subscription<RefSysStatus>::SharedPtr ref_sub_;
  rclcpp::Subscription<Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr timer_, ready_timer_;
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr ready_pub_;
};

}  // namespace thornbots_nav

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<thornbots_nav::WaypointNav>());
  rclcpp::shutdown();
  return 0;
}
