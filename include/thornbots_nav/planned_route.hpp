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

// The match route driven on Nav2 plans, with the fixed route as fallback; see README.md.
// ROS-free: the caller sends the requests and brings back the replies.

#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "thornbots_nav/leg_planner.hpp"
#include "thornbots_nav/route_core.hpp"

namespace thornbots_nav
{

// Defaults live in config/nav2.yaml.
struct PlannedParams
{
  double corner_tolerance{0.0};  // m from a corner where the next leg may start
  double plan_timeout{0.0};      // s to wait for a reply
  double retry_period{0.0};      // s between requests that failed
  double fallback_delay{0.0};    // s without a planned route before the fixed one
};

// Throws std::invalid_argument unless all are finite and > 0.
void validate(const PlannedParams & params);

// Planning around other robots. Defaults live in config/nav2.yaml.
struct ObstacleParams
{
  double radius{0.0};      // m from a reported position that its robot may reach
  double timeout{0.0};     // s a report stays valid
  double confirm{0.0};     // s the route must stay blocked before planning a detour
  double lookahead{0.0};   // m of the route ahead that is checked
  double max_detour{0.0};  // m a detour may add
  double retry{0.0};       // s before trying again when there is no way round
};

// Throws std::invalid_argument unless all are finite and > 0.
void validate(const ObstacleParams & params);

struct PlanRequest
{
  std::uint64_t id;
  Point start;
  Point goal;
  std::vector<Disc> discs{};  // to plan around, besides the map
};

class PlannedRoute
{
public:
  enum class Source {kNone, kPlan, kLastGoal, kFixed};

  // Drives between the first and last waypoint of `route`; the others are only for the
  // fixed fallback. Validates; throws std::invalid_argument. Without `obstacles` other
  // robots are ignored.
  PlannedRoute(
    RouteParams route, LegParams legs, PlannedParams params,
    std::optional<ObstacleParams> obstacles = std::nullopt);

  // The held team's field. Without one the fixed route runs unchecked, as planner:=fixed.
  void set_map(FieldGrid grid);
  std::optional<bool> is_blue() const {return mission_.is_blue();}

  void on_ref_sys(int robot_id, bool is_blue, double hp, int game_stage);
  void on_pose(double x, double y);
  // Every other robot seen, replacing the last report. `stamp` is on poll()'s clock.
  void on_robots(const std::vector<Point> & robots, double stamp);

  // Call at the publish rate: updates goal(), and returns a request to send if one is due.
  std::optional<PlanRequest> poll(double now);

  // A reply to any request but the latest is ignored. True if the plan is now driven.
  bool on_plan(std::uint64_t id, const std::vector<Point> & path);
  void on_plan_failed(std::uint64_t id, const std::string & why);

  // What poll() decided to send; empty means send nothing.
  std::optional<Point> goal() const {return goal_;}
  Source source() const {return source_;}
  int direction() const {return mission_.direction();}
  const std::vector<Point> & legs() const {return legs_;}
  // How many robots the driven plan goes around; 0 for a plan on the map alone.
  std::size_t avoided() const {return avoided_;}
  // No goal, and not just waiting for the first replies.
  bool stuck() const {return !goal_ && (fallback_ || mission_.off_route());}
  // Why there is no planned route, or why the last one was dropped.
  const std::string & problem() const {return problem_;}

private:
  void drop_plan(const std::string & why);
  void follow_plan();
  std::optional<PlanRequest> request(double now);
  void choose_goal(double now);
  std::optional<PlanRequest> detour(double now);
  bool route_blocked() const;
  double length_left() const;

  PlannedParams p_;
  LegParams leg_params_;
  RouteCore mission_;  // which end to drive to
  RouteCore fixed_;
  std::optional<LegPlanner> planner_;

  std::optional<Point> robot_;
  std::optional<Point> sent_;  // the goal the firmware holds
  std::optional<std::size_t> target_;
  unsigned restarts_{0};

  std::vector<Point> legs_;
  std::size_t leg_{0};
  std::uint64_t id_{0};
  Point planned_goal_;
  bool pending_{false};
  double deadline_{0.0};
  std::optional<double> next_request_;
  std::optional<double> waiting_since_;
  bool fallback_{false};

  std::optional<ObstacleParams> obstacles_;
  std::vector<Disc> robots_;
  double robots_stamp_{0.0};
  std::optional<LegPlanner> around_;  // planner_ and the robots of the pending detour
  bool pending_detour_{false};
  std::size_t avoided_{0};
  std::optional<double> blocked_since_, detour_end_, next_detour_;

  std::optional<Point> goal_;
  Source source_{Source::kNone};
  std::string problem_;
};

}  // namespace thornbots_nav
