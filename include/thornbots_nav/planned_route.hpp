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

struct PlannedParams
{
  double corner_tolerance{0.0};  // m
  double plan_timeout{0.0};      // s
  double retry_period{0.0};      // s
  double fallback_delay{0.0};    // s
  double pose_timeout{0.0};      // s
};

void validate(const PlannedParams & params);

struct PlanRequest
{
  std::uint64_t id;
  Point start;
  Point goal;
};

class PlannedRoute
{
public:
  // kHold sends somewhere to stop: with no goal the MCB drives on to its last one.
  enum class Source {kNone, kPlan, kLastGoal, kFixed, kHold};

  PlannedRoute(RouteParams route, LegParams legs, PlannedParams params);

  void set_map(FieldGrid grid);
  std::optional<bool> is_blue() const {return mission_.is_blue();}

  void on_ref_sys(int robot_id, bool is_blue, double hp, int game_stage);
  void on_pose(double x, double y, double now);

  std::optional<PlanRequest> poll(double now);

  bool on_plan(std::uint64_t id, const std::vector<Point> & path);
  void on_plan_failed(std::uint64_t id, const std::string & why);

  std::optional<Point> goal() const {return goal_;}
  Source source() const {return source_;}
  int direction() const {return mission_.direction();}
  const std::vector<Point> & legs() const {return legs_;}
  bool stuck() const {return !goal_ && (no_hold_ || mission_.off_route());}
  const std::string & problem() const {return problem_;}

private:
  void drop_plan(const std::string & why);
  void follow_plan();
  std::optional<PlanRequest> request(double now);
  void choose_goal(double now);
  void hold(double now);

  PlannedParams p_;
  LegParams leg_params_;
  RouteCore mission_;
  RouteCore fixed_;
  std::optional<LegPlanner> planner_;

  std::optional<Point> robot_;
  double pose_time_{0.0};
  bool pose_lost_{false};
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
  std::optional<double> no_goal_since_;
  std::optional<Point> hold_;
  double hold_reach_{0.0};  // m
  bool no_hold_{false};

  std::optional<Point> goal_;
  Source source_{Source::kNone};
  std::string problem_;
};

}
