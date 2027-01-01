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

#include "thornbots_nav/planned_route.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>

namespace thornbots_nav
{

namespace
{
// Past its leg to the hold: braking and pose drift stay inside, a pose jump may not.
constexpr double kHoldReach = 0.5;  // m
// So the poll after the first without a goal holds: a normal reply has arrived by then.
constexpr double kHoldDelay = 0.05;  // s
constexpr double kBraking = 0.6;  // m
constexpr double kTopSpeed = 1.7;  // m/s

RouteParams ends_of(const RouteParams & route)
{
  validate(route);
  RouteParams p = route;
  p.x = {route.x.front(), route.x.back()};
  p.y = {route.y.front(), route.y.back()};
  p.tolerance_m = {route.tolerance_m.front(), route.tolerance_m.back()};
  p.join_anywhere = true;
  return p;
}
}

void validate(const PlannedParams & p)
{
  for (const double v : {p.corner_tolerance, p.plan_timeout, p.retry_period, p.fallback_delay,
      p.pose_timeout})
  {
    if (!std::isfinite(v) || !(v > 0.0)) {
      throw std::invalid_argument(
              "corner_tolerance, plan_timeout, retry_period, fallback_delay and pose_timeout "
              "must be > 0");
    }
  }
}

PlannedRoute::PlannedRoute(RouteParams route, LegParams legs, PlannedParams params)
: p_(params), leg_params_(legs), mission_(ends_of(route)), fixed_(std::move(route))
{
  validate(p_);
  validate(leg_params_);
}

void PlannedRoute::set_map(FieldGrid grid)
{
  planner_.emplace(leg_params_, std::move(grid));
  drop_plan("the planning map changed");
}

void PlannedRoute::on_ref_sys(int robot_id, bool is_blue, double hp, int game_stage)
{
  mission_.on_ref_sys(robot_id, is_blue, hp, game_stage);
  fixed_.on_ref_sys(robot_id, is_blue, hp, game_stage);
}

void PlannedRoute::on_pose(double x, double y, double now)
{
  robot_ = Point{x, y};
  pose_time_ = now;
  mission_.on_pose(x, y);
  fixed_.on_pose(x, y);
}

void PlannedRoute::drop_plan(const std::string & why)
{
  ++id_;
  pending_ = false;
  legs_.clear();
  leg_ = 0;
  next_request_.reset();
  problem_ = why;
}

std::optional<PlanRequest> PlannedRoute::poll(double now)
{
  goal_.reset();
  source_ = Source::kNone;
  no_hold_ = false;
  const auto target = mission_.goal();
  if (!target) {
    if (mission_.off_route()) {
      problem_ = "not in a game, and not at either end of the route";
    }
    hold_.reset();
    no_goal_since_.reset();
    return std::nullopt;
  }
  pose_lost_ = now - pose_time_ > p_.pose_timeout;
  if (pose_lost_) {
    problem_ = "the robot's pose stopped arriving";
    hold(now);
    return std::nullopt;
  }
  if (target_ != target->index || restarts_ != mission_.restarts()) {
    target_ = target->index;
    restarts_ = mission_.restarts();
    drop_plan("the destination changed");
  }
  if (!planner_) {
    problem_ = "no planning map";
    choose_goal(now);
    return std::nullopt;
  }
  follow_plan();
  if (pending_ && now >= deadline_) {
    on_plan_failed(id_, "no reply in time");
  }
  std::optional<PlanRequest> out;
  if (legs_.empty() && !pending_ && (!next_request_ || now >= *next_request_)) {
    next_request_ = now + p_.retry_period;
    out = request(now);
  }
  choose_goal(now);
  return out;
}

void PlannedRoute::follow_plan()
{
  if (legs_.empty()) {
    return;
  }
  // The grid may round away up to half the margin the legs were planned with.
  const double margin = leg_params_.leg_margin / 2;
  const double to_corner = distance(*robot_, legs_[leg_]);
  if (leg_ + 1 < legs_.size() && to_corner <= p_.corner_tolerance) {
    if (planner_->can_switch(*robot_, sent_, legs_[leg_ + 1], margin)) {
      ++leg_;
    } else if (to_corner <= leg_params_.corner_slack) {
      drop_plan("the next leg is blocked from its corner");
      return;
    }
  }
  if (!planner_->leg_clear(*robot_, legs_[leg_], 0.0)) {
    drop_plan("the leg is blocked from where the robot is");
  }
}

std::optional<PlanRequest> PlannedRoute::request(double now)
{
  const auto target = mission_.goal();
  const auto start = planner_->usable_start(*robot_);
  const auto goal = planner_->usable_goal({target->x, target->y});
  if (!start || !goal) {
    problem_ = !start ? "the robot's pose is inside an obstacle" : "the destination is blocked";
    return std::nullopt;
  }
  planned_goal_ = *goal;
  pending_ = true;
  deadline_ = now + p_.plan_timeout;
  return PlanRequest{++id_, *start, *goal};
}

bool PlannedRoute::on_plan(std::uint64_t id, const std::vector<Point> & path)
{
  if (!pending_ || id != id_) {
    return false;
  }
  pending_ = false;
  legs_ = planner_->legs(*robot_, sent_, path, planned_goal_);
  leg_ = 0;
  if (legs_.empty()) {
    problem_ = "the path has no safe straight legs";
    return false;
  }
  next_request_.reset();
  problem_.clear();
  return true;
}

void PlannedRoute::on_plan_failed(std::uint64_t id, const std::string & why)
{
  if (!pending_ || id != id_) {
    return;
  }
  pending_ = false;
  ++id_;
  problem_ = why;
}

void PlannedRoute::choose_goal(double now)
{
  if (!legs_.empty()) {
    waiting_since_.reset();
    fallback_ = false;
    goal_ = legs_[leg_];
    source_ = Source::kPlan;
  } else {
    if (!waiting_since_) {
      waiting_since_ = now;
    }
    if (!fallback_ && (!planner_ || now - *waiting_since_ >= p_.fallback_delay)) {
      fallback_ = true;
      if (planner_) {
        fixed_.rejoin(mission_.direction());
      }
    }
    if (fallback_) {
      const auto fixed = fixed_.goal();
      if (fixed && (!planner_ || planner_->can_switch(*robot_, sent_, {fixed->x, fixed->y}, 0.0))) {
        goal_ = Point{fixed->x, fixed->y};
        source_ = Source::kFixed;
      }
    } else if (sent_ && !hold_ && planner_->leg_clear(*robot_, *sent_, 0.0)) {
      goal_ = sent_;
      source_ = Source::kLastGoal;
    }
  }
  if (goal_) {
    hold_.reset();
    no_goal_since_.reset();
    sent_ = goal_;
  } else {
    hold(now);
  }
}

void PlannedRoute::hold(double now)
{
  if (!planner_) {
    if (sent_) {
      goal_ = sent_;
      source_ = Source::kFixed;
    } else {
      no_hold_ = true;
      if (!pose_lost_) {
        problem_ = "no planning map, and the robot is not on the fixed route";
      }
    }
    return;
  }
  if (!no_goal_since_) {
    no_goal_since_ = now;
  }
  const double delay = pose_lost_ ? 0.0 : sent_ ? kHoldDelay : p_.fallback_delay;
  if (!hold_ && now - *no_goal_since_ < delay) {
    return;
  }
  const bool strayed = !hold_ || distance(*robot_, *hold_) > hold_reach_;
  if (strayed || (!pose_lost_ && !planner_->leg_clear(*robot_, *hold_, 0.0))) {
    const double coast = kBraking + (pose_lost_ ? p_.pose_timeout * kTopSpeed : 0.0);
    if (const auto room = planner_->hold_point(*robot_, sent_, coast)) {
      hold_ = room;
      hold_reach_ = distance(*robot_, *room) + kHoldReach;
    } else if (!sent_) {
      // The MCB may still have an older process's goal; only re-engaging auto-drive clears it.
      no_hold_ = true;
      return;
    } else if (strayed) {
      hold_ = robot_;
      hold_reach_ = kHoldReach;
    }
  }
  goal_ = sent_ = hold_;
  source_ = Source::kHold;
}

}
