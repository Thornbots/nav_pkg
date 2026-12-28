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

#include "thornbots_nav/planned_route.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace thornbots_nav
{

namespace
{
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
}  // namespace

void validate(const PlannedParams & p)
{
  for (const double v : {p.corner_tolerance, p.plan_timeout, p.retry_period, p.fallback_delay}) {
    if (!std::isfinite(v) || !(v > 0.0)) {
      throw std::invalid_argument(
              "corner_tolerance, plan_timeout, retry_period and fallback_delay must be > 0");
    }
  }
}

void validate(const ObstacleParams & p)
{
  for (const double v : {p.radius, p.timeout, p.confirm, p.lookahead, p.max_detour, p.retry}) {
    if (!std::isfinite(v) || !(v > 0.0)) {
      throw std::invalid_argument("every obstacle parameter must be > 0");
    }
  }
}

PlannedRoute::PlannedRoute(
  RouteParams route, LegParams legs, PlannedParams params,
  std::optional<ObstacleParams> obstacles)
: p_(params), leg_params_(legs), mission_(ends_of(route)), fixed_(std::move(route)),
  obstacles_(obstacles)
{
  validate(p_);
  validate(leg_params_);
  if (obstacles_) {
    validate(*obstacles_);
  }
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

void PlannedRoute::on_pose(double x, double y)
{
  robot_ = Point{x, y};
  mission_.on_pose(x, y);
  fixed_.on_pose(x, y);
}

void PlannedRoute::on_robots(const std::vector<Point> & robots, double stamp)
{
  if (!obstacles_) {
    return;
  }
  robots_.clear();
  for (const auto & robot : robots) {
    robots_.push_back({robot, obstacles_->radius});
  }
  robots_stamp_ = stamp;
}

// Also makes the reply to any request still out stale.
void PlannedRoute::drop_plan(const std::string & why)
{
  ++id_;
  pending_ = pending_detour_ = false;
  avoided_ = 0;
  blocked_since_.reset();
  detour_end_.reset();
  next_detour_.reset();
  legs_.clear();
  leg_ = 0;
  next_request_.reset();
  problem_ = why;
}

std::optional<PlanRequest> PlannedRoute::poll(double now)
{
  goal_.reset();
  source_ = Source::kNone;
  const auto target = mission_.goal();
  if (!target) {
    if (mission_.off_route()) {
      problem_ = "not in a game, and not at either end of the route";
    }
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
  } else if (obstacles_ && !legs_.empty() && !pending_) {
    out = detour(now);
  }
  choose_goal(now);
  return out;
}

void PlannedRoute::follow_plan()
{
  if (legs_.empty()) {
    return;
  }
  // Legs were planned with leg_margin from anywhere within corner_slack; half of it is
  // left for what the grid rounds away.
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

bool PlannedRoute::route_blocked() const
{
  const double step = planner_->params().corner_slack;
  double ahead = 0.0;
  Point from = *robot_;
  for (std::size_t i = leg_; i < legs_.size(); from = legs_[i++]) {
    const double length = distance(from, legs_[i]);
    for (double s = 0.0; ; s = std::min(s + step, length)) {
      if (ahead + s > obstacles_->lookahead) {
        return false;
      }
      const double t = length > 0.0 ? s / length : 0.0;
      const Point p{from.x + t * (legs_[i].x - from.x), from.y + t * (legs_[i].y - from.y)};
      for (const auto & robot : robots_) {
        if (square_distance(p, robot) < leg_params_.half_width) {
          return true;
        }
      }
      if (s >= length) {
        break;
      }
    }
    ahead += length;
  }
  return false;
}

double PlannedRoute::length_left() const
{
  double out = 0.0;
  Point from = *robot_;
  for (std::size_t i = leg_; i < legs_.size(); from = legs_[i++]) {
    out += distance(from, legs_[i]);
  }
  return out;
}

// The current plan is driven until a detour replaces it, and stands if there is none.
std::optional<PlanRequest> PlannedRoute::detour(double now)
{
  if (std::abs(now - robots_stamp_) > obstacles_->timeout || !route_blocked()) {
    blocked_since_.reset();
    detour_end_.reset();
    return std::nullopt;
  }
  if (!blocked_since_) {
    blocked_since_ = now;
  }
  if (now - *blocked_since_ < obstacles_->confirm || (next_detour_ && now < *next_detour_)) {
    return std::nullopt;
  }
  // Nav2 needs a moment to pick up the changed map, so the first replies may fail.
  if (!detour_end_) {
    detour_end_ = now + p_.fallback_delay;
  } else if (now >= *detour_end_) {
    detour_end_.reset();
    next_detour_ = now + obstacles_->retry;
    return std::nullopt;
  }
  next_detour_ = now + p_.retry_period;
  around_ = planner_;
  around_->set_discs(robots_);
  const auto target = mission_.goal();
  const auto start = around_->usable_start(*robot_);
  const auto goal = around_->usable_goal({target->x, target->y});
  if (!start || !goal) {
    return std::nullopt;
  }
  planned_goal_ = *goal;
  pending_ = pending_detour_ = true;
  deadline_ = now + p_.plan_timeout;
  return PlanRequest{++id_, *start, *goal, robots_};
}

bool PlannedRoute::on_plan(std::uint64_t id, const std::vector<Point> & path)
{
  if (!pending_ || id != id_) {
    return false;
  }
  pending_ = false;
  if (pending_detour_) {
    pending_detour_ = false;
    const double limit = length_left() + obstacles_->max_detour;
    auto legs = around_->legs(*robot_, sent_, path, planned_goal_);
    if (legs.empty()) {
      return false;
    }
    std::swap(legs, legs_);
    const auto leg = std::exchange(leg_, 0);
    if (length_left() > limit) {
      std::swap(legs, legs_);
      leg_ = leg;
      return false;
    }
    avoided_ = robots_.size();
    blocked_since_.reset();
    detour_end_.reset();
    return true;
  }
  avoided_ = 0;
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
  if (!std::exchange(pending_detour_, false)) {
    problem_ = why;
  }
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
    } else if (sent_ && planner_->leg_clear(*robot_, *sent_, 0.0)) {
      goal_ = sent_;
      source_ = Source::kLastGoal;
    }
  }
  if (goal_) {
    sent_ = goal_;
  }
}

}  // namespace thornbots_nav
