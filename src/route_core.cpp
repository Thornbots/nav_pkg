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

// Ported from the MCB's SimpleAutoDriveCommand, minus its stuck timer and spin.

#include "thornbots_nav/route_core.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>

namespace thornbots_nav
{

namespace
{
bool all_finite(const std::vector<double> & values)
{
  for (const double v : values) {
    if (!std::isfinite(v)) {
      return false;
    }
  }
  return true;
}
}  // namespace

void validate(const RouteParams & p)
{
  if (p.x.size() < 2 || p.x.size() != p.y.size() || p.x.size() != p.tolerance_m.size()) {
    throw std::invalid_argument(
            "waypoints_x, waypoints_y and tolerances_m must have equal length >= 2");
  }
  if (!all_finite(p.x) || !all_finite(p.y) || !all_finite(p.tolerance_m)) {
    throw std::invalid_argument("waypoints and tolerances must be finite");
  }
  for (const double t : p.tolerance_m) {
    if (!(t > 0.0)) {
      throw std::invalid_argument("tolerances_m must be > 0");
    }
  }
  if (!std::isfinite(p.max_hp) || !(p.max_hp > 0.0)) {
    throw std::invalid_argument("max_hp must be finite and > 0");
  }
  if (!std::isfinite(p.retreat_hp_ratio) || !std::isfinite(p.advance_hp_ratio) ||
    !(p.retreat_hp_ratio > 0.0) || !(p.retreat_hp_ratio < p.advance_hp_ratio) ||
    !(p.advance_hp_ratio <= 1.0))
  {
    throw std::invalid_argument("need 0 < retreat_hp_ratio < advance_hp_ratio <= 1");
  }
}

RouteCore::RouteCore(RouteParams params)
: p_(std::move(params))
{
  validate(p_);
}

void RouteCore::on_ref_sys(int robot_id, bool is_blue, double hp, int game_stage)
{
  // ID 0 is unassigned: its team, HP and stage are not measurements.
  if (robot_id == 0) {
    return;
  }
  if (!have_ref_) {
    is_blue_ = is_blue;  // held for the run, as localization holds its team start
  }
  have_ref_ = true;
  hp_ = hp;
  stage_ = game_stage;
  // A stage before the game, seen after one, starts the next game's route. Stage 0 does
  // not count: a rebooted MCB sends it mid-game until the referee's next game status.
  if (stage_ == p_.in_game_stage) {
    played_ = true;
  } else if (played_ && stage_ > 0 && stage_ < p_.in_game_stage) {
    played_ = false;
    target_ = 0;
    direction_ = 1;
    ++restarts_;
  }
  step();
}

void RouteCore::rejoin(int direction)
{
  joined_ = false;
  target_ = 0;
  direction_ = direction;
  rejoin_home_ = direction < 0;
  step();
  rejoin_home_ = rejoin_home_ && !joined_;
}

void RouteCore::on_pose(double x, double y)
{
  have_pose_ = true;
  x_ = x;
  y_ = y;
  step();
}

std::optional<Goal> RouteCore::goal() const
{
  if (!have_ref_ || !have_pose_ || !joined_) {
    return std::nullopt;
  }
  return Goal{leg_x(target_), p_.y[target_], target_};
}

bool RouteCore::arrived(std::size_t i) const
{
  return std::hypot(x_ - leg_x(i), y_ - p_.y[i]) <= p_.tolerance_m[i];
}

// Every pose the route itself can produce between leaving `from` anywhere within its
// tolerance and reaching `to`: the convex hull of that disc and the point `to`. The
// straight line from any pose in it to `to` stays in it, so joining there drives
// nowhere the route would not. No margin is added: the doorway has none to give.
bool RouteCore::on_leg(std::size_t from, std::size_t to) const
{
  if (arrived(from)) {
    return true;
  }
  const double ax = leg_x(from) - leg_x(to), ay = p_.y[from] - p_.y[to];
  const double length = std::hypot(ax, ay);
  const double r = p_.tolerance_m[from];
  if (length <= r) {
    return false;
  }
  // Cone from `to`, tangent to the disc, up to the tangent points.
  const double px = x_ - leg_x(to), py = y_ - p_.y[to];
  const double along = (px * ax + py * ay) / length;
  const double across = std::abs(px * ay - py * ax) / length;
  const double tangent = std::sqrt(length * length - r * r);
  return along >= 0.0 && along <= tangent * tangent / length && across * tangent <= along * r;
}

// Choose the first target. A process that starts mid-game may be a replacement for one
// that died, so the robot can be anywhere: wait until it is on the route.
bool RouteCore::join()
{
  if (stage_ > 0 && stage_ < p_.in_game_stage) {
    return true;  // before a game the robot is at home: waypoint 0, outbound
  }
  const bool returning = hp_ <= p_.retreat_hp_ratio * p_.max_hp ||
    (rejoin_home_ && hp_ <= p_.advance_hp_ratio * p_.max_hp);
  const auto start = [&](std::size_t target) {
      target_ = target;
      direction_ = returning ? -1 : 1;
      played_ = true;  // so the next pre-game stage restarts the route at home
      return true;
    };
  for (std::size_t i = 0; i < p_.x.size(); ++i) {
    if (arrived(i)) {
      return start(i);
    }
  }
  if (p_.join_anywhere) {
    return (returning || stage_ == p_.in_game_stage) && start(returning ? 0 : p_.x.size() - 1);
  }
  for (std::size_t i = 0; i + 1 < p_.x.size(); ++i) {
    const bool out = on_leg(i, i + 1), back = on_leg(i + 1, i);
    if (out || back) {
      return start((returning ? back : !out) ? i : i + 1);
    }
  }
  return false;
}

void RouteCore::step()
{
  if (!have_ref_ || !have_pose_) {
    return;
  }
  if (!joined_ && !(joined_ = join())) {
    return;
  }
  const bool in_game = stage_ == p_.in_game_stage;
  const int last = static_cast<int>(p_.x.size()) - 1;

  int wanted = direction_;
  if (hp_ > p_.advance_hp_ratio * p_.max_hp) {
    wanted = 1;
  } else if (hp_ <= p_.retreat_hp_ratio * p_.max_hp) {
    wanted = -1;
  }
  // A flip re-traces the path: the next waypoint in the new direction is the
  // one just left. Heading out again waits for the game, like advancing does.
  if (wanted != direction_ && (wanted < 0 || in_game)) {
    direction_ = wanted;
    const int flipped = static_cast<int>(target_) + direction_;
    target_ = static_cast<std::size_t>(flipped < 0 ? 0 : (flipped > last ? last : flipped));
  }

  const int next = static_cast<int>(target_) + direction_;
  if (next < 0 || next > last || (direction_ > 0 && !in_game)) {
    return;
  }
  if (arrived(target_)) {
    target_ = static_cast<std::size_t>(next);
  }
}

}  // namespace thornbots_nav
