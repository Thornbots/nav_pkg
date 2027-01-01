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
}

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
  if (robot_id == 0) {
    return;
  }
  if (!have_ref_) {
    is_blue_ = is_blue;
  }
  have_ref_ = true;
  hp_ = hp;
  stage_ = game_stage;
  // Not stage 0: a rebooted MCB sends it mid-game.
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

// Hull of `from`'s tolerance disc and `to`. Do not widen it: the doorway has no room to spare.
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
  const double px = x_ - leg_x(to), py = y_ - p_.y[to];
  const double along = (px * ax + py * ay) / length;
  const double across = std::abs(px * ay - py * ax) / length;
  const double tangent = std::sqrt(length * length - r * r);
  return along >= 0.0 && along <= tangent * tangent / length && across * tangent <= along * r;
}

bool RouteCore::join()
{
  if (stage_ > 0 && stage_ < p_.in_game_stage) {
    return true;
  }
  const bool returning = hp_ <= p_.retreat_hp_ratio * p_.max_hp ||
    (rejoin_home_ && hp_ <= p_.advance_hp_ratio * p_.max_hp);
  const auto start = [&](std::size_t target) {
      target_ = target;
      direction_ = returning ? -1 : 1;
      played_ = true;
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

}
