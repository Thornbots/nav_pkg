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
#include <optional>
#include <vector>

namespace thornbots_nav
{

// Red field coordinates, metres; blue mirrors x.
struct RouteParams
{
  std::vector<double> x;
  std::vector<double> y;
  std::vector<double> tolerance_m;
  double max_hp{0.0};
  double retreat_hp_ratio{0.0};
  double advance_hp_ratio{0.0};
  int in_game_stage{0};
  // Only for a caller that checks every leg itself.
  bool join_anywhere{false};
};

void validate(const RouteParams & params);

struct Goal
{
  double x;
  double y;
  std::size_t index;
};

class RouteCore
{
public:
  explicit RouteCore(RouteParams params);

  void on_ref_sys(int robot_id, bool is_blue, double hp, int game_stage);
  void on_pose(double x, double y);

  std::optional<Goal> goal() const;
  int direction() const {return direction_;}
  bool off_route() const {return have_ref_ && have_pose_ && !joined_;}

  void rejoin(int direction);
  std::optional<bool> is_blue() const
  {
    return have_ref_ ? std::optional<bool>(is_blue_) : std::nullopt;
  }
  unsigned restarts() const {return restarts_;}

private:
  void step();
  bool join();
  double leg_x(std::size_t i) const {return is_blue_ ? -p_.x[i] : p_.x[i];}
  bool arrived(std::size_t i) const;
  bool on_leg(std::size_t from, std::size_t to) const;

  RouteParams p_;
  bool have_ref_{false};
  bool have_pose_{false};
  bool is_blue_{false};
  double hp_{0.0};
  int stage_{0};
  bool joined_{false};
  bool played_{false};
  double x_{0.0};
  double y_{0.0};
  std::size_t target_{0};
  int direction_{1};  // +1 outbound, -1 home
  bool rejoin_home_{false};
  unsigned restarts_{0};
};

}
