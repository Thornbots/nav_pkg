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
#include <vector>

namespace thornbots_nav
{

struct Point
{
  double x{0.0};
  double y{0.0};
};

double distance(const Point & a, const Point & b);

// Off the grid is blocked.
class FieldGrid
{
public:
  // `blocked` is row-major from (origin.x, origin.y), the lowest corner.
  FieldGrid(
    double resolution, Point origin, std::size_t width, std::size_t height,
    const std::vector<std::uint8_t> & blocked);

  // m, at most kReach. square() measures the larger axis offset, round() the straight distance.
  double square(const Point & p) const;
  double round(const Point & p) const;
  double resolution() const {return resolution_;}
  // Centre of the cell under p: distances are exact there.
  Point centre(const Point & p) const;

  static constexpr double kReach = 1.0;  // m

private:
  std::optional<std::size_t> cell(const Point & p, double & dx, double & dy) const;

  double resolution_;
  Point origin_;
  std::size_t width_, height_;
  std::vector<float> square_, round_;
};

// Metres; config/nav2.yaml says what each one is.
struct LegParams
{
  double half_width{0.0};
  double spin_radius{0.0};
  double leg_margin{0.0};
  double spin_margin{0.0};
  double hold_spin_margin{0.0};
  double comfort_margin{0.0};
  double corner_slack{0.0};
  double corner_cost{0.0};
  double handoff_radius{0.0};
  double goal_search{0.0};
  double start_overlap{0.0};
};

void validate(const LegParams & params);

class LegPlanner
{
public:
  LegPlanner(LegParams params, FieldGrid grid);

  // Negative means contact.
  double margin(const Point & p) const
  {
    ++lookups_;
    return grid_.square(p) - p_.half_width;
  }
  std::size_t lookups() const {return lookups_;}
  bool can_spin(const Point & p) const;

  bool leg_clear(const Point & from, const Point & to, double min_margin) const;

  bool can_switch(
    const Point & robot, const std::optional<Point> & previous, const Point & to,
    double min_margin) const;

  std::optional<Point> usable_goal(const Point & p) const;
  std::optional<Point> usable_start(const Point & robot) const;
  // Nearest point to stop and spin at. The robot may first coast `coast` m towards `heading`.
  std::optional<Point> hold_point(
    const Point & robot, const std::optional<Point> & heading, double coast) const;

  std::vector<Point> legs(
    const Point & robot, const std::optional<Point> & previous,
    const std::vector<Point> & path, const Point & goal) const;

  const LegParams & params() const {return p_;}

private:
  std::vector<Point> gap_corners(
    const std::vector<Point> & path, std::size_t first, std::size_t last, double side) const;
  std::vector<Point> shortest(
    const std::vector<Point> & nodes, const std::optional<Point> & previous) const;
  bool has_room(const Point & p, double spin_margin) const;
  template<typename Usable>
  std::optional<Point> nearest(const Point & p, Usable usable) const;
  Point slack_point(const Point & corner, int i) const;
  double slack_margin(const Point & from, const Point & to, double least) const;
  double least_margin(
    const Point & from, const Point & to, double enough, double cap) const;
  double cost(const Point & from, const Point & to, double margin) const;

  LegParams p_;
  FieldGrid grid_;
  mutable std::size_t lookups_{0};
};

}
