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

#include "thornbots_nav/square_core.hpp"

#include <array>
#include <cmath>
#include <stdexcept>

namespace thornbots_nav
{

namespace
{
constexpr std::array<std::array<double, 2>, 4> kCorners{{{0, 0}, {1, 0}, {1, 1}, {0, 1}}};
}

SquareCore::SquareCore(double side_m, double tolerance_m)
: side_(side_m), tolerance_(tolerance_m)
{
  if (!std::isfinite(side_m) || !(side_m > 0.0) || !std::isfinite(tolerance_m) ||
    !(tolerance_m > 0.0) || !(tolerance_m < side_m / 2))
  {
    throw std::invalid_argument("need square_side_m > 0 and 0 < square_tolerance_m < side / 2");
  }
}

void SquareCore::on_pose(double x, double y)
{
  x_ = x;
  y_ = y;
  if (!x0_) {
    x0_ = x;
    y0_ = y;
  }
  const auto g = goal();
  if (std::hypot(x_ - g->x, y_ - g->y) <= tolerance_) {
    target_ = (target_ + 1) % kCorners.size();
  }
}

std::optional<Goal> SquareCore::goal() const
{
  if (!x0_) {
    return std::nullopt;
  }
  const auto & c = kCorners[target_];
  return Goal{*x0_ + side_ * c[0], *y0_ + side_ * c[1], target_};
}

}
