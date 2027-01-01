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

#include "thornbots_nav/route_core.hpp"

namespace thornbots_nav
{

class SquareCore
{
public:
  SquareCore(double side_m, double tolerance_m);

  void on_pose(double x, double y);

  std::optional<Goal> goal() const;

private:
  double side_;
  double tolerance_;
  std::optional<double> x0_, y0_;
  double x_{0.0}, y_{0.0};
  std::size_t target_{1};
};

}
