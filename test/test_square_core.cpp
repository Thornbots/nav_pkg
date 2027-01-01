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

#include <gtest/gtest.h>

#include <limits>
#include <stdexcept>

#include "thornbots_nav/square_core.hpp"

namespace thornbots_nav
{
namespace
{

void expect_goal(const SquareCore & core, double x, double y, std::size_t index)
{
  const auto g = core.goal();
  ASSERT_TRUE(g.has_value());
  EXPECT_NEAR(g->x, x, 1e-9);
  EXPECT_NEAR(g->y, y, 1e-9);
  EXPECT_EQ(g->index, index);
}

TEST(SquareCore, NoGoalBeforeTheFirstPose)
{
  SquareCore core(1.0, 0.2);
  EXPECT_FALSE(core.goal().has_value());
}

TEST(SquareCore, LoopsPlusXThenPlusYFromTheFirstPose)
{
  SquareCore core(1.0, 0.2);
  core.on_pose(2.0, -3.0);
  expect_goal(core, 3.0, -3.0, 1);
  core.on_pose(2.5, -3.0);
  expect_goal(core, 3.0, -3.0, 1);
  core.on_pose(2.9, -3.0);
  expect_goal(core, 3.0, -2.0, 2);
  core.on_pose(3.0, -2.1);
  expect_goal(core, 2.0, -2.0, 3);
  core.on_pose(2.1, -2.0);
  expect_goal(core, 2.0, -3.0, 0);
  core.on_pose(2.0, -2.9);
  expect_goal(core, 3.0, -3.0, 1);
}

TEST(SquareCore, LaterPosesNeverMoveTheAnchor)
{
  SquareCore core(1.0, 0.2);
  core.on_pose(0.0, 0.0);
  core.on_pose(5.0, 5.0);
  expect_goal(core, 1.0, 0.0, 1);
}

TEST(SquareCore, ToleranceIsInclusiveAndSideScales)
{
  SquareCore core(2.0, 0.25);
  core.on_pose(0.0, 0.0);
  core.on_pose(1.75, 0.0);
  expect_goal(core, 2.0, 2.0, 2);
}

TEST(SquareCore, RejectsBadParameters)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(SquareCore(0.0, 0.1), std::invalid_argument);
  EXPECT_THROW(SquareCore(-1.0, 0.1), std::invalid_argument);
  EXPECT_THROW(SquareCore(nan, 0.1), std::invalid_argument);
  EXPECT_THROW(SquareCore(1.0, 0.0), std::invalid_argument);
  EXPECT_THROW(SquareCore(1.0, 0.5), std::invalid_argument);
  EXPECT_THROW(SquareCore(1.0, nan), std::invalid_argument);
  EXPECT_NO_THROW(SquareCore(1.0, 0.2));
}

}
}
