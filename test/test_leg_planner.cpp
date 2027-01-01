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

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "field.hpp"

namespace thornbots_nav
{
namespace
{
// Map reads, not time: a busy machine cannot fail the test.
constexpr std::size_t kMostLookups = 700000;

double true_margin(const std::vector<Rect> & shapes, const Point & p, double half)
{
  double least = 10.0;
  for (const auto & r : shapes) {
    const double dx = std::max({r.x0 - p.x, p.x - r.x1, 0.0});
    const double dy = std::max({r.y0 - p.y, p.y - r.y1, 0.0});
    least = std::min(least, std::max(dx, dy) - half);
  }
  return least;
}

double least_true_margin(
  const std::vector<Rect> & shapes, const Point & a, const Point & b, double half)
{
  double least = 10.0;
  for (int i = 0; i <= 1000; ++i) {
    const double t = i / 1000.0;
    least = std::min(
      least, true_margin(shapes, {a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)}, half));
  }
  return least;
}

TEST(FieldGrid, DistancesNeverOverstateTheGap)
{
  const auto shapes = field_shapes();
  const auto grid = make_grid(shapes);
  for (double x = -5.9; x < 6.0; x += 0.0931) {
    for (double y = -3.9; y < 4.0; y += 0.0917) {
      const double truth = std::min(true_margin(shapes, {x, y}, 0.0), FieldGrid::kReach);
      EXPECT_LE(grid.square({x, y}), truth + 1e-6) << x << ", " << y;
      EXPECT_GE(grid.square({x, y}), truth - 2 * kRes) << x << ", " << y;
      EXPECT_GE(grid.round({x, y}), grid.square({x, y}) - kRes);
    }
  }
}

TEST(FieldGrid, OffTheGridIsBlocked)
{
  const FieldGrid open(0.1, {0.0, 0.0}, 20, 10, std::vector<std::uint8_t>(200, 0));
  EXPECT_EQ(open.square({-0.1, 0.5}), 0.0);
  EXPECT_EQ(open.square({std::nan(""), 0.5}), 0.0);
  EXPECT_NEAR(open.square({1.0, 0.5}), 0.45, 0.06);
  EXPECT_THROW(FieldGrid(0.1, {0.0, 0.0}, 20, 10, {}), std::invalid_argument);
}

TEST(LegPlanner, RejectsBadParameters)
{
  EXPECT_NO_THROW(validate(leg_params()));
  auto p = leg_params();
  p.half_width = 0.0;
  EXPECT_THROW(validate(p), std::invalid_argument);
  p = leg_params();
  p.leg_margin = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(validate(p), std::invalid_argument);
  p = leg_params();
  p.comfort_margin = 0.01;
  EXPECT_THROW(validate(p), std::invalid_argument);
  p = leg_params();
  p.start_overlap = 0.4;
  EXPECT_THROW(validate(p), std::invalid_argument);
}

TEST(LegPlanner, LegsCrossNoWall)
{
  const LegPlanner planner(leg_params(), make_grid(field_shapes()));
  EXPECT_FALSE(planner.leg_clear(kHome, kPipes, 0.0));
  EXPECT_FALSE(planner.leg_clear(kHome, {-2.4, -0.55}, 0.0));
  EXPECT_TRUE(planner.leg_clear({-5.25, -0.55}, {-2.4, -0.55}, 0.05));
  EXPECT_FALSE(planner.leg_clear({-5.25, -0.55}, {-2.4, 1.0}, 0.0));
}

TEST(LegPlanner, AnOverlappedStartMayLeaveButNotGoDeeper)
{
  const LegPlanner planner(leg_params(), make_grid(field_shapes()));
  const Point shallow{-5.74, -2.5};
  EXPECT_LT(planner.margin(shallow), 0.0);
  EXPECT_TRUE(planner.leg_clear(shallow, {-5.0, -2.5}, 0.05));
  EXPECT_TRUE(planner.usable_start(shallow));
  EXPECT_FALSE(planner.leg_clear(shallow, {-5.74, -1.0}, 0.05));
  const Point deep{-5.85, -2.5};
  EXPECT_FALSE(planner.leg_clear(deep, {-5.0, -2.5}, 0.05));
  EXPECT_FALSE(planner.usable_start(deep));
  EXPECT_FALSE(planner.usable_start({-3.5, -2.0}));
}

TEST(LegPlanner, BlockedGoalMovesToTheNearestUsablePoint)
{
  const LegPlanner planner(leg_params(), make_grid(field_shapes()));
  EXPECT_EQ(distance(*planner.usable_goal(kPipes), kPipes), 0.0);
  const Point near_bucket{0.0, -2.55};
  const auto moved = planner.usable_goal(near_bucket);
  ASSERT_TRUE(moved);
  EXPECT_TRUE(planner.can_spin(*moved));
  EXPECT_LT(distance(*moved, near_bucket), 0.3);
  EXPECT_FALSE(planner.usable_goal({-3.5, -2.0}));
}

TEST(LegPlanner, SwitchChecksTheCentrelineTheFirmwareMayFollow)
{
  const LegPlanner planner(leg_params(), make_grid(field_shapes()));
  const Point robot{-3.60, -0.55}, previous{-3.80, -0.55}, north{-3.60, 0.6};
  EXPECT_TRUE(planner.can_switch(robot, std::nullopt, north, 0.0));
  EXPECT_FALSE(planner.can_switch(robot, previous, north, 0.0));
}

int check_everywhere(const Doorway & door)
{
  int starts = 0, failed = 0;
  for (const bool blue : {false, true}) {
    auto shapes = field_shapes(door);
    const auto grid = make_grid(shapes, blue);
    if (blue) {
      for (auto & r : shapes) {
        r = {-r.x1, r.y0, -r.x0, r.y1};
      }
    }
    const LegPlanner planner(leg_params(), grid);
    const Point home{blue ? -kHome.x : kHome.x, kHome.y};
    const auto check = [&](const Point & from, const Point & to) {
        const auto start = planner.usable_start(from);
        const auto legs = start ?
          planner.legs(from, std::nullopt, plan(grid, *start, to), to) : std::vector<Point>{};
        Point last = from;
        for (const auto & leg : legs) {
          EXPECT_GE(least_true_margin(shapes, last, leg, 0.32), 0.0)
            << (blue ? "blue " : "red ") << from.x << ", " << from.y << " to " << to.x;
          EXPECT_TRUE(planner.can_spin(leg));
          last = leg;
        }
        if (!legs.empty()) {
          EXPECT_EQ(distance(last, to), 0.0);
        }
        return !legs.empty();
      };
    EXPECT_TRUE(check(home, kPipes)) << blue;
    EXPECT_TRUE(check(kPipes, home)) << blue;
    for (double x = -5.8; x < 5.9; x += 0.9) {
      for (double y = -3.7; y < 3.8; y += 0.7) {
        if (planner.margin({x, y}) < 0.05) {
          continue;
        }
        for (const auto & to : {home, kPipes}) {
          ++starts;
          failed += !check({x, y}, to);
        }
      }
    }
  }
  EXPECT_GT(starts, 200);
  return failed;
}

TEST(LegPlanner, NominalField) {EXPECT_EQ(check_everywhere({}), 0);}

// A few starts beside the wall's end have no legs; the fallback covers them.
TEST(LegPlanner, NarrowDoorwayWallMoved) {EXPECT_LE(check_everywhere({0.095, 0.0}), 2);}
TEST(LegPlanner, NarrowDoorwayHighGroundMoved) {EXPECT_LE(check_everywhere({0.0, 0.095}), 2);}
TEST(LegPlanner, NarrowDoorwayBothMoved) {EXPECT_LE(check_everywhere({0.0475, 0.0475}), 2);}

TEST(LegPlanner, ImpassableDoorwayGivesNoLegs)
{
  const auto grid = make_grid(field_shapes({0.3, 0.0}));
  const LegPlanner planner(leg_params(), grid);
  std::vector<Point> path;
  for (double x = -5.25; x < -2.4; x += kRes) {
    path.push_back({x, -0.65});
  }
  EXPECT_TRUE(planner.legs({-5.25, -0.8}, std::nullopt, path, {-2.0, -0.65}).empty());
  EXPECT_TRUE(planner.legs(kHome, std::nullopt, {}, kPipes).empty());
}

TEST(LegPlanner, RealNav2PathsGiveTheSameLegsForLittleWork)
{
  std::ifstream file(std::string(TEST_DATA_DIR) + "/nav2_paths.txt");
  ASSERT_TRUE(file);
  int cases = 0;
  for (std::string name, path_line, legs_line; std::getline(file, name) &&
    std::getline(file, path_line) && std::getline(file, legs_line); ++cases)
  {
    SCOPED_TRACE(name);
    const bool blue = name.rfind("blue", 0) == 0;
    const LegPlanner planner(leg_params(), make_grid(field_shapes(), blue));
    // mm, each relative to the one before
    std::vector<Point> path;
    std::istringstream points(path_line);
    int x = 0, y = 0;
    for (int dx = 0, dy = 0; points >> dx >> dy; ) {
      x += dx;
      y += dy;
      path.push_back({x / 1000.0, y / 1000.0});
    }
    ASSERT_GT(path.size(), 100u);
    std::vector<Point> expected;
    std::istringstream corners(legs_line);
    for (Point p; corners >> p.x >> p.y; ) {
      expected.push_back(p);
    }
    const Point goal = expected.back();
    const auto legs = planner.legs(path.front(), path.front(), path, goal);
    ASSERT_EQ(legs.size(), expected.size());
    for (std::size_t i = 0; i < legs.size(); ++i) {
      EXPECT_LT(distance(legs[i], expected[i]), 1e-3) << "corner " << i;
    }
    EXPECT_LT(planner.lookups(), kMostLookups);
  }
  EXPECT_EQ(cases, 6);
}

}
}
