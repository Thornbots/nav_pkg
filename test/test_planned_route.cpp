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

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <optional>
#include <stdexcept>
#include <vector>

#include "field.hpp"

namespace thornbots_nav
{
namespace
{

using Source = PlannedRoute::Source;
constexpr int kInGame = 4, kPreGame = 2;
constexpr double kTick = 0.1;

// A robot that drives straight at the last goal it was sent, as the firmware does, with
// Nav2 played by plan(). Every step checks the chassis against the map.
struct Drive
{
  explicit Drive(Point start, Doorway door = {}, bool with_map = true)
  : grid(make_grid(field_shapes(door))), checker(leg_params(), grid),
    route(match_route(), leg_params(), planned_params()), robot(start)
  {
    if (with_map) {
      route.set_map(grid);
    }
  }

  void feed()
  {
    route.on_pose(robot.x, robot.y);
    route.on_ref_sys(id, false, hp, stage);
  }

  void tick()
  {
    feed();
    if (const auto request = route.poll(now)) {
      requests.push_back(*request);
      if (nav2_alive) {
        const auto path = plan(grid, request->start, request->goal);
        path.empty() ? route.on_plan_failed(request->id, "no path") :
        static_cast<void>(route.on_plan(request->id, path));
      }
    }
    if (const auto goal = route.goal()) {
      held = goal;
      EXPECT_TRUE(checker.leg_clear(robot, *goal, 0.0))
        << "unsafe goal " << goal->x << ", " << goal->y << " from " << robot.x << ", " << robot.y;
    }
    now += kTick;
    if (held && moving) {
      const double gap = distance(robot, *held);
      const double step = std::min(1.7, 2.0 * gap) * kTick;
      if (gap > 1e-9) {
        robot.x += (held->x - robot.x) * step / gap;
        robot.y += (held->y - robot.y) * step / gap;
      }
      least = std::min(least, checker.margin(robot));
    }
  }

  bool drive_to(const Point & to, double limit = 30.0)
  {
    for (const double end = now + limit; now < end; ) {
      tick();
      if (distance(robot, to) < 0.05) {
        return true;
      }
    }
    return false;
  }

  FieldGrid grid;
  LegPlanner checker;
  PlannedRoute route;
  Point robot;
  int id{7}, stage{kInGame};
  double hp{400.0}, now{100.0}, least{10.0};
  bool nav2_alive{true}, moving{true};
  std::optional<Point> held;
  std::vector<PlanRequest> requests;
};

TEST(PlannedRoute, RejectsBadParameters)
{
  auto p = planned_params();
  p.plan_timeout = 0.0;
  EXPECT_THROW(PlannedRoute(match_route(), leg_params(), p), std::invalid_argument);
  p.plan_timeout = std::numeric_limits<double>::infinity();
  EXPECT_THROW(PlannedRoute(match_route(), leg_params(), p), std::invalid_argument);
}

TEST(PlannedRoute, DrivesOutRetreatsAndHeadsOutAgainOnOnePlanEach)
{
  Drive run(kHome);
  EXPECT_TRUE(run.drive_to(kPipes));
  EXPECT_EQ(run.route.source(), Source::kPlan);
  run.hp = 100.0;
  EXPECT_TRUE(run.drive_to(kHome));
  run.hp = 400.0;
  EXPECT_TRUE(run.drive_to(kPipes));
  EXPECT_EQ(run.requests.size(), 3u);
  EXPECT_GE(run.least, 0.0);
}

TEST(PlannedRoute, WaitsAtHomeBeforeTheGame)
{
  Drive run(kHome);
  run.stage = kPreGame;
  for (int i = 0; i < 30; ++i) {
    run.tick();
  }
  EXPECT_LT(distance(run.robot, kHome), 0.05);
  run.stage = kInGame;
  EXPECT_TRUE(run.drive_to(kPipes));
}

TEST(PlannedRoute, NarrowDoorwayIsDrivenSafely)
{
  for (const Doorway door : {Doorway{0.095, 0.0}, {0.0, 0.095}, {0.0475, 0.0475}}) {
    Drive run(kHome, door);
    EXPECT_TRUE(run.drive_to(kPipes));
    run.hp = 100.0;
    EXPECT_TRUE(run.drive_to(kHome));
    EXPECT_GE(run.least, 0.0);
  }
}

TEST(PlannedRoute, StartsOffTheRouteWhereTheFixedRouteCannot)
{
  for (const Point start : {Point{-2.4, -3.0}, {-5.0, 1.5}, {3.0, 1.0}, {1.5, -3.0}}) {
    Drive run(start);
    EXPECT_TRUE(run.drive_to(kPipes)) << start.x << ", " << start.y;
    EXPECT_GE(run.least, 0.0);
  }
}

TEST(PlannedRoute, FallsBackToTheFixedRouteWithoutNav2AndReturns)
{
  Drive run(kHome);
  run.nav2_alive = false;
  EXPECT_TRUE(run.drive_to({-5.25, -0.55}));
  EXPECT_EQ(run.route.source(), Source::kFixed);
  EXPECT_TRUE(run.drive_to(kPipes));
  run.hp = 100.0;  // retreats on the fixed route too
  EXPECT_TRUE(run.drive_to({-5.25, -0.55}));
  EXPECT_EQ(run.route.source(), Source::kFixed);
  run.nav2_alive = true;
  EXPECT_TRUE(run.drive_to(kHome));
  EXPECT_EQ(run.route.source(), Source::kPlan);
  EXPECT_GE(run.least, 0.0);
}

TEST(PlannedRoute, LosingNav2MidRouteChangesNothing)
{
  Drive run(kHome);
  EXPECT_FALSE(run.drive_to(kPipes, 1.5));
  run.nav2_alive = false;
  EXPECT_TRUE(run.drive_to(kPipes));
  EXPECT_EQ(run.route.source(), Source::kPlan);
}

TEST(PlannedRoute, WithoutAMapItIsTheFixedRoute)
{
  Drive run(kHome, {}, false);
  RouteCore fixed(match_route());
  const auto drive = [&](int ticks) {
      for (int i = 0; i < ticks; ++i) {
        fixed.on_pose(run.robot.x, run.robot.y);
        fixed.on_ref_sys(run.id, false, run.hp, run.stage);
        run.tick();
        ASSERT_TRUE(run.route.goal());
        EXPECT_EQ(run.route.goal()->x, fixed.goal()->x);
        EXPECT_EQ(run.route.goal()->y, fixed.goal()->y);
      }
    };
  drive(150);
  run.hp = 100.0;
  drive(150);
  EXPECT_LT(distance(run.robot, kHome), 0.05);
  EXPECT_TRUE(run.requests.empty());
}

TEST(PlannedRoute, NoGoalOffTheRouteWithoutNav2)
{
  Drive run({-2.4, -3.0});  // behind the Side High Ground
  run.nav2_alive = false;
  for (int i = 0; i < 50; ++i) {
    run.tick();
    EXPECT_FALSE(run.route.goal());
  }
  EXPECT_TRUE(run.route.stuck());
}

// Each of these makes the request that is out stale; its reply must then change nothing.
void expect_late_reply_ignored(const std::function<void(Drive &)> & change)
{
  Drive run(kHome);
  run.nav2_alive = false;
  run.moving = false;
  run.tick();
  ASSERT_EQ(run.requests.size(), 1u);
  const auto old = run.requests[0];
  change(run);
  run.tick();
  const auto before = run.route.goal();
  EXPECT_FALSE(run.route.on_plan(old.id, plan(run.grid, old.start, old.goal)));
  EXPECT_TRUE(run.route.legs().empty());
  run.route.on_plan_failed(old.id, "late");
  run.now -= kTick;
  run.tick();
  const auto after = run.route.goal();
  EXPECT_EQ(before.has_value(), after.has_value());
  EXPECT_NE(run.route.problem(), "late");
}

TEST(PlannedRoute, LateReplyForAnOldGoalIsIgnored)
{
  expect_late_reply_ignored([](Drive & run) {run.hp = 100.0;});
}

TEST(PlannedRoute, LateReplyForAnOldMapOrTeamIsIgnored)
{
  expect_late_reply_ignored([](Drive & run) {run.route.set_map(make_grid(field_shapes(), true));});
}

TEST(PlannedRoute, LateReplyForAnOldGameIsIgnored)
{
  // The robot goes home as the next game is set up, so both games ask for the same goal.
  expect_late_reply_ignored([](Drive & run) {run.stage = kPreGame;});
  expect_late_reply_ignored(
    [](Drive & run) {
      run.stage = kPreGame;
      run.feed();
      run.stage = kInGame;
    });
}

TEST(PlannedRoute, LateReplyAfterTheTimeoutIsIgnored)
{
  expect_late_reply_ignored([](Drive & run) {run.now += 1.0;});
}

TEST(PlannedRoute, ReplyIsAppliedOnce)
{
  Drive run(kHome);
  run.nav2_alive = false;
  run.moving = false;
  run.tick();
  const auto request = run.requests.at(0);
  const auto path = plan(run.grid, request.start, request.goal);
  EXPECT_TRUE(run.route.on_plan(request.id, path));
  EXPECT_FALSE(run.route.on_plan(request.id, path));
}

TEST(PlannedRoute, PoseJumpReplansOrStopsButNeverCrossesAWall)
{
  Drive run(kHome);
  EXPECT_FALSE(run.drive_to(kPipes, 1.0));
  run.robot = {-2.4, -3.0};  // the other side of the Side High Ground
  EXPECT_TRUE(run.drive_to(kPipes));
  EXPECT_EQ(run.requests.size(), 2u);

  run.hp = 100.0;
  run.tick();
  run.robot = {-3.5, -2.0};  // inside it: no goal is safe
  run.moving = false;
  for (int i = 0; i < 30; ++i) {
    run.tick();
    EXPECT_FALSE(run.route.goal());
  }
  EXPECT_EQ(run.route.problem(), "the robot's pose is inside an obstacle");
  run.robot = {-2.4, -0.6};
  run.moving = true;
  EXPECT_TRUE(run.drive_to(kHome));
}

TEST(PlannedRoute, LeavesAWallItsPoseOverlaps)
{
  Drive run({-5.74, -2.5});
  EXPECT_LT(run.checker.margin(run.robot), 0.0);
  EXPECT_TRUE(run.drive_to(kPipes));
}

TEST(PlannedRoute, BlockedDestinationMovesOrFallsBackToNothing)
{
  auto near = match_route();
  near.y.back() = -2.55;  // too close to the bucket to spin
  auto inside = match_route();
  inside.x.back() = -3.5;  // inside the Side High Ground
  inside.y.back() = -2.0;
  const auto grid = make_grid(field_shapes());
  for (const auto & route : {near, inside}) {
    PlannedRoute planned(route, leg_params(), planned_params());
    planned.set_map(grid);
    planned.on_ref_sys(7, false, 400.0, kInGame);
    planned.on_pose(-2.4, -0.55);
    const auto request = planned.poll(1.0);
    ASSERT_EQ(request.has_value(), route.y.back() == -2.55);
    if (!request) {
      EXPECT_EQ(planned.problem(), "the destination is blocked");
      planned.poll(3.0);
      EXPECT_FALSE(planned.goal());
    } else {
      EXPECT_TRUE(planned.on_plan(request->id, plan(grid, request->start, request->goal)));
    }
  }
}

TEST(PlannedRoute, UnassignedAndUnknownInputsSendNothing)
{
  PlannedRoute route(match_route(), leg_params(), planned_params());
  EXPECT_FALSE(route.poll(0.0));
  EXPECT_FALSE(route.is_blue());
  route.on_pose(kHome.x, kHome.y);
  route.on_ref_sys(0, true, 0.0, 0);
  EXPECT_FALSE(route.poll(0.1));
  EXPECT_FALSE(route.is_blue());
  EXPECT_FALSE(route.goal());
}

}  // namespace
}  // namespace thornbots_nav
