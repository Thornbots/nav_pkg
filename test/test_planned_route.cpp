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
#include <functional>
#include <limits>
#include <map>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

#include "field.hpp"

namespace thornbots_nav
{
namespace
{

using Source = PlannedRoute::Source;
constexpr int kInGame = 4, kPreGame = 2;
constexpr double kTick = 0.1;
constexpr double kSpinStart = 0.025;  // m, firmware SPIN_START_RADIUS

const FieldGrid & grid_with(const Doorway & door)
{
  static std::map<std::pair<double, double>, FieldGrid> grids;
  const std::pair<double, double> key{door.wall, door.high_ground};
  const auto found = grids.find(key);
  return found != grids.end() ? found->second :
         grids.emplace(key, make_grid(field_shapes(door))).first->second;
}

struct Drive
{
  explicit Drive(Point start, Doorway door = {}, bool with_map = true)
  : grid(grid_with(door)), checker(leg_params(), grid),
    route(match_route(), leg_params(), planned_params()), robot(start)
  {
    if (with_map) {
      route.set_map(grid);
    }
  }

  void feed()
  {
    if (pose_alive) {
      route.on_pose(robot.x, robot.y, now);
    }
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
      holds += route.source() == Source::kHold;
      EXPECT_TRUE(route.source() == Source::kHold || checker.leg_clear(robot, *goal, 0.0))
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
      if (distance(robot, *held) <= kSpinStart) {
        least_spin = std::min(least_spin, grid.round(robot) - leg_params().spin_radius);
      }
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
  double hp{400.0}, now{100.0}, least{10.0}, least_spin{10.0};
  bool nav2_alive{true}, moving{true}, pose_alive{true};
  int holds{0};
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
  EXPECT_EQ(run.holds, 0);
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
  run.hp = 100.0;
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

void expect_holds(Drive & run, double seconds)
{
  for (const double end = run.now + seconds; run.now < end; ) {
    run.tick();
  }
  ASSERT_EQ(run.route.source(), Source::kHold);
  const Point hold = *run.route.goal();
  EXPECT_LT(distance(run.robot, hold), 0.5);
  EXPECT_FALSE(run.route.problem().empty());
  const Point centre = run.robot;
  for (int i = 0; i < 600; ++i) {
    if (!run.moving) {
      run.robot = {centre.x + 0.1 * std::sin(0.1 * i), centre.y + 0.1 * std::cos(0.1 * i)};
    }
    run.tick();
    ASSERT_EQ(run.route.source(), Source::kHold);
    ASSERT_EQ(run.route.goal()->x, hold.x);
    ASSERT_EQ(run.route.goal()->y, hold.y);
  }
  run.robot = run.moving ? run.robot : centre;
}

TEST(PlannedRoute, HoldsOffTheRouteWithoutNav2AndRecovers)
{
  Drive run({-2.4, -3.0});
  run.nav2_alive = false;
  expect_holds(run, 1.2);
  run.nav2_alive = true;
  EXPECT_TRUE(run.drive_to(kPipes));
  EXPECT_GE(run.least, 0.0);
}

TEST(PlannedRoute, APoseJumpWithoutNav2StopsTheRobotAndItRecovers)
{
  Drive run(kHome);
  EXPECT_FALSE(run.drive_to(kPipes, 1.5));
  run.nav2_alive = false;
  run.robot = {-2.4, -3.0};
  expect_holds(run, 0.5);
  EXPECT_LT(distance(run.robot, {-2.4, -3.0}), 0.4);
  run.nav2_alive = true;
  EXPECT_TRUE(run.drive_to(kPipes));
  EXPECT_EQ(run.route.source(), Source::kPlan);
}

TEST(PlannedRoute, ARetreatWithoutNav2LeavesTheLastGoalSoon)
{
  double farthest = 0.0;
  int held = 0;
  for (const double driven : {0.3, 0.6, 1.0, 1.5, 2.0}) {
    Drive run({-3.0, 3.0});
    EXPECT_FALSE(run.drive_to(kPipes, driven));
    ASSERT_EQ(run.route.source(), Source::kPlan);
    run.nav2_alive = false;
    run.hp = 100.0;
    const Point start = run.robot;
    const double ordered = run.now;
    double decided = ordered;
    Point at = start;
    do {
      decided = run.now;
      at = run.robot;
      run.tick();
    } while (run.route.source() != Source::kHold && run.route.source() != Source::kFixed &&
      run.now < ordered + 5.0);
    held += run.route.source() == Source::kHold;
    EXPECT_LE(decided - ordered, planned_params().fallback_delay + 2 * kTick + 1e-6);
    farthest = std::max(farthest, distance(start, at));
    EXPECT_GE(run.least, 0.0);
  }
  EXPECT_GT(held, 0);
  EXPECT_LT(farthest, 2.1);
}

TEST(PlannedRoute, RecoversFromAHoldOnTheFixedRoute)
{
  Drive run(kHome);
  EXPECT_FALSE(run.drive_to(kPipes, 1.5));
  run.nav2_alive = false;
  run.robot = {-2.4, -3.0};
  expect_holds(run, 0.5);
  run.robot = {-2.4, -0.55};
  EXPECT_TRUE(run.drive_to(kPipes));
  EXPECT_EQ(run.route.source(), Source::kFixed);
}

void expect_stops_with_room(Drive & run, double seconds = 8.0)
{
  for (const double end = run.now + seconds; run.now < end; ) {
    run.tick();
  }
  ASSERT_TRUE(run.held);
  EXPECT_LE(distance(run.robot, *run.held), kSpinStart);
  EXPECT_GE(run.least, 0.0) << "touched while driving";
  EXPECT_GE(run.least_spin, 0.0) << "touched while spinning at " << run.robot.x << ", "
                                 << run.robot.y;
}

TEST(PlannedRoute, APlannerFailureInTheDoorwayStopsWithRoomToSpin)
{
  int held = 0;
  for (const double y : {-0.44, -0.47, -0.61, -0.64}) {
    for (const double x : {-4.3, -3.9, -3.5, -3.1}) {
      SCOPED_TRACE(testing::Message() << x << ", " << y);
      Drive run({x, y});
      run.nav2_alive = false;
      expect_stops_with_room(run);
      held += run.holds > 0;
    }
  }
  EXPECT_GE(held, 4);
}

TEST(PlannedRoute, APlannerFailureBesideAWallStopsWithRoomToSpin)
{
  for (const Point beside : {Point{-5.65, 1.5}, {-4.8, 0.43}, {-2.65, -2.0}, {2.0, 1.65}}) {
    SCOPED_TRACE(testing::Message() << beside.x << ", " << beside.y);
    Drive run(beside);
    run.nav2_alive = false;
    expect_stops_with_room(run);
  }
}

TEST(PlannedRoute, ARetreatWithoutNav2TouchesNothing)
{
  for (const Point start : {kHome, Point{-3.0, 3.0}, {-5.65, 1.5}}) {
    for (double driven = 0.3; driven < 5.0; driven += 0.2) {
      SCOPED_TRACE(testing::Message() << start.x << ", " << start.y << " after " << driven);
      Drive run(start);
      run.drive_to(kPipes, driven);
      run.nav2_alive = false;
      run.hp = 100.0;
      for (int i = 0; i < 100; ++i) {
        run.tick();
      }
      EXPECT_GE(run.least, 0.0);
      EXPECT_GE(run.least_spin, 0.0);
    }
  }
}

TEST(PlannedRoute, APoseLostInTheDoorwayStopsWithRoomToSpin)
{
  for (const double door : {0.0, 0.0475}) {
    int lost = 0;
    for (double driven = 2.0; driven < 4.5; driven += 0.1) {
      Drive run(kHome, {door, door});
      EXPECT_FALSE(run.drive_to(kPipes, driven));
      if (run.robot.x < -4.4 || run.robot.x > -2.9) {
        continue;
      }
      ++lost;
      SCOPED_TRACE(testing::Message() << run.robot.x << ", " << run.robot.y);
      run.pose_alive = false;
      expect_stops_with_room(run);
    }
    EXPECT_GT(lost, 3);
  }
}

TEST(PlannedRoute, EveryHoldOnTheFieldHasRoomToSpin)
{
  const auto grid = make_grid(field_shapes());
  const LegPlanner checker(leg_params(), grid);
  int holds = 0, silent = 0;
  for (double x = -5.9; x < 5.9; x += 0.11) {
    for (double y = -3.9; y < 3.9; y += 0.13) {
      const Point robot{x, y};
      if (checker.margin(robot) < 0.0) {
        continue;
      }
      PlannedRoute route(match_route(), leg_params(), planned_params());
      route.set_map(grid);
      route.on_ref_sys(7, false, 400.0, kInGame);
      for (double now = 100.0; now < 101.5; now += kTick) {
        route.on_pose(x, y, now);
        if (const auto request = route.poll(now)) {
          route.on_plan_failed(request->id, "no planner");
        }
      }
      if (route.source() != Source::kHold) {
        silent += route.source() == Source::kNone;
        continue;
      }
      ++holds;
      const Point hold = *route.goal();
      EXPECT_TRUE(checker.can_spin(hold)) << x << ", " << y;
      EXPECT_TRUE(checker.leg_clear(robot, hold, 0.0)) << x << ", " << y;
    }
  }
  EXPECT_GT(holds, 1000);
  EXPECT_LT(silent, holds / 100) << "no reachable room";
}

TEST(PlannedRoute, HoldsAtTheFirstGoalOnlyWithRoom)
{
  Drive run({-5.85, -2.5});
  run.nav2_alive = false;
  for (int i = 0; i < 50; ++i) {
    run.tick();
    ASSERT_FALSE(run.route.goal()) << "a hold inside a wall would start an idle robot spinning";
  }
  EXPECT_TRUE(run.route.stuck());
}

TEST(PlannedRoute, AHoldPrefersAClearerLegToARoomierPoint)
{
  const LegPlanner planner(leg_params(), make_grid(field_shapes()));
  for (const Point robot : {Point{-5.53, 3.54}, Point{-5.36, 3.57}, Point{-5.12, 3.54}}) {
    const auto hold = planner.hold_point(robot, std::nullopt, 0.0);
    ASSERT_TRUE(hold);
    EXPECT_TRUE(planner.can_spin(*hold));
    EXPECT_TRUE(planner.leg_clear(robot, *hold, leg_params().leg_margin)) << robot.x;
  }
}

TEST(PlannedRoute, WithoutAMapOffTheRouteItSaysWhyItSendsNothing)
{
  Drive run({-3.0, 3.0}, {}, false);
  for (int i = 0; i < 30; ++i) {
    run.tick();
    ASSERT_FALSE(run.route.goal());
    EXPECT_TRUE(run.route.stuck());
    EXPECT_EQ(run.route.problem(), "no planning map, and the robot is not on the fixed route");
  }
}

TEST(PlannedRoute, AHoldBehindAWallIsChosenAgain)
{
  Drive run({-2.6, 1.7});
  run.nav2_alive = false;
  run.moving = false;
  for (int i = 0; i < 15; ++i) {
    run.tick();
  }
  ASSERT_EQ(run.route.source(), Source::kHold);
  const Point before = *run.route.goal();
  run.robot = {-2.3, 1.6};
  ASSERT_LT(distance(run.robot, before), 0.5) << "near enough to keep the hold";
  ASSERT_FALSE(run.checker.leg_clear(run.robot, before, 0.0));
  run.tick();
  ASSERT_EQ(run.route.source(), Source::kHold);
  EXPECT_TRUE(run.checker.leg_clear(run.robot, *run.route.goal(), 0.0));
}

TEST(PlannedRoute, WithoutAMapALostPoseKeepsTheFixedGoal)
{
  Drive run(kHome, {}, false);
  EXPECT_FALSE(run.drive_to(kPipes, 1.0));
  const Point goal = *run.route.goal();
  run.pose_alive = false;
  for (int i = 0; i < 20; ++i) {
    run.tick();
    ASSERT_TRUE(run.route.goal());
    EXPECT_EQ(distance(*run.route.goal(), goal), 0.0);
  }
}

TEST(PlannedRoute, AHoldFollowsAPoseJumpButNotDrift)
{
  Drive run({-2.4, -3.0});
  run.nav2_alive = false;
  expect_holds(run, 1.2);
  run.robot = {-2.4, 1.0};
  run.tick();
  EXPECT_EQ(run.route.source(), Source::kHold);
  EXPECT_EQ(run.route.goal()->y, 1.0);
}

TEST(PlannedRoute, HoldsWhenThePoseStopsAndRecovers)
{
  Drive run(kHome);
  EXPECT_FALSE(run.drive_to(kPipes, 1.5));
  EXPECT_EQ(run.holds, 0);
  run.pose_alive = false;
  const Point last = run.robot;
  for (int i = 0; i < 7; ++i) {
    run.tick();
  }
  ASSERT_EQ(run.route.source(), Source::kHold);
  EXPECT_LT(distance(*run.route.goal(), last), 0.2);
  EXPECT_EQ(run.route.problem(), "the robot's pose stopped arriving");
  run.pose_alive = true;
  EXPECT_TRUE(run.drive_to(kPipes));
  EXPECT_EQ(run.route.source(), Source::kPlan);
}

TEST(PlannedRoute, ReplanningOnTheMoveDoesNotHoldUnlessTheReplyIsLost)
{
  for (const bool lost : {false, true}) {
    Drive run(kHome);
    EXPECT_FALSE(run.drive_to(kPipes, 1.0));
    run.robot = {-2.4, -3.0};
    run.nav2_alive = !lost;
    run.tick();
    run.nav2_alive = true;
    EXPECT_TRUE(run.drive_to(kPipes));
    EXPECT_EQ(run.holds > 0, lost);
    EXPECT_LE(run.holds, 12);
  }
}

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
  run.robot = {-2.4, -3.0};
  EXPECT_TRUE(run.drive_to(kPipes));
  EXPECT_EQ(run.requests.size(), 2u);

  run.hp = 100.0;
  run.tick();
  run.robot = {-3.5, -2.0};
  run.moving = false;
  expect_holds(run, 0.5);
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
  near.y.back() = -2.55;
  auto inside = match_route();
  inside.x.back() = -3.5;
  inside.y.back() = -2.0;
  const auto grid = make_grid(field_shapes());
  for (const auto & route : {near, inside}) {
    PlannedRoute planned(route, leg_params(), planned_params());
    planned.set_map(grid);
    planned.on_ref_sys(7, false, 400.0, kInGame);
    planned.on_pose(-2.4, -0.55, 1.0);
    const auto request = planned.poll(1.0);
    ASSERT_EQ(request.has_value(), route.y.back() == -2.55);
    if (!request) {
      EXPECT_EQ(planned.problem(), "the destination is blocked");
      EXPECT_FALSE(planned.goal());
      planned.on_pose(-2.4, -0.55, 3.0);
      planned.poll(3.0);
      EXPECT_EQ(planned.source(), Source::kHold);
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
  route.on_pose(kHome.x, kHome.y, 0.0);
  route.on_ref_sys(0, true, 0.0, 0);
  EXPECT_FALSE(route.poll(0.1));
  EXPECT_FALSE(route.is_blue());
  EXPECT_FALSE(route.goal());
}

}
}
