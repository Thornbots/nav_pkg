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

#include <cmath>
#include <limits>
#include <stdexcept>

#include "thornbots_nav/route_core.hpp"

namespace thornbots_nav
{
namespace
{

constexpr int kInGame = 4;
constexpr int kPreGame = 2;
constexpr int kEndGame = 5;
constexpr int kId = 7;
constexpr double kFull = 400.0;
constexpr double kBand = 280.0;  // between retreat (221) and advance (396)
constexpr double kLow = 200.0;
constexpr double kDoorwayY = -0.55;

// Keep equal to config/route.yaml.
RouteParams route_params()
{
  RouteParams p;
  p.x = {-5.25, -5.25, -2.40, 0.00};
  p.y = {-3.00, kDoorwayY, kDoorwayY, -2.40};
  p.tolerance_m = {0.5, 0.05, 0.2, 0.5};
  p.max_hp = 400.0;
  p.retreat_hp_ratio = 0.5525;
  p.advance_hp_ratio = 0.99;
  p.in_game_stage = kInGame;
  return p;
}

void feed(
  RouteCore & core, double x, double y, double hp = kFull, int stage = kInGame,
  bool blue = false)
{
  core.on_pose(x, y);
  core.on_ref_sys(kId, blue, hp, stage);
}

std::size_t index_of(const RouteCore & core)
{
  return core.goal().value().index;
}

void drive_out_to(RouteCore & core, std::size_t index)
{
  const auto p = route_params();
  for (std::size_t i = 0; i <= index; ++i) {
    feed(core, p.x[i], p.y[i]);
  }
}

TEST(RouteCore, NoGoalUntilBothInputsArrive)
{
  RouteCore core(route_params());
  EXPECT_FALSE(core.goal());
  core.on_ref_sys(kId, false, kFull, kInGame);
  EXPECT_FALSE(core.goal());

  RouteCore other(route_params());
  other.on_pose(-5.25, -3.0);
  EXPECT_FALSE(other.goal());
  other.on_ref_sys(kId, false, kFull, kInGame);
  EXPECT_TRUE(other.goal());
}

TEST(RouteCore, UnassignedPacketDoesNotStartTheRoute)
{
  RouteCore core(route_params());
  core.on_pose(5.25, -3.0);
  core.on_ref_sys(0, false, 0.0, 0);
  EXPECT_FALSE(core.goal());
  core.on_ref_sys(kId, true, kFull, kInGame);
  EXPECT_DOUBLE_EQ(core.goal()->x, 5.25);
}

TEST(RouteCore, UnassignedPacketKeepsTeamHpAndStage)
{
  RouteCore core(route_params());
  feed(core, 5.25, -3.0, kFull, kInGame, true);
  core.on_ref_sys(0, false, 0.0, 0);
  EXPECT_DOUBLE_EQ(core.goal()->x, 5.25);
  EXPECT_EQ(core.direction(), 1);
  core.on_pose(5.25, kDoorwayY);
  EXPECT_EQ(index_of(core), 2u);
}

TEST(RouteCore, FirstAssignedTeamIsHeld)
{
  RouteCore core(route_params());
  feed(core, 5.25, -3.0, kFull, kInGame, true);
  drive_out_to(core, 0);
  EXPECT_DOUBLE_EQ(core.goal()->x, 5.25);
}

TEST(RouteCore, StartsAtHomeOutbound)
{
  RouteCore core(route_params());
  feed(core, 0.0, 0.0, kFull, kPreGame);
  const auto goal = core.goal().value();
  EXPECT_EQ(goal.index, 0u);
  EXPECT_DOUBLE_EQ(goal.x, -5.25);
  EXPECT_DOUBLE_EQ(goal.y, -3.0);
  EXPECT_EQ(core.direction(), 1);
}

TEST(RouteCore, RedOutboundUsesPerWaypointTolerances)
{
  RouteCore core(route_params());
  feed(core, -4.80, -3.0);
  EXPECT_EQ(index_of(core), 1u);

  feed(core, -5.25, kDoorwayY - 0.06);
  EXPECT_EQ(index_of(core), 1u);
  feed(core, -5.25, kDoorwayY - 0.04);
  EXPECT_EQ(index_of(core), 2u);

  feed(core, -2.40 + 0.21, kDoorwayY);
  EXPECT_EQ(index_of(core), 2u);
  feed(core, -2.40 + 0.19, kDoorwayY);
  EXPECT_EQ(index_of(core), 3u);

  const auto goal = core.goal().value();
  EXPECT_DOUBLE_EQ(goal.x, 0.0);
  EXPECT_DOUBLE_EQ(goal.y, -2.4);
}

TEST(RouteCore, AdvancesOneStepPerUpdate)
{
  RouteCore core(route_params());
  feed(core, -5.25, -3.0);
  EXPECT_EQ(index_of(core), 1u);
}

TEST(RouteCore, BlueMirrorsX)
{
  RouteCore core(route_params());
  feed(core, 5.25, -3.0, kFull, kInGame, true);
  EXPECT_EQ(index_of(core), 1u);
  EXPECT_DOUBLE_EQ(core.goal()->x, 5.25);
  EXPECT_DOUBLE_EQ(core.goal()->y, kDoorwayY);
  feed(core, 5.25, kDoorwayY, kFull, kInGame, true);
  feed(core, 2.40, kDoorwayY, kFull, kInGame, true);
  EXPECT_EQ(index_of(core), 3u);
  EXPECT_DOUBLE_EQ(core.goal()->x, 0.0);

  RouteCore red_pose(route_params());
  feed(red_pose, -5.25, -3.0, kFull, kInGame, true);
  EXPECT_TRUE(red_pose.off_route());
  EXPECT_FALSE(red_pose.goal());
}

TEST(RouteCore, HoldsAtPipesPoint)
{
  RouteCore core(route_params());
  drive_out_to(core, 3);
  EXPECT_EQ(index_of(core), 3u);
  feed(core, 0.0, -2.4);
  feed(core, 0.0, -2.4);
  EXPECT_EQ(index_of(core), 3u);
  EXPECT_EQ(core.direction(), 1);
}

TEST(RouteCore, PreGameHoldsOutboundAdvancing)
{
  RouteCore core(route_params());
  feed(core, -5.25, -3.0, kFull, kPreGame);
  EXPECT_EQ(index_of(core), 0u);
  feed(core, -5.25, -3.0, kFull, kInGame);
  EXPECT_EQ(index_of(core), 1u);
}

TEST(RouteCore, ReturningHomeIsAllowedInAnyStage)
{
  RouteCore core(route_params());
  drive_out_to(core, 3);
  feed(core, 0.0, -2.4, kLow, kEndGame);
  EXPECT_EQ(index_of(core), 2u);
  feed(core, -2.4, kDoorwayY, kLow, kEndGame);
  EXPECT_EQ(index_of(core), 1u);
  feed(core, -5.25, kDoorwayY, kLow, kEndGame);
  EXPECT_EQ(index_of(core), 0u);
}

TEST(RouteCore, HeadingOutAgainWaitsForTheGame)
{
  RouteCore core(route_params());
  drive_out_to(core, 1);
  feed(core, -5.25, kDoorwayY, kLow, kInGame);
  feed(core, -5.25, -3.0, kLow, kInGame);
  EXPECT_EQ(index_of(core), 0u);
  feed(core, -5.25, -3.0, kFull, kEndGame);
  EXPECT_EQ(index_of(core), 0u);
  EXPECT_EQ(core.direction(), -1);
  feed(core, -5.25, -3.0, kFull, kInGame);
  EXPECT_EQ(core.direction(), 1);
  EXPECT_EQ(index_of(core), 1u);
}

TEST(RouteCore, SecondGameStartsFromHomeThroughTheDoorway)
{
  RouteCore core(route_params());
  drive_out_to(core, 3);
  feed(core, 0.0, -2.4, kFull, kEndGame);
  feed(core, -5.25, -3.0, kFull, 0);
  EXPECT_EQ(index_of(core), 3u);
  for (const int stage : {1, 2, 3}) {
    feed(core, -5.25, -3.0, kFull, stage);
    EXPECT_EQ(index_of(core), 0u);
    EXPECT_EQ(core.direction(), 1);
  }
  feed(core, -5.25, -3.0);
  EXPECT_EQ(index_of(core), 1u);
  EXPECT_DOUBLE_EQ(core.goal()->x, -5.25);
  EXPECT_DOUBLE_EQ(core.goal()->y, kDoorwayY);
}

TEST(RouteCore, SecondGameResetsAReturningRoute)
{
  RouteCore core(route_params());
  drive_out_to(core, 3);
  feed(core, 0.0, -2.4, kLow);
  ASSERT_EQ(core.direction(), -1);
  feed(core, -5.25, -3.0, kBand, kPreGame);
  EXPECT_EQ(core.direction(), 1);
  EXPECT_EQ(index_of(core), 0u);
}

TEST(RouteCore, SecondGameKeepsTheFirstTeam)
{
  RouteCore core(route_params());
  feed(core, 5.25, -3.0, kFull, kInGame, true);
  feed(core, 5.25, -3.0, kFull, kPreGame, false);
  EXPECT_DOUBLE_EQ(core.goal()->x, 5.25);
}

TEST(RouteCore, RefereeDropoutInGameKeepsTheRoute)
{
  RouteCore core(route_params());
  drive_out_to(core, 1);
  ASSERT_EQ(index_of(core), 2u);
  core.on_ref_sys(0, false, 0.0, kPreGame);
  feed(core, -4.0, kDoorwayY, kFull, 0);
  EXPECT_EQ(index_of(core), 2u);
  feed(core, -4.0, kDoorwayY);
  EXPECT_EQ(index_of(core), 2u);
  EXPECT_EQ(core.direction(), 1);
}

TEST(RouteCore, HysteresisBandKeepsDirection)
{
  RouteCore core(route_params());
  feed(core, -5.25, -3.0, kBand);
  EXPECT_EQ(core.direction(), 1);

  feed(core, -5.25, -3.0, kLow);
  EXPECT_EQ(core.direction(), -1);
  feed(core, -5.25, -3.0, kBand);
  EXPECT_EQ(core.direction(), -1);
  feed(core, -5.25, -3.0, 390.0);
  EXPECT_EQ(core.direction(), -1);
  feed(core, -5.25, -3.0, 397.0);
  EXPECT_EQ(core.direction(), 1);
}

TEST(RouteCore, RetreatFromPipesPointRetracesThePath)
{
  RouteCore core(route_params());
  drive_out_to(core, 3);
  feed(core, 0.0, -2.4, kLow);
  EXPECT_EQ(core.direction(), -1);
  EXPECT_EQ(index_of(core), 2u);
  EXPECT_DOUBLE_EQ(core.goal()->x, -2.40);

  feed(core, -2.40, kDoorwayY, kLow);
  EXPECT_EQ(index_of(core), 1u);
  feed(core, -5.25, kDoorwayY, kLow);
  EXPECT_EQ(index_of(core), 0u);
  EXPECT_DOUBLE_EQ(core.goal()->y, -3.0);

  feed(core, -5.25, -3.0, kLow);
  EXPECT_EQ(index_of(core), 0u);
}

TEST(RouteCore, RetreatMidLegGoesBackToTheWaypointJustLeft)
{
  RouteCore core(route_params());
  drive_out_to(core, 1);
  ASSERT_EQ(index_of(core), 2u);
  feed(core, -4.0, kDoorwayY, kLow);
  EXPECT_EQ(index_of(core), 1u);
  EXPECT_EQ(core.direction(), -1);

  feed(core, -4.0, kDoorwayY, kFull);
  EXPECT_EQ(core.direction(), 1);
  EXPECT_EQ(index_of(core), 2u);
}

TEST(RouteCore, RetreatBeforeLeavingHomeStaysHome)
{
  RouteCore core(route_params());
  feed(core, -5.25, -3.0, kLow);
  EXPECT_EQ(index_of(core), 0u);
  EXPECT_EQ(core.direction(), -1);
}

struct Join {double x, y, hp; std::size_t target; int direction;};

TEST(RouteCore, RestartedMidGameJoinsTheRouteWhereItIs)
{
  const Join cases[] = {
    {-5.25, -3.0, kFull, 1, 1},
    {-5.25, -1.8, kFull, 1, 1},
    {-4.0, kDoorwayY, kFull, 2, 1},
    {-4.0, kDoorwayY, kLow, 1, -1},
    {-4.0, kDoorwayY, kBand, 2, 1},
    {-3.8, kDoorwayY + 0.06, kFull, 1, 1},
    {-2.4, kDoorwayY + 0.1, kFull, 3, 1},
    {-2.4, kDoorwayY + 0.1, kLow, 1, -1},
    {-1.2, -1.475, kFull, 3, 1},
    {-1.2, -1.475, kLow, 2, -1},
    {0.0, -2.4, kFull, 3, 1},
    {0.0, -2.4, kLow, 2, -1},
  };
  for (const bool blue : {false, true}) {
    for (const auto & c : cases) {
      SCOPED_TRACE(testing::Message() << c.x << ' ' << c.y << ' ' << c.hp << ' ' << blue);
      RouteCore core(route_params());
      feed(core, blue ? -c.x : c.x, c.y, c.hp, kInGame, blue);
      ASSERT_TRUE(core.goal());
      EXPECT_EQ(index_of(core), c.target);
      EXPECT_EQ(core.direction(), c.direction);
    }
  }
}

TEST(RouteCore, RestartedOffTheRouteSendsNoGoalUntilOnIt)
{
  RouteCore core(route_params());
  feed(core, -2.4, -3.0);
  EXPECT_FALSE(core.goal());
  EXPECT_TRUE(core.off_route());
  feed(core, -3.8, kDoorwayY + 0.15);
  EXPECT_FALSE(core.goal());
  feed(core, -2.4, kDoorwayY);
  EXPECT_FALSE(core.off_route());
  EXPECT_EQ(index_of(core), 3u);
  feed(core, -2.4, -3.0);
  EXPECT_EQ(index_of(core), 3u);
}

TEST(RouteCore, JoiningNeverLeavesTheRoute)
{
  const auto p = route_params();
  const auto inside = [&p](double x, double y, std::size_t a, std::size_t b) {
      for (int k = 0; k <= 2000; ++k) {
        const double s = k / 2000.0;
        if (std::hypot(x - p.x[a] - s * (p.x[b] - p.x[a]), y - p.y[a] - s * (p.y[b] - p.y[a])) <=
          p.tolerance_m[a] * (1.0 - s) + 2e-3)
        {
          return true;
        }
      }
      return false;
    };
  int joined = 0;
  for (double x = -6.0; x <= 1.0; x += 0.0473) {
    for (double y = -3.8; y <= 0.4; y += 0.0191) {
      for (const double hp : {kFull, kLow}) {
        RouteCore core(route_params());
        feed(core, x, y, hp);
        const auto goal = core.goal();
        if (!goal) {continue;}
        ++joined;
        const std::size_t to = goal->index;
        bool safe = std::hypot(x - p.x[to], y - p.y[to]) <= p.tolerance_m[to];
        if (to > 0) {safe = safe || inside(x, y, to - 1, to);}
        if (to + 1 < p.x.size()) {safe = safe || inside(x, y, to + 1, to);}
        EXPECT_TRUE(safe) << x << ' ' << y << " -> " << to;
      }
    }
  }
  EXPECT_GT(joined, 500);
}

TEST(RouteCore, RestartedAfterTheGameStillStartsTheNextOneAtHome)
{
  RouteCore core(route_params());
  feed(core, 0.0, -2.4, kFull, kEndGame);
  EXPECT_EQ(index_of(core), 3u);
  feed(core, -5.25, -3.0, kFull, 1);
  EXPECT_EQ(index_of(core), 0u);
}

TEST(RouteCore, RestartedOffTheRouteStartsTheNextGameAtHome)
{
  RouteCore core(route_params());
  feed(core, -2.4, -3.0);
  ASSERT_TRUE(core.off_route());
  feed(core, -5.25, -3.0, kFull, kPreGame);
  EXPECT_EQ(index_of(core), 0u);
  EXPECT_EQ(core.direction(), 1);
}

TEST(RouteParamsValidation, AcceptsTheRoute)
{
  EXPECT_NO_THROW(validate(route_params()));
  EXPECT_NO_THROW(RouteCore{route_params()});
}

TEST(RouteParamsValidation, RejectsBadArrays)
{
  auto p = route_params();
  p.y.pop_back();
  EXPECT_THROW(validate(p), std::invalid_argument);

  p = route_params();
  p.tolerance_m.push_back(0.5);
  EXPECT_THROW(validate(p), std::invalid_argument);

  p = route_params();
  p.x = {0.0};
  p.y = {0.0};
  p.tolerance_m = {0.5};
  EXPECT_THROW(validate(p), std::invalid_argument);

  p = route_params();
  p.x.clear();
  p.y.clear();
  p.tolerance_m.clear();
  EXPECT_THROW(validate(p), std::invalid_argument);
}

TEST(RouteParamsValidation, RejectsNonFiniteValues)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  auto p = route_params();
  p.x[1] = nan;
  EXPECT_THROW(validate(p), std::invalid_argument);
  p = route_params();
  p.y[2] = inf;
  EXPECT_THROW(validate(p), std::invalid_argument);
  p = route_params();
  p.tolerance_m[0] = nan;
  EXPECT_THROW(validate(p), std::invalid_argument);
  p = route_params();
  p.max_hp = inf;
  EXPECT_THROW(validate(p), std::invalid_argument);
  p = route_params();
  p.retreat_hp_ratio = nan;
  EXPECT_THROW(validate(p), std::invalid_argument);
  p = route_params();
  p.advance_hp_ratio = nan;
  EXPECT_THROW(validate(p), std::invalid_argument);
}

TEST(RouteParamsValidation, RejectsNonPositiveTolerancesAndHp)
{
  auto p = route_params();
  p.tolerance_m[1] = 0.0;
  EXPECT_THROW(validate(p), std::invalid_argument);
  p = route_params();
  p.tolerance_m[3] = -0.5;
  EXPECT_THROW(validate(p), std::invalid_argument);
  p = route_params();
  p.max_hp = 0.0;
  EXPECT_THROW(validate(p), std::invalid_argument);
}

TEST(RouteParamsValidation, RejectsBadHpRatios)
{
  auto p = route_params();
  p.retreat_hp_ratio = 0.0;
  EXPECT_THROW(validate(p), std::invalid_argument);
  p = route_params();
  p.retreat_hp_ratio = 0.99;
  EXPECT_THROW(validate(p), std::invalid_argument);
  p = route_params();
  p.retreat_hp_ratio = 0.995;
  EXPECT_THROW(validate(p), std::invalid_argument);
  p = route_params();
  p.advance_hp_ratio = 1.01;
  EXPECT_THROW(validate(p), std::invalid_argument);
  p = route_params();
  p.advance_hp_ratio = 1.0;
  EXPECT_NO_THROW(validate(p));
}

TEST(RouteParamsValidation, ConstructorThrowsOnBadInput)
{
  auto p = route_params();
  p.tolerance_m[0] = 0.0;
  EXPECT_THROW(RouteCore{p}, std::invalid_argument);
}

}
}
