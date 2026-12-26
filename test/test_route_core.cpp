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
constexpr int kId = 7;  // any nonzero robot_id
constexpr double kFull = 400.0;
constexpr double kBand = 280.0;  // between retreat (221) and advance (396)
constexpr double kLow = 200.0;
constexpr double kDoorwayY = -0.55;

// Same values as config/route.yaml.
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

// Delivers a pose and a REF_SYS, as the node's two callbacks would. The pose
// goes first so the new HP is judged against the new position, not a stale one.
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

// Drives a red robot in game along the route up to waypoint `index`.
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
  core.on_pose(5.25, kDoorwayY);  // still in game, so arrival advances
  EXPECT_EQ(index_of(core), 2u);
}

TEST(RouteCore, FirstAssignedTeamIsHeld)
{
  RouteCore core(route_params());
  feed(core, 5.25, -3.0, kFull, kInGame, true);
  drive_out_to(core, 0);  // feeds assigned red packets
  EXPECT_DOUBLE_EQ(core.goal()->x, 5.25);
}

TEST(RouteCore, StartsAtHomeOutbound)
{
  RouteCore core(route_params());
  feed(core, 0.0, 0.0, kFull, kPreGame);  // far from H
  const auto goal = core.goal().value();
  EXPECT_EQ(goal.index, 0u);
  EXPECT_DOUBLE_EQ(goal.x, -5.25);
  EXPECT_DOUBLE_EQ(goal.y, -3.0);
  EXPECT_EQ(core.direction(), 1);
}

TEST(RouteCore, RedOutboundUsesPerWaypointTolerances)
{
  RouteCore core(route_params());
  feed(core, -4.80, -3.0);  // 0.45 m from H, inside 0.5
  EXPECT_EQ(index_of(core), 1u);

  feed(core, -5.25, kDoorwayY - 0.06);  // doorway alignment needs 0.05
  EXPECT_EQ(index_of(core), 1u);
  feed(core, -5.25, kDoorwayY - 0.04);
  EXPECT_EQ(index_of(core), 2u);

  feed(core, -2.40 + 0.21, kDoorwayY);  // doorway needs 0.2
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
  EXPECT_EQ(index_of(core), 1u);  // not 2, although H and 1 are 2.4 m apart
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

  // Red coordinates do not count as arrival, or as the route, for blue.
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
  feed(core, 0.0, -2.4, kLow, kEndGame);  // retreat: 3 -> 2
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
  feed(core, -5.25, kDoorwayY, kLow, kInGame);  // retreat, arrive at 1 -> 0
  feed(core, -5.25, -3.0, kLow, kInGame);
  EXPECT_EQ(index_of(core), 0u);
  feed(core, -5.25, -3.0, kFull, kEndGame);  // healed, but not in game
  EXPECT_EQ(index_of(core), 0u);
  EXPECT_EQ(core.direction(), -1);
  feed(core, -5.25, -3.0, kFull, kInGame);
  EXPECT_EQ(core.direction(), 1);
  EXPECT_EQ(index_of(core), 1u);
}

TEST(RouteCore, SecondGameStartsFromHomeThroughTheDoorway)
{
  RouteCore core(route_params());
  drive_out_to(core, 3);  // game 1 ends holding at the pipes point, full HP
  feed(core, 0.0, -2.4, kFull, kEndGame);
  feed(core, -5.25, -3.0, kFull, 0);
  EXPECT_EQ(index_of(core), 3u);  // neither stage says a new game is coming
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
  feed(core, 0.0, -2.4, kLow);  // game 1 ends while returning, still far from home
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
  core.on_ref_sys(0, false, 0.0, kPreGame);  // unassigned
  feed(core, -4.0, kDoorwayY, kFull, 0);  // assigned, but no game status yet
  EXPECT_EQ(index_of(core), 2u);
  feed(core, -4.0, kDoorwayY);
  EXPECT_EQ(index_of(core), 2u);
  EXPECT_EQ(core.direction(), 1);
}

TEST(RouteCore, HysteresisBandKeepsDirection)
{
  RouteCore core(route_params());
  feed(core, -5.25, -3.0, kBand);  // outbound stays outbound
  EXPECT_EQ(core.direction(), 1);

  feed(core, -5.25, -3.0, kLow);
  EXPECT_EQ(core.direction(), -1);
  feed(core, -5.25, -3.0, kBand);  // returning stays returning
  EXPECT_EQ(core.direction(), -1);
  feed(core, -5.25, -3.0, 390.0);  // still <= 0.99 * 400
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

  feed(core, -5.25, -3.0, kLow);  // stays home
  EXPECT_EQ(index_of(core), 0u);
}

TEST(RouteCore, RetreatMidLegGoesBackToTheWaypointJustLeft)
{
  RouteCore core(route_params());
  drive_out_to(core, 1);  // now heading for 2
  ASSERT_EQ(index_of(core), 2u);
  feed(core, -4.0, kDoorwayY, kLow);  // mid-leg, hurt
  EXPECT_EQ(index_of(core), 1u);  // not 0: no cutting the corner
  EXPECT_EQ(core.direction(), -1);

  feed(core, -4.0, kDoorwayY, kFull);  // healed mid-leg: resume toward 2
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

// A replacement for a node that died mid-game: its first pose can be anywhere.
struct Join {double x, y, hp; std::size_t target; int direction;};

TEST(RouteCore, RestartedMidGameJoinsTheRouteWhereItIs)
{
  const Join cases[] = {
    {-5.25, -3.0, kFull, 1, 1},          // home
    {-5.25, -1.8, kFull, 1, 1},          // leg 0-1
    {-4.0, kDoorwayY, kFull, 2, 1},      // before the doorway: not back to 0
    {-4.0, kDoorwayY, kLow, 1, -1},
    {-4.0, kDoorwayY, kBand, 2, 1},
    {-3.8, kDoorwayY + 0.06, kFull, 1, 1},  // too wide for the doorway: line up at 1 again
    {-2.4, kDoorwayY + 0.1, kFull, 3, 1},  // arrived at 2
    {-2.4, kDoorwayY + 0.1, kLow, 1, -1},
    {-1.2, -1.475, kFull, 3, 1},         // leg 2-3
    {-1.2, -1.475, kLow, 2, -1},
    {0.0, -2.4, kFull, 3, 1},            // holding at the pipes point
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
  feed(core, -2.4, -3.0);  // walls between here and every waypoint
  EXPECT_FALSE(core.goal());
  EXPECT_TRUE(core.off_route());
  feed(core, -3.8, kDoorwayY + 0.15);  // beside the doorway leg
  EXPECT_FALSE(core.goal());
  feed(core, -2.4, kDoorwayY);  // the MCB reached the goal it held
  EXPECT_FALSE(core.off_route());
  EXPECT_EQ(index_of(core), 3u);
  feed(core, -2.4, -3.0);  // once joined, being pushed off changes nothing
  EXPECT_EQ(index_of(core), 3u);
}

// From every pose that joins, the straight line to the target stays within the poses the
// route produces between those waypoints, for both teams.
TEST(RouteCore, JoiningNeverLeavesTheRoute)
{
  const auto p = route_params();
  // Distance to leg a-b allowed at fraction s of the way from the disc at a to the point b.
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
  feed(core, 0.0, -2.4, kFull, kEndGame);  // joins at the pipes point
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
  p.retreat_hp_ratio = 0.99;  // not below advance
  EXPECT_THROW(validate(p), std::invalid_argument);
  p = route_params();
  p.retreat_hp_ratio = 0.995;
  EXPECT_THROW(validate(p), std::invalid_argument);
  p = route_params();
  p.advance_hp_ratio = 1.01;
  EXPECT_THROW(validate(p), std::invalid_argument);
  p = route_params();
  p.advance_hp_ratio = 1.0;  // allowed: <= 1
  EXPECT_NO_THROW(validate(p));
}

TEST(RouteParamsValidation, ConstructorThrowsOnBadInput)
{
  auto p = route_params();
  p.tolerance_m[0] = 0.0;
  EXPECT_THROW(RouteCore{p}, std::invalid_argument);
}

}  // namespace
}  // namespace thornbots_nav
