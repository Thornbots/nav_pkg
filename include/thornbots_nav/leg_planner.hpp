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

// Turns a Nav2 path into straight NAV_GOAL legs the square chassis clears; see README.md.
// ROS-free.

#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

namespace thornbots_nav
{

struct Point
{
  double x{0.0};
  double y{0.0};
};

double distance(const Point & a, const Point & b);

// A robot on the field, whichever way it faces.
struct Disc
{
  Point centre;
  double radius{0.0};
};

// Half the side of the largest axis-aligned square about `p` clear of the disc; negative
// from inside it.
double square_distance(const Point & p, const Disc & disc);

// Occupancy with precomputed distances to blocked cells. Off the grid is blocked.
class FieldGrid
{
public:
  // `blocked` is row-major from (origin.x, origin.y), the lowest corner. Throws on a bad size.
  FieldGrid(
    double resolution, Point origin, std::size_t width, std::size_t height,
    const std::vector<std::uint8_t> & blocked);

  // Lower bounds on the distance to blocked space, at most kReach. `square` measures the
  // larger axis offset (an axis-aligned square), `round` the straight distance.
  double square(const Point & p) const;
  double round(const Point & p) const;
  double resolution() const {return resolution_;}

  // Blocked as well, until the next call.
  void set_discs(std::vector<Disc> discs) {discs_ = std::move(discs);}

  static constexpr double kReach = 1.0;  // m

private:
  std::optional<std::size_t> cell(const Point & p, double & dx, double & dy) const;

  double resolution_;
  Point origin_;
  std::size_t width_, height_;
  std::vector<float> square_, round_;
  std::vector<Disc> discs_;
};

// Metres. Defaults live in config/nav2.yaml.
struct LegParams
{
  double half_width{0.0};      // chassis square while travelling, heading tolerance included
  double spin_radius{0.0};     // swept while spinning at a goal
  double leg_margin{0.0};      // least clearance beside a leg
  double spin_margin{0.0};     // least clearance around a goal
  double comfort_margin{0.0};  // legs closer than this to an obstacle cost more
  double corner_slack{0.0};    // the next leg must be clear from anywhere this near a corner
  double corner_cost{0.0};     // one corner costs as much as this much driving
  double handoff_radius{0.0};  // firmware WAYPOINT_HANDOFF_RADIUS
  double goal_search{0.0};     // how far a blocked start or goal may be moved
  double start_overlap{0.0};   // how far the estimated pose may overlap an obstacle
};

// Throws std::invalid_argument unless all are finite and in range.
void validate(const LegParams & params);

class LegPlanner
{
public:
  LegPlanner(LegParams params, FieldGrid grid);

  // Clearance beside the travelling square at a point; negative means contact.
  double margin(const Point & p) const {return grid_.square(p) - p_.half_width;}
  bool can_spin(const Point & p) const;

  // The straight leg keeps `min_margin`. From a start already closer than that it may
  // leave, but never move closer still. False from a pose that overlaps too far.
  bool leg_clear(const Point & from, const Point & to, double min_margin) const;

  // leg_clear for everything the firmware may drive after its goal changes from `previous`
  // to `to`: straight there, or by way of the new leg's centreline if `previous` is near.
  bool can_switch(
    const Point & robot, const std::optional<Point> & previous, const Point & to,
    double min_margin) const;

  // The point itself if usable, else the nearest usable one within goal_search.
  std::optional<Point> usable_goal(const Point & p) const;
  // Where to plan from; reachable from `robot` without moving closer to an obstacle.
  std::optional<Point> usable_start(const Point & robot) const;

  // Corner goals ending at `goal`, or empty if the path gives no safe legs.
  std::vector<Point> legs(
    const Point & robot, const std::optional<Point> & previous,
    const std::vector<Point> & path, const Point & goal) const;

  const LegParams & params() const {return p_;}
  void set_discs(std::vector<Disc> discs) {grid_.set_discs(std::move(discs));}

private:
  std::vector<Point> gap_corners(
    const std::vector<Point> & path, std::size_t first, std::size_t last, double side) const;
  // The cheapest safe chain from the first node to the last, without the first.
  std::vector<Point> shortest(
    const std::vector<Point> & nodes, const std::optional<Point> & previous) const;
  template<typename Usable>
  std::optional<Point> nearest(const Point & p, Usable usable) const;
  // Least margin of the leg from anywhere within corner_slack of `from`, up to
  // comfort_margin; negative if the leg itself is closer than leg_margin.
  double slack_margin(const Point & from, const Point & to) const;
  // Up to `cap`; stops looking once below `enough`.
  double least_margin(
    const Point & from, const Point & to, double enough, double cap) const;
  double cost(const Point & from, const Point & to, double margin) const;

  LegParams p_;
  FieldGrid grid_;
};

}  // namespace thornbots_nav
