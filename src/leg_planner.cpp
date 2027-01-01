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

#include "thornbots_nav/leg_planner.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <queue>
#include <stdexcept>
#include <utility>

namespace thornbots_nav
{

namespace
{
constexpr double kPathStep = 0.10;    // m
constexpr double kGapReach = 0.2;     // m
constexpr double kGapSearch = 2.0;    // m
constexpr double kGapTilt = 0.0175;   // rad
constexpr int kGapTilts = 4;
constexpr double kGapCornerSpacing = 0.10;  // m; smaller plans too slowly, see README
constexpr double kNarrowWeight = 20.0;  // m of driving per m short of comfort_margin
constexpr int kSlackPoints = 8;
constexpr double kHoldReach = 3.0;     // m; every pose on the field has spin room within 2.6
constexpr double kHoldRoomReach = 1.5;  // m, driven at most for hold_spin_margin
constexpr double kCoastStep = 0.10;    // m

Point between(const Point & a, const Point & b, double t)
{
  return {a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)};
}
}

double distance(const Point & a, const Point & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

FieldGrid::FieldGrid(
  double resolution, Point origin, std::size_t width, std::size_t height,
  const std::vector<std::uint8_t> & blocked)
: resolution_(resolution), origin_(origin), width_(width), height_(height)
{
  if (!(resolution > 0.0) || !std::isfinite(resolution) || !std::isfinite(origin.x) ||
    !std::isfinite(origin.y) || width == 0 || height == 0 || blocked.size() != width * height)
  {
    throw std::invalid_argument("invalid planning grid");
  }
  const int w = static_cast<int>(width), h = static_cast<int>(height);
  const int reach = static_cast<int>(std::ceil(kReach / resolution)) + 1;
  const auto edge = [&](int cells) {
      return cells == 0 ? 0.0f : static_cast<float>((cells - 0.5) * resolution_);
    };
  std::vector<float> across(blocked.size());
  for (int row = 0; row < h; ++row) {
    int last = -1;  // the column before the grid is blocked, as is the one after
    for (int col = 0; col < w; ++col) {
      const std::size_t i = static_cast<std::size_t>(row) * width + col;
      last = blocked[i] ? col : last;
      across[i] = edge(std::min(col - last, reach));
    }
    last = w;
    for (int col = w - 1; col >= 0; --col) {
      const std::size_t i = static_cast<std::size_t>(row) * width + col;
      last = blocked[i] ? col : last;
      across[i] = std::min(across[i], edge(std::min(last - col, reach)));
    }
  }
  square_.assign(blocked.size(), static_cast<float>(kReach));
  round_ = square_;
  for (int row = 0; row < h; ++row) {
    for (int other = row - reach; other <= row + reach; ++other) {
      const float up = edge(std::abs(other - row));
      for (int col = 0; col < w; ++col) {
        const std::size_t i = static_cast<std::size_t>(row) * width + col;
        const float side = other < 0 || other >= h ? 0.0f :
          across[static_cast<std::size_t>(other) * width + col];
        square_[i] = std::min(square_[i], std::max(up, side));
        round_[i] = std::min(round_[i], std::hypot(up, side));
      }
    }
  }
}

std::optional<std::size_t> FieldGrid::cell(const Point & p, double & dx, double & dy) const
{
  const double col = (p.x - origin_.x) / resolution_, row = (p.y - origin_.y) / resolution_;
  if (!(col >= 0.0) || !(row >= 0.0) || !(col < static_cast<double>(width_)) ||
    !(row < static_cast<double>(height_)))
  {
    return std::nullopt;
  }
  dx = resolution_ * std::abs(col - std::floor(col) - 0.5);
  dy = resolution_ * std::abs(row - std::floor(row) - 0.5);
  return static_cast<std::size_t>(row) * width_ + static_cast<std::size_t>(col);
}

Point FieldGrid::centre(const Point & p) const
{
  return {origin_.x + resolution_ * (std::floor((p.x - origin_.x) / resolution_) + 0.5),
    origin_.y + resolution_ * (std::floor((p.y - origin_.y) / resolution_) + 0.5)};
}

double FieldGrid::square(const Point & p) const
{
  double dx = 0.0, dy = 0.0;
  const auto i = cell(p, dx, dy);
  return i ? std::max(0.0, square_[*i] - std::max(dx, dy)) : 0.0;
}

double FieldGrid::round(const Point & p) const
{
  double dx = 0.0, dy = 0.0;
  const auto i = cell(p, dx, dy);
  return i ? std::max(0.0, round_[*i] - std::hypot(dx, dy)) : 0.0;
}

void validate(const LegParams & p)
{
  for (const double v : {p.half_width, p.spin_radius, p.handoff_radius, p.corner_slack}) {
    if (!std::isfinite(v) || !(v > 0.0)) {
      throw std::invalid_argument(
              "half_width, spin_radius, handoff_radius and corner_slack must be > 0");
    }
  }
  for (const double v : {p.leg_margin, p.spin_margin, p.hold_spin_margin, p.comfort_margin,
      p.corner_cost, p.goal_search, p.start_overlap})
  {
    if (!std::isfinite(v) || v < 0.0) {
      throw std::invalid_argument("margins, costs and search distances must be >= 0");
    }
  }
  if (p.comfort_margin < p.leg_margin || p.hold_spin_margin < p.spin_margin ||
    p.start_overlap >= p.half_width ||
    std::max(p.half_width + p.comfort_margin, p.spin_radius + p.hold_spin_margin) >=
    FieldGrid::kReach)
  {
    throw std::invalid_argument(
            "need leg_margin <= comfort_margin, spin_margin <= hold_spin_margin, "
            "start_overlap < half_width, and clearances under 1 m");
  }
}

LegPlanner::LegPlanner(LegParams params, FieldGrid grid)
: p_(params), grid_(std::move(grid))
{
  validate(p_);
}

bool LegPlanner::has_room(const Point & p, double spin_margin) const
{
  return grid_.round(p) >= p_.spin_radius + spin_margin && margin(p) >= p_.leg_margin;
}

bool LegPlanner::can_spin(const Point & p) const
{
  return has_room(p, p_.spin_margin);
}

bool LegPlanner::leg_clear(const Point & from, const Point & to, double min_margin) const
{
  double best = margin(from);
  if (!(best >= -p_.start_overlap)) {
    return false;
  }
  const double length = distance(from, to);
  const double fine = grid_.resolution() / 2;
  for (double s = 0.0; s < length; ) {
    // Clearance changes by at most the distance moved, so open floor needs few samples.
    const double here = margin(between(from, to, s / length));
    // While still inside the margin, allow the grid's own rounding and nothing more.
    const double floor = best >= min_margin ? min_margin : best - grid_.resolution();
    if (here < floor) {
      return false;
    }
    best = std::max(best, here);
    s += std::max(fine, here - min_margin);
  }
  return margin(to) >= min_margin;
}

bool LegPlanner::can_switch(
  const Point & robot, const std::optional<Point> & previous, const Point & to,
  double min_margin) const
{
  if (!leg_clear(robot, to, min_margin)) {
    return false;
  }
  const double gap = previous ? distance(robot, *previous) : 0.0;
  if (!previous || gap > p_.handoff_radius || distance(*previous, to) < 1e-6) {
    return true;
  }
  // The firmware stays inside the triangle robot, previous, to.
  const int steps = static_cast<int>(std::ceil(gap / grid_.resolution()));
  for (int i = 1; i <= steps; ++i) {
    if (!leg_clear(between(robot, *previous, static_cast<double>(i) / steps), to, min_margin)) {
      return false;
    }
  }
  return true;
}

template<typename Usable>
std::optional<Point> LegPlanner::nearest(const Point & p, Usable usable) const
{
  if (usable(p)) {
    return p;
  }
  const double step = grid_.resolution();
  const int reach = static_cast<int>(p_.goal_search / step);
  std::optional<Point> best;
  for (int row = -reach; row <= reach; ++row) {
    for (int col = -reach; col <= reach; ++col) {
      const Point q{p.x + col * step, p.y + row * step};
      const double d = distance(p, q);
      if (d <= p_.goal_search && (!best || d < distance(p, *best)) && usable(q)) {
        best = q;
      }
    }
  }
  return best;
}

std::optional<Point> LegPlanner::usable_goal(const Point & p) const
{
  return nearest(p, [this](const Point & q) {return can_spin(q);});
}

std::optional<Point> LegPlanner::usable_start(const Point & robot) const
{
  return nearest(
    robot, [&](const Point & q) {
      return margin(q) >= p_.leg_margin && leg_clear(robot, q, p_.leg_margin);
    });
}

std::optional<Point> LegPlanner::hold_point(
  const Point & robot, const std::optional<Point> & heading, double coast) const
{
  if (margin(robot) < -p_.start_overlap) {
    return std::nullopt;
  }
  std::vector<Point> from{robot};
  if (heading && leg_clear(robot, *heading, 0.0)) {
    const double length = distance(robot, *heading);
    for (double s = kCoastStep; s < std::min(coast, length); s += kCoastStep) {
      from.push_back(between(robot, *heading, s / length));
    }
  }
  const auto reachable = [&](const Point & to, double least) {
      return std::all_of(
        from.begin(), from.end(), [&](const Point & p) {return leg_clear(p, to, least);});
    };
  const Point middle = grid_.centre(robot);
  const double step = grid_.resolution();
  const int cells = static_cast<int>(kHoldReach / step);
  std::vector<std::pair<double, Point>> open;
  if (can_spin(robot)) {
    open.push_back({0.0, robot});
  }
  for (int row = -cells; row <= cells; ++row) {
    for (int col = -cells; col <= cells; ++col) {
      const Point q{middle.x + col * step, middle.y + row * step};
      const double d = distance(robot, q);
      if (d <= kHoldReach && can_spin(q)) {
        open.push_back({d, q});
      }
    }
  }
  std::sort(
    open.begin(), open.end(), [](const auto & a, const auto & b) {return a.first < b.first;});
  for (const double least : {p_.leg_margin, 0.0}) {
    for (const bool roomy : {true, false}) {
      for (const auto & [d, q] : open) {
        if (roomy && d > kHoldRoomReach) {
          break;
        }
        if ((!roomy || has_room(q, p_.hold_spin_margin)) && reachable(q, least)) {
          return q;
        }
      }
    }
  }
  return std::nullopt;
}

double LegPlanner::least_margin(
  const Point & from, const Point & to, double enough, double cap) const
{
  double least = std::min({cap, margin(from), margin(to)});
  const double length = distance(from, to);
  for (double s = 0.0; s < length && least >= enough; ) {
    const double here = margin(between(from, to, s / length));
    least = std::min(least, here);
    s += std::max(grid_.resolution() / 2, here - least);
  }
  return least;
}

Point LegPlanner::slack_point(const Point & corner, int i) const
{
  const double angle = 2.0 * M_PI * i / kSlackPoints;
  return {corner.x + p_.corner_slack * std::cos(angle),
    corner.y + p_.corner_slack * std::sin(angle)};
}

double LegPlanner::slack_margin(const Point & from, const Point & to, double least) const
{
  // The robot reaches a corner only roughly; what that costs may use half the margin.
  for (int i = 0; i < kSlackPoints && least >= p_.leg_margin / 2; ++i) {
    least = std::min(
      least, least_margin(slack_point(from, i), to, p_.leg_margin / 2, p_.comfort_margin));
  }
  return least;
}

double LegPlanner::cost(const Point & from, const Point & to, double margin) const
{
  return distance(from, to) + p_.corner_cost +
         kNarrowWeight * std::max(0.0, p_.comfort_margin - margin);
}

std::vector<Point> LegPlanner::gap_corners(
  const std::vector<Point> & path, std::size_t first, std::size_t last, double side) const
{
  double least = std::numeric_limits<double>::infinity();
  std::size_t begin = first, end = first;
  for (std::size_t i = first; i <= last; ++i) {
    const double m = margin(path[i]);
    if (m < least - 1e-6) {
      least = m;
      begin = i;
    }
    end = m <= least + 1e-6 ? i : end;
  }
  const Point centre = path[(begin + end) / 2];
  const auto near = [&](std::size_t i) {return distance(path[i], centre) < kGapReach;};
  std::size_t back = (begin + end) / 2, ahead = back;
  while (back > first && near(back - 1)) {
    --back;
  }
  while (ahead < last && near(ahead + 1)) {
    ++ahead;
  }
  const double heading = std::atan2(
    path[ahead].y - path[back].y, path[ahead].x - path[back].x);
  std::vector<Point> out;
  for (int tilt = -kGapTilts; tilt <= kGapTilts; ++tilt) {
    const double angle = heading + kGapTilt * tilt;
    int found = 0;
    for (double s = kPathStep; s < kGapSearch && found < 3; s += found ? 0.3 : kPathStep) {
      const Point q{centre.x + side * s * std::cos(angle), centre.y + side * s * std::sin(angle)};
      if (margin(q) < 0.0) {
        break;
      }
      if (can_spin(q)) {
        out.push_back(q);
        ++found;
      }
    }
  }
  return out;
}

std::vector<Point> LegPlanner::legs(
  const Point & robot, const std::optional<Point> & previous, const std::vector<Point> & path,
  const Point & goal) const
{
  if (!can_spin(goal)) {
    return {};
  }
  const auto add = [this](std::vector<Point> & nodes, const Point & p) {
      if (const auto corner = usable_goal(p)) {
        nodes.push_back(*corner);
      }
    };
  std::vector<Point> nodes{robot};
  Point last = robot;
  for (const auto & p : path) {
    if (distance(p, last) >= kPathStep) {
      add(nodes, p);
      last = p;
    }
  }
  nodes.push_back(goal);
  auto out = shortest(nodes, previous);
  if (!out.empty()) {
    return out;
  }
  std::vector<Point> beside;
  nodes.assign(1, robot);
  last = robot;
  for (std::size_t i = 0; i < path.size(); ++i) {
    if (distance(path[i], last) >= kPathStep) {
      add(nodes, path[i]);
      last = path[i];
    }
    if (can_spin(path[i]) || (i > 0 && !can_spin(path[i - 1]))) {
      continue;
    }
    std::size_t end = i;
    while (end + 1 < path.size() && !can_spin(path[end + 1])) {
      ++end;
    }
    for (const double side : {-1.0, 1.0}) {
      for (const auto & corner : gap_corners(path, i, end, side)) {
        const auto close = [&](const Point & p) {return distance(p, corner) < kGapCornerSpacing;};
        if (std::none_of(beside.begin(), beside.end(), close)) {
          beside.push_back(corner);
          nodes.push_back(corner);
        }
      }
    }
  }
  nodes.push_back(goal);
  return shortest(nodes, previous);
}

std::vector<Point> LegPlanner::shortest(
  const std::vector<Point> & nodes, const std::optional<Point> & previous) const
{
  // Only the most promising leg is checked against the map: checking is nearly all the work.
  struct Leg
  {
    double least;
    double before;
    double margin;
    std::size_t from, to;
    int checks;      // 0: ends only, 1: centreline, 2: all
    bool operator>(const Leg & other) const {return least > other.least;}
  };
  const Point & robot = nodes.front();
  const std::size_t n = nodes.size();
  std::vector<double> here(n), around(n);
  for (std::size_t i = 0; i < n; ++i) {
    here[i] = around[i] = std::min(p_.comfort_margin, margin(nodes[i]));
    for (int k = 0; i > 0 && k < kSlackPoints; ++k) {
      around[i] = std::min(around[i], margin(slack_point(nodes[i], k)));
    }
  }
  const auto rest = [&](std::size_t i) {
      return i + 1 == n ? 0.0 : distance(nodes[i], nodes[n - 1]) + p_.corner_cost;
    };
  std::priority_queue<Leg, std::vector<Leg>, std::greater<Leg>> open;
  const auto push = [&](Leg leg) {
      leg.least = leg.before + cost(nodes[leg.from], nodes[leg.to], leg.margin) + rest(leg.to);
      open.push(leg);
    };
  std::vector<bool> reached(n, false);
  std::vector<std::size_t> from(n, 0);
  const auto reach = [&](std::size_t i, double total) {
      reached[i] = true;
      if (i > 0 && around[i] < p_.leg_margin / 2) {
        return;
      }
      for (std::size_t j = i + 1; j < n; ++j) {
        if (!reached[j]) {
          push({0.0, total, std::min(around[i], here[j]), i, j, 0});
        }
      }
    };
  reach(0, 0.0);
  while (!open.empty() && !reached[n - 1]) {
    Leg leg = open.top();
    open.pop();
    if (reached[leg.to]) {
      continue;
    }
    const Point & a = nodes[leg.from];
    const Point & b = nodes[leg.to];
    if (leg.checks == 2) {
      from[leg.to] = leg.from;
      reach(leg.to, leg.before + cost(a, b, leg.margin));
    } else if (leg.from == 0) {
      if (can_switch(robot, previous, b, p_.leg_margin)) {
        leg.margin = least_margin(robot, b, -p_.half_width, p_.comfort_margin);
        leg.checks = 2;
        push(leg);
      }
    } else if (leg.checks == 0) {
      const double centre = least_margin(a, b, p_.leg_margin, p_.comfort_margin);
      if (centre >= p_.leg_margin) {
        leg.margin = std::min(leg.margin, centre);
        leg.checks = 1;
        push(leg);
      }
    } else {
      leg.margin = slack_margin(a, b, leg.margin);
      leg.checks = 2;
      if (leg.margin >= p_.leg_margin / 2) {
        push(leg);
      }
    }
  }
  if (!reached[n - 1]) {
    return {};
  }
  std::vector<Point> out;
  for (std::size_t i = n - 1; i != 0; i = from[i]) {
    out.push_back(nodes[i]);
  }
  std::reverse(out.begin(), out.end());
  return out;
}

}
