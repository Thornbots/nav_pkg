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

// A stand-in for the red planning map and for NavFn, so these tests need no other package.

#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <queue>
#include <utility>
#include <vector>

#include "thornbots_nav/leg_planner.hpp"
#include "thornbots_nav/planned_route.hpp"

namespace thornbots_nav
{

constexpr double kRes = 0.02;
constexpr std::size_t kWidth = 624, kHeight = 424;
constexpr Point kOrigin{-6.230545, -4.249455};
constexpr Point kHome{-5.25, -3.0}, kPipes{0.0, -2.4};

struct Rect
{
  double x0, y0, x1, y1;
};

// How far each side of both doorways moves in. The nominal gap is 0.915 m (0.90 m drawn).
struct Doorway
{
  double wall{0.0};
  double high_ground{0.0};
};

inline std::vector<Rect> field_shapes(const Doorway & d = {})
{
  return {
    {-6.3, -4.3, 6.3, -3.99}, {-6.3, 3.99, 6.3, 4.3},      // perimeter
    {-6.3, -4.3, -5.99, 4.3}, {5.99, -4.3, 6.3, 4.3},
    {-2.19, 1.99, 2.19, 4.0},                              // Central High Ground
    {-4.01, -3.01, -2.99, -0.99 + d.high_ground},          // Side High Grounds
    {2.99, -3.01, 4.01, -0.99 + d.high_ground},
    {-3.57, -4.0, -3.41, -3.01}, {3.43, -4.0, 3.59, -3.01},  // Limbo Bars
    {-6.0, -0.09 - d.wall, -3.99, 0.09}, {3.99, -0.09 - d.wall, 6.0, 0.09},  // side walls
    {-0.09, -1.65, 0.09, 1.37}, {-0.05, 1.37, 0.05, 2.0},  // centre wall
    {-0.09, -3.09, 0.09, -2.91},                           // bucket
    {-5.21, 2.73, -4.79, 3.15}, {4.79, 2.73, 5.21, 3.15},  // Scoring Areas
    {4.49, -4.0, 6.0, -1.99},                              // opponent's Resupply Zone
  };
}

inline FieldGrid make_grid(const std::vector<Rect> & shapes, bool blue = false)
{
  std::vector<std::uint8_t> blocked(kWidth * kHeight, 0);
  for (auto r : shapes) {
    if (blue) {
      r = {-r.x1, r.y0, -r.x0, r.y1};
    }
    for (std::size_t row = 0; row < kHeight; ++row) {
      const double y = kOrigin.y + kRes * static_cast<double>(row);
      for (std::size_t col = 0; col < kWidth; ++col) {
        const double x = kOrigin.x + kRes * static_cast<double>(col);
        if (x < r.x1 && x + kRes > r.x0 && y < r.y1 && y + kRes > r.y0) {
          blocked[row * kWidth + col] = 1;
        }
      }
    }
  }
  return FieldGrid(kRes, kOrigin, kWidth, kHeight, blocked);
}

// Same values as config/nav2.yaml.
inline LegParams leg_params()
{
  LegParams p;
  p.half_width = 0.32;
  p.spin_radius = 0.42;
  p.leg_margin = 0.04;
  p.spin_margin = 0.02;
  p.comfort_margin = 0.12;
  p.corner_slack = 0.05;
  p.corner_cost = 1.0;
  p.handoff_radius = 0.25;
  p.goal_search = 0.3;
  p.start_overlap = 0.10;
  return p;
}

inline PlannedParams planned_params()
{
  return {0.2, 1.0, 0.3, 1.0};
}

inline ObstacleParams obstacle_params()
{
  return {0.45, 0.5, 0.5, 3.0, 3.0, 2.0};
}

// Same values as config/route.yaml.
inline RouteParams match_route()
{
  RouteParams p;
  p.x = {-5.25, -5.25, -2.40, 0.00};
  p.y = {-3.00, -0.55, -0.55, -2.40};
  p.tolerance_m = {0.5, 0.05, 0.2, 0.5};
  p.max_hp = 400.0;
  p.retreat_hp_ratio = 0.5525;
  p.advance_hp_ratio = 0.99;
  p.in_game_stage = 4;
  return p;
}

// Dijkstra over cells the inflated square fits, dearer near obstacles, as the costmap is.
inline std::vector<Point> plan(const FieldGrid & grid, const Point & from, const Point & to)
{
  const int w = static_cast<int>(kWidth), h = static_cast<int>(kHeight);
  const auto index = [&](const Point & p) {
      return static_cast<int>((p.y - kOrigin.y) / kRes) * w +
             static_cast<int>((p.x - kOrigin.x) / kRes);
    };
  const auto centre = [&](int i) {
      return Point{kOrigin.x + kRes * (i % w + 0.5), kOrigin.y + kRes * (i / w + 0.5)};
    };
  std::vector<double> cost(kWidth * kHeight, 1e9);
  std::vector<int> parent(cost.size(), -1);
  using Entry = std::pair<double, int>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
  const int start = index(from), goal = index(to);
  cost[start] = 0.0;
  queue.push({0.0, start});
  while (!queue.empty()) {
    const auto [c, i] = queue.top();
    queue.pop();
    if (i == goal) {
      std::vector<Point> path;
      for (int k = goal; k >= 0; k = parent[k]) {
        path.push_back(centre(k));
      }
      std::reverse(path.begin(), path.end());
      return path;
    }
    if (c > cost[i]) {
      continue;
    }
    for (const int dy : {-1, 0, 1}) {
      for (const int dx : {-1, 0, 1}) {
        const int x = i % w + dx, y = i / w + dy, j = y * w + x;
        if (x < 0 || y < 0 || x >= w || y >= h || j == i) {
          continue;
        }
        const double spare = grid.square(centre(j)) - 0.36;
        const double next = c + kRes * std::hypot(dx, dy) * (1.0 + 5.0 * std::exp(-3.0 * spare));
        if (spare >= 0.0 && next < cost[j]) {
          cost[j] = next;
          parent[j] = i;
          queue.push({next, j});
        }
      }
    }
  }
  return {};
}

}  // namespace thornbots_nav
